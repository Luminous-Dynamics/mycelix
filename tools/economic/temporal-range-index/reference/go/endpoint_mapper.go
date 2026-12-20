package temporalrange

import (
	"bytes"
	"crypto/sha256"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"sort"
	"unicode/utf8"
)

const temporalEndpointPayloadMagicV1 = "MYCITAE1"
const temporalEndpointProjectionDomainV1 = "MYCELIX-VALIDITY-INTERVAL-PROJECTION-V1\x00"

const (
	maxTemporalEndpointPayloadBytesV1 = 5 * 1024
	maxTemporalEndpointAssertionsV1   = 100_000
	maxTemporalEndpointStringBytesV1  = 1_024
)

type TemporalEndpointKindV1 uint8

const (
	TemporalEndpointValidFromV1 TemporalEndpointKindV1 = 1
	TemporalEndpointValidToV1   TemporalEndpointKindV1 = 2
	TemporalEndpointOpenEndV1   TemporalEndpointKindV1 = 3
)

// TemporalEndpointAssertionV1 is one endpoint assertion, not a complete interval.
// The interval identity is explicit so endpoints from different validity episodes
// can never be paired merely because subject and claim match.
type TemporalEndpointAssertionV1 struct {
	AssertionID         string
	SubjectRef          string
	ClaimID             string
	ValidityIntervalRef string
	Kind                TemporalEndpointKindV1
	Instant             IntervalInstantV1
}

// TemporalIntervalProjectionV1 preserves both endpoint source identities while
// exposing the flattened half-open record used by the V1 interval index.
type TemporalIntervalProjectionV1 struct {
	ValidityIntervalRef string
	SubjectRef          string
	ClaimID             string
	StartAssertionID    string
	StartReceiptDigest  string
	StartPayloadDigest  string
	EndAssertionID      string
	EndReceiptDigest    string
	EndPayloadDigest    string
	ExplicitOpenEnd     bool
	Record              IntervalRecordV1
	ProjectionDigest    [32]byte
}

type TemporalEndpointMappingDispositionV1 string

const TemporalEndpointMappingVerifiedForSuppliedOwnerPrefixV1 TemporalEndpointMappingDispositionV1 = "TemporalEndpointMappingVerifiedForSuppliedOwnerPrefix"

const ProjectionMappedFromCanonicalValidityEndpointsV1 ProjectionMappingAuthenticationV1 = "MappedFromCanonicalValidityEndpointsV1"

type TemporalEndpointMappingAuditV1 struct {
	Disposition                     TemporalEndpointMappingDispositionV1
	ReceiptInventoryAuthentication  ReceiptInventoryAuthenticationV1
	ProjectionMappingAuthentication ProjectionMappingAuthenticationV1
	OwnerRef                        string
	OwnerHistoryRef                 string
	OwnerSequenceCut                uint64
	TreeSize                        uint64
	OwnerLogRootMatches             bool
	RecomputedOwnerLogRoot          [32]byte
	InventoryDigest                 [32]byte
	GapRanges                       []OwnerGapRangeV1
	NonKnowledgeReceiptLeafCount    uint64
	NonTemporalReceiptCount         uint64
	IntervalCount                   uint64
	MappingDigest                   [32]byte
	Projections                     []TemporalIntervalProjectionV1
}

var (
	ErrTemporalEndpointMalformed   = errors.New("malformed canonical temporal endpoint payload")
	ErrTemporalEndpointScope       = errors.New("temporal endpoint does not match verifier query scope")
	ErrTemporalEndpointConflict    = errors.New("multiple competing endpoints exist for one validity interval")
	ErrTemporalEndpointIncomplete  = errors.New("validity interval lacks a start or explicit terminal endpoint")
	ErrTemporalEndpointInventory   = errors.New("temporal endpoint inventory does not match owner binding")
)

// EncodeTemporalEndpointAssertionV1 emits the canonical MYCITAE1 endpoint payload.
// The four UTF-8 strings use u16 big-endian length prefixes. VALID_FROM and VALID_TO
// carry an exact i64 seconds + u32 nanos instant. OPEN_END carries no instant bytes.
func EncodeTemporalEndpointAssertionV1(assertion TemporalEndpointAssertionV1) ([]byte, error) {
	if err := validateTemporalEndpointAssertionV1(assertion); err != nil {
		return nil, err
	}
	var encoded bytes.Buffer
	encoded.WriteString(temporalEndpointPayloadMagicV1)
	for _, value := range []string{
		assertion.AssertionID,
		assertion.SubjectRef,
		assertion.ClaimID,
		assertion.ValidityIntervalRef,
	} {
		writeTemporalEndpointStringV1(&encoded, value)
	}
	encoded.WriteByte(byte(assertion.Kind))
	switch assertion.Kind {
	case TemporalEndpointValidFromV1, TemporalEndpointValidToV1:
		appendIntervalInstantBytesV1(&encoded, assertion.Instant)
	case TemporalEndpointOpenEndV1:
		// Explicit OPEN disposition: intentionally no timestamp follows.
	default:
		return nil, ErrTemporalEndpointMalformed
	}
	if encoded.Len() > maxTemporalEndpointPayloadBytesV1 {
		return nil, ErrTemporalEndpointMalformed
	}
	return encoded.Bytes(), nil
}

// DecodeTemporalEndpointAssertionV1 accepts only the exact canonical payload profile.
// Unknown tags, invalid UTF-8, noncanonical OPEN encodings, truncation and trailing
// bytes are rejected.
func DecodeTemporalEndpointAssertionV1(payload []byte) (TemporalEndpointAssertionV1, error) {
	if len(payload) < len(temporalEndpointPayloadMagicV1)+1 ||
		len(payload) > maxTemporalEndpointPayloadBytesV1 {
		return TemporalEndpointAssertionV1{}, ErrTemporalEndpointMalformed
	}
	reader := bytes.NewReader(payload)
	magic := make([]byte, len(temporalEndpointPayloadMagicV1))
	if _, err := io.ReadFull(reader, magic); err != nil || string(magic) != temporalEndpointPayloadMagicV1 {
		return TemporalEndpointAssertionV1{}, ErrTemporalEndpointMalformed
	}
	values := make([]string, 4)
	for i := range values {
		value, err := readTemporalEndpointStringV1(reader)
		if err != nil {
			return TemporalEndpointAssertionV1{}, err
		}
		values[i] = value
	}
	kind, err := reader.ReadByte()
	if err != nil {
		return TemporalEndpointAssertionV1{}, ErrTemporalEndpointMalformed
	}
	assertion := TemporalEndpointAssertionV1{
		AssertionID: values[0], SubjectRef: values[1], ClaimID: values[2],
		ValidityIntervalRef: values[3], Kind: TemporalEndpointKindV1(kind),
	}
	switch assertion.Kind {
	case TemporalEndpointValidFromV1, TemporalEndpointValidToV1:
		assertion.Instant, err = readIntervalInstantBytesV1(reader)
		if err != nil {
			return TemporalEndpointAssertionV1{}, err
		}
	case TemporalEndpointOpenEndV1:
		// Open-end payloads contain no encoded timestamp.
	default:
		return TemporalEndpointAssertionV1{}, ErrTemporalEndpointMalformed
	}
	if reader.Len() != 0 {
		return TemporalEndpointAssertionV1{}, ErrTemporalEndpointMalformed
	}
	if err := validateTemporalEndpointAssertionV1(assertion); err != nil {
		return TemporalEndpointAssertionV1{}, err
	}
	return assertion, nil
}

func validateTemporalEndpointAssertionV1(assertion TemporalEndpointAssertionV1) error {
	for _, value := range []string{
		assertion.AssertionID,
		assertion.SubjectRef,
		assertion.ClaimID,
		assertion.ValidityIntervalRef,
	} {
		if value == "" || len(value) > maxTemporalEndpointStringBytesV1 ||
			!utf8.ValidString(value) || validateIntervalStringV1(value) != nil {
			return ErrTemporalEndpointMalformed
		}
	}
	switch assertion.Kind {
	case TemporalEndpointValidFromV1, TemporalEndpointValidToV1:
		if validateInstantV1(assertion.Instant) != nil {
			return ErrTemporalEndpointMalformed
		}
	case TemporalEndpointOpenEndV1:
		if assertion.Instant != (IntervalInstantV1{}) {
			return ErrTemporalEndpointMalformed
		}
	default:
		return ErrTemporalEndpointMalformed
	}
	return nil
}

func writeTemporalEndpointStringV1(dst *bytes.Buffer, value string) {
	var length [2]byte
	binary.BigEndian.PutUint16(length[:], uint16(len(value)))
	_, _ = dst.Write(length[:])
	_, _ = dst.WriteString(value)
}

func readTemporalEndpointStringV1(reader *bytes.Reader) (string, error) {
	var lengthBytes [2]byte
	if _, err := io.ReadFull(reader, lengthBytes[:]); err != nil {
		return "", ErrTemporalEndpointMalformed
	}
	length := int(binary.BigEndian.Uint16(lengthBytes[:]))
	if length == 0 || length > maxTemporalEndpointStringBytesV1 || reader.Len() < length {
		return "", ErrTemporalEndpointMalformed
	}
	value := make([]byte, length)
	if _, err := io.ReadFull(reader, value); err != nil || !utf8.Valid(value) {
		return "", ErrTemporalEndpointMalformed
	}
	return string(value), nil
}

func appendIntervalInstantBytesV1(dst *bytes.Buffer, instant IntervalInstantV1) {
	var encoded [12]byte
	binary.BigEndian.PutUint64(encoded[:8], uint64(instant.Seconds))
	binary.BigEndian.PutUint32(encoded[8:], instant.Nanos)
	_, _ = dst.Write(encoded[:])
}

func readIntervalInstantBytesV1(reader *bytes.Reader) (IntervalInstantV1, error) {
	var encoded [12]byte
	if _, err := io.ReadFull(reader, encoded[:]); err != nil {
		return IntervalInstantV1{}, ErrTemporalEndpointMalformed
	}
	instant := IntervalInstantV1{
		Seconds: int64(binary.BigEndian.Uint64(encoded[:8])),
		Nanos:   binary.BigEndian.Uint32(encoded[8:]),
	}
	if validateInstantV1(instant) != nil {
		return IntervalInstantV1{}, ErrTemporalEndpointMalformed
	}
	return instant, nil
}

type temporalEndpointReceiptV1 struct {
	Projection AcceptedReceiptProjectionV1
	Assertion  TemporalEndpointAssertionV1
}

type temporalEndpointGroupV1 struct {
	Start *temporalEndpointReceiptV1
	End   *temporalEndpointReceiptV1
	Open  *temporalEndpointReceiptV1
}

type temporalEndpointInventoryCheckV1 struct {
	Parsed         []temporalEndpointReceiptV1
	NonTemporal    uint64
	NonKnowledge   uint64
	RecomputedRoot [32]byte
}

// ProjectTemporalEndpointIntervalsV1 derives complete intervals from a complete,
// canonical owner-log prefix. The caller must separately authenticate the root.
// This V1 profile has no correction resolver: competing endpoints are Conflict.
// It does not infer corrections, wall-clock ordering, or implicit open intervals.
func ProjectTemporalEndpointIntervalsV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventory AcceptedReceiptInventoryV1,
) ([]TemporalIntervalProjectionV1, error) {
	check, err := validateAndCollectTemporalEndpointInventoryV1(scope, binding, inventory)
	if err != nil {
		return nil, err
	}
	return buildTemporalIntervalProjectionsV1(scope, binding, check.Parsed)
}

// ComputeTemporalEndpointMappingAuditV1 validates the entire declared owner-log
// prefix, parses canonical endpoint payloads, and deterministically pairs endpoints.
func ComputeTemporalEndpointMappingAuditV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventory AcceptedReceiptInventoryV1,
) (TemporalEndpointMappingAuditV1, error) {
	check, err := validateAndCollectTemporalEndpointInventoryV1(scope, binding, inventory)
	if err != nil {
		return TemporalEndpointMappingAuditV1{}, err
	}
	projections, err := buildTemporalIntervalProjectionsV1(scope, binding, check.Parsed)
	if err != nil {
		return TemporalEndpointMappingAuditV1{}, err
	}
	inventoryDigest := hashAcceptedReceiptInventoryV1(scope, binding, inventory)
	mappingDigest := hashTemporalEndpointMappingAuditV1(scope, binding, check.RecomputedRoot, inventoryDigest, projections)
	return TemporalEndpointMappingAuditV1{
		Disposition:                     TemporalEndpointMappingVerifiedForSuppliedOwnerPrefixV1,
		ReceiptInventoryAuthentication:  ReceiptLogRootRecomputedButTrustExternalV1,
		ProjectionMappingAuthentication: ProjectionMappedFromCanonicalValidityEndpointsV1,
		OwnerRef:                        binding.OwnerRef,
		OwnerHistoryRef:                 binding.OwnerHistoryRef,
		OwnerSequenceCut:                binding.OwnerSequence,
		TreeSize:                        binding.TreeSize,
		OwnerLogRootMatches:             true,
		RecomputedOwnerLogRoot:          check.RecomputedRoot,
		InventoryDigest:                 inventoryDigest,
		GapRanges:                       append([]OwnerGapRangeV1(nil), binding.Gaps...),
		NonKnowledgeReceiptLeafCount:    check.NonKnowledge,
		NonTemporalReceiptCount:         check.NonTemporal,
		IntervalCount:                   uint64(len(projections)),
		MappingDigest:                   mappingDigest,
		Projections:                     projections,
	}, nil
}

func hashTemporalEndpointMappingAuditV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	recomputedLogRoot [32]byte,
	inventoryDigest [32]byte,
	projections []TemporalIntervalProjectionV1,
) [32]byte {
	var preimage bytes.Buffer
	preimage.WriteByte(0x62)
	preimage.WriteString("MYCELIX-TEMPORAL-ENDPOINT-MAPPING-AUDIT-V1\x00")
	preimage.Write(appendIntervalScopeV1(nil, scope))
	appendForestStringV1(&preimage, binding.OwnerRef)
	appendForestStringV1(&preimage, binding.OwnerHistoryRef)
	_ = binary.Write(&preimage, binary.BigEndian, binding.OwnerSequence)
	_ = binary.Write(&preimage, binary.BigEndian, binding.TreeSize)
	preimage.Write(recomputedLogRoot[:])
	preimage.Write(inventoryDigest[:])
	_ = binary.Write(&preimage, binary.BigEndian, uint32(len(binding.Gaps)))
	for _, gap := range binding.Gaps {
		_ = binary.Write(&preimage, binary.BigEndian, gap.First)
		_ = binary.Write(&preimage, binary.BigEndian, gap.Last)
	}
	_ = binary.Write(&preimage, binary.BigEndian, uint64(len(projections)))
	for _, projection := range projections {
		appendForestStringV1(&preimage, projection.ValidityIntervalRef)
		preimage.Write(projection.ProjectionDigest[:])
	}
	return sha256.Sum256(preimage.Bytes())
}

// ComputeOwnerEndpointProjectionReplayAuditV1 fully replays canonical endpoint
// payloads from the supplied owner-log prefix, derives interval records, rebuilds
// the authenticated interval index, and checks the exact committed index root.
// The owner-log root is recomputed but remains externally trusted/authenticated.
func ComputeOwnerEndpointProjectionReplayAuditV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventory AcceptedReceiptInventoryV1,
) (OwnerProjectionReplayAuditV1, error) {
	mapping, err := ComputeTemporalEndpointMappingAuditV1(scope, binding, inventory)
	if err != nil {
		return OwnerProjectionReplayAuditV1{}, err
	}
	records := make([]IntervalRecordV1, len(mapping.Projections))
	for i, projection := range mapping.Projections {
		records[i] = projection.Record
	}
	tree, err := NewIntervalTreeV1(scope, records)
	if err != nil {
		return OwnerProjectionReplayAuditV1{}, err
	}
	if tree.RootHash() != binding.IntervalIndexRoot {
		return OwnerProjectionReplayAuditV1{}, ErrProjectionIndexRootMismatch
	}
	inventoryDigest := mapping.InventoryDigest
	auditDigest := hashOwnerProjectionAuditV1(
		scope, binding, inventoryDigest, tree.RootHash(),
		uint64(len(inventory.Receipts)), mapping.NonKnowledgeReceiptLeafCount,
		uint64(len(records)), mapping.NonTemporalReceiptCount,
	)
	return OwnerProjectionReplayAuditV1{
		Disposition:                     ProjectionMatchesSuppliedAcceptedInventoryV1,
		ReceiptInventoryAuthentication:  ReceiptLogRootRecomputedButTrustExternalV1,
		ProjectionMappingAuthentication: ProjectionMappedFromCanonicalValidityEndpointsV1,
		OwnerRef:                        binding.OwnerRef,
		OwnerHistoryRef:                 binding.OwnerHistoryRef,
		OwnerSequenceCut:                binding.OwnerSequence,
		TreeSize:                        binding.TreeSize,
		ReceiptCount:                    uint64(len(inventory.Receipts)),
		NonKnowledgeReceiptLeafCount:    mapping.NonKnowledgeReceiptLeafCount,
		IntervalAssertionCount:          uint64(len(records)),
		NonTemporalReceiptCount:         mapping.NonTemporalReceiptCount,
		InventoryDigest:                 inventoryDigest,
		DerivedIntervalIndexRoot:        tree.RootHash(),
		AuditDigest:                     auditDigest,
		RecomputedOwnerLogRoot:          mapping.RecomputedOwnerLogRoot,
		OwnerLogRootMatches:             mapping.OwnerLogRootMatches,
		HasOwnerGaps:                    len(binding.Gaps) > 0,
	}, nil
}

// VerifyOwnerEndpointProjectionReplayAuditV1 additionally checks the exact projection
// audit digest committed by the owner binding/checkpoint.
func VerifyOwnerEndpointProjectionReplayAuditV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventory AcceptedReceiptInventoryV1,
) (OwnerProjectionReplayAuditV1, error) {
	audit, err := ComputeOwnerEndpointProjectionReplayAuditV1(scope, binding, inventory)
	if err != nil {
		return OwnerProjectionReplayAuditV1{}, err
	}
	if binding.ProjectionAuditDigest == "" ||
		binding.ProjectionAuditDigest != fmt.Sprintf("sha256:%x", audit.AuditDigest) {
		return OwnerProjectionReplayAuditV1{}, ErrProjectionAuditMismatch
	}
	return audit, nil
}

func validateAndCollectTemporalEndpointInventoryV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventory AcceptedReceiptInventoryV1,
) (temporalEndpointInventoryCheckV1, error) {
	check := temporalEndpointInventoryCheckV1{}
	manifest := TemporalFrontierIndexManifestV1{
		VerifierRef: scope.VerifierRef, PolicyEpochRef: scope.PolicyEpochRef,
		FrontierDigest: scope.SourceFrontierDigest, IntervalProfile: intervalProfileV1,
		QueryScope: scope, Owners: []OwnerIntervalIndexBindingV1{binding},
	}
	if validateTemporalFrontierManifestV1(manifest) != nil {
		return check, ErrTemporalEndpointInventory
	}
	if inventory.OwnerRef != binding.OwnerRef ||
		inventory.OwnerHistoryRef != binding.OwnerHistoryRef ||
		inventory.OwnerSequenceCut != binding.OwnerSequence ||
		inventory.TreeSize != binding.TreeSize ||
		inventory.OwnerLogRootDigest != binding.OwnerLogRootDigest ||
		inventory.TreeSize > maxProjectionReceiptsV1 ||
		uint64(len(inventory.LogLeaves)) != inventory.TreeSize ||
		uint64(len(inventory.Receipts)) > inventory.TreeSize {
		return check, ErrTemporalEndpointInventory
	}

	projectionsByLeaf := make(map[uint64]AcceptedReceiptProjectionV1, len(inventory.Receipts))
	for _, projection := range inventory.Receipts {
		if projection.ReceiptLogLeafIndex >= inventory.TreeSize {
			return check, ErrProjectionLeafCoverage
		}
		if _, exists := projectionsByLeaf[projection.ReceiptLogLeafIndex]; exists {
			return check, ErrProjectionLeafCoverage
		}
		projectionsByLeaf[projection.ReceiptLogLeafIndex] = projection
	}

	var totalLogBytes uint64
	var totalPayloadBytes uint64
	var previousSequence uint64
	check.Parsed = make([]temporalEndpointReceiptV1, 0, len(inventory.Receipts))
	for i, leaf := range inventory.LogLeaves {
		if leaf.LeafIndex != uint64(i) || leaf.OwnerSequence == 0 ||
			leaf.OwnerSequence > binding.OwnerSequence ||
			(i > 0 && leaf.OwnerSequence <= previousSequence) {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionSequenceOrder
		}
		expectedLeafIndex, ok := ownerLeafIndexForSequenceV1(binding, leaf.OwnerSequence)
		if !ok || expectedLeafIndex != uint64(i) {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionSequenceOrder
		}
		leafBytes := uint64(len(leaf.EntryBytes))
		if leafBytes == 0 || leafBytes > maxProjectionReceiptBytesV1-totalLogBytes {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionLeafCoverage
		}
		totalLogBytes += leafBytes
		previousSequence = leaf.OwnerSequence

		projection, hasProjection := projectionsByLeaf[leaf.LeafIndex]
		isKnowledgeReceipt := bytes.HasPrefix(leaf.EntryBytes, []byte(canonicalKnowledgeReceiptMagicV1))
		looksLikeKnowledgeReceipt := bytes.HasPrefix(leaf.EntryBytes, []byte(canonicalKnowledgeReceiptStemV1))
		if looksLikeKnowledgeReceipt && !isKnowledgeReceipt {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptClass
		}
		if !isKnowledgeReceipt {
			if hasProjection {
				return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptClass
			}
			check.NonKnowledge++
			continue
		}
		if !hasProjection {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptOmitted
		}
		if projection.ReceiptLogLeafIndex != leaf.LeafIndex ||
			projection.OwnerSequence != leaf.OwnerSequence ||
			!bytes.Equal(projection.CanonicalReceiptEntryBytes, leaf.EntryBytes) {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionInventoryMismatch
		}
		canonical, err := decodeCanonicalKnowledgeReceiptEntryV1(leaf.EntryBytes)
		if err != nil {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptClass
		}
		if canonical.VerifierRef != scope.VerifierRef ||
			canonical.PolicyEpochRef != scope.PolicyEpochRef ||
			canonical.OwnerRef != binding.OwnerRef ||
			canonical.OwnerSequence != leaf.OwnerSequence ||
			canonical.AssertionID != projection.AssertionID {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionInventoryMismatch
		}
		if canonical.ReceiptDigest != projection.ReceiptDigest ||
			canonical.AssertionDigest != projection.AssertionDigest ||
			validateIntervalDigestV1(projection.AssertionDigest) != nil ||
			validateIntervalDigestV1(projection.ReceiptDigest) != nil ||
			len(projection.AssertionPayloadBytes) == 0 ||
			len(projection.AssertionPayloadBytes) > maxProjectionAssertionPayloadBytesV1 {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptClass
		}
		payloadBytes := uint64(len(projection.AssertionPayloadBytes))
		if payloadBytes > maxProjectionAssertionPayloadTotalBytesV1-totalPayloadBytes {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptClass
		}
		totalPayloadBytes += payloadBytes
		payloadDigest := sha256.Sum256(projection.AssertionPayloadBytes)
		if fmt.Sprintf("sha256:%x", payloadDigest) != projection.AssertionDigest {
			return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptClass
		}

		switch projection.Class {
		case ReceiptProjectsIntervalAssertionV1:
			if projection.AssertionRef != "" ||
				projection.ValidFrom != (IntervalInstantV1{}) ||
				projection.ValidTo != (IntervalEndV1{}) {
				return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptClass
			}
			assertion, err := DecodeTemporalEndpointAssertionV1(projection.AssertionPayloadBytes)
			if err != nil || assertion.AssertionID != canonical.AssertionID {
				return temporalEndpointInventoryCheckV1{}, ErrTemporalEndpointMalformed
			}
			if assertion.SubjectRef != scope.SubjectRef || assertion.ClaimID != scope.ClaimID {
				return temporalEndpointInventoryCheckV1{}, ErrTemporalEndpointScope
			}
			check.Parsed = append(check.Parsed, temporalEndpointReceiptV1{
				Projection: projection, Assertion: assertion,
			})
		case ReceiptIsNonTemporalV1:
			if projection.AssertionRef != "" ||
				projection.ValidFrom != (IntervalInstantV1{}) ||
				projection.ValidTo != (IntervalEndV1{}) {
				return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptClass
			}
			check.NonTemporal++
		default:
			return temporalEndpointInventoryCheckV1{}, ErrProjectionReceiptClass
		}
		delete(projectionsByLeaf, leaf.LeafIndex)
	}
	if len(projectionsByLeaf) != 0 {
		return temporalEndpointInventoryCheckV1{}, ErrProjectionInventoryMismatch
	}

	check.RecomputedRoot = rfc9162TreeHashLeavesV1(inventory.LogLeaves)
	if fmt.Sprintf("sha256:%x", check.RecomputedRoot) != binding.OwnerLogRootDigest {
		return temporalEndpointInventoryCheckV1{}, ErrTemporalEndpointInventory
	}
	return check, nil
}

func buildTemporalIntervalProjectionsV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	parsed []temporalEndpointReceiptV1,
) ([]TemporalIntervalProjectionV1, error) {
	groups := make(map[string]*temporalEndpointGroupV1)
	for i := range parsed {
		entry := &parsed[i]
		ref := entry.Assertion.ValidityIntervalRef
		group := groups[ref]
		if group == nil {
			group = &temporalEndpointGroupV1{}
			groups[ref] = group
		}
		switch entry.Assertion.Kind {
		case TemporalEndpointValidFromV1:
			if group.Start != nil {
				return nil, ErrTemporalEndpointConflict
			}
			group.Start = entry
		case TemporalEndpointValidToV1:
			if group.End != nil || group.Open != nil {
				return nil, ErrTemporalEndpointConflict
			}
			group.End = entry
		case TemporalEndpointOpenEndV1:
			if group.Open != nil || group.End != nil {
				return nil, ErrTemporalEndpointConflict
			}
			group.Open = entry
		default:
			return nil, ErrTemporalEndpointMalformed
		}
	}
	if len(groups) == 0 {
		return []TemporalIntervalProjectionV1{}, nil
	}

	refs := make([]string, 0, len(groups))
	for ref := range groups {
		refs = append(refs, ref)
	}
	sort.Strings(refs)

	out := make([]TemporalIntervalProjectionV1, 0, len(refs))
	for _, ref := range refs {
		group := groups[ref]
		if group.Start == nil || (group.End == nil && group.Open == nil) {
			return nil, ErrTemporalEndpointIncomplete
		}
		start := group.Start
		end := group.End
		open := group.Open
		validTo := IntervalEndV1{}
		if end != nil {
			validTo = IntervalEndV1{At: end.Assertion.Instant}
		} else {
			validTo = IntervalEndV1{Open: true}
		}
		projectionDigest := temporalIntervalProjectionDigestV1(scope, binding, ref, start, end, open)
		record := IntervalRecordV1{
			AssertionRef: ref,
			ValidFrom:    start.Assertion.Instant,
			ValidTo:      validTo,
			ReceiptDigest: fmt.Sprintf("sha256:%x", projectionDigest),
		}
		if validateIntervalRecordV1(record) != nil {
			return nil, ErrTemporalEndpointMalformed
		}
		projection := TemporalIntervalProjectionV1{
			ValidityIntervalRef: ref,
			SubjectRef:          scope.SubjectRef,
			ClaimID:             scope.ClaimID,
			StartAssertionID:    start.Assertion.AssertionID,
			StartReceiptDigest:  start.Projection.ReceiptDigest,
			StartPayloadDigest:  start.Projection.AssertionDigest,
			Record:              record,
			ProjectionDigest:    projectionDigest,
		}
		if end != nil {
			projection.EndAssertionID = end.Assertion.AssertionID
			projection.EndReceiptDigest = end.Projection.ReceiptDigest
			projection.EndPayloadDigest = end.Projection.AssertionDigest
		} else {
			projection.ExplicitOpenEnd = true
			projection.EndAssertionID = open.Assertion.AssertionID
			projection.EndReceiptDigest = open.Projection.ReceiptDigest
			projection.EndPayloadDigest = open.Projection.AssertionDigest
		}
		out = append(out, projection)
	}
	return out, nil
}

func temporalIntervalProjectionDigestV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	intervalRef string,
	start *temporalEndpointReceiptV1,
	end *temporalEndpointReceiptV1,
	open *temporalEndpointReceiptV1,
) [32]byte {
	var preimage bytes.Buffer
	preimage.WriteByte(0x61)
	preimage.WriteString(temporalEndpointProjectionDomainV1)
	preimage.Write(appendIntervalScopeV1(nil, scope))
	appendForestStringV1(&preimage, binding.OwnerRef)
	appendForestStringV1(&preimage, binding.OwnerHistoryRef)
	_ = binary.Write(&preimage, binary.BigEndian, binding.OwnerSequence)
	_ = binary.Write(&preimage, binary.BigEndian, binding.TreeSize)
	appendForestStringV1(&preimage, intervalRef)
	appendForestStringV1(&preimage, start.Assertion.SubjectRef)
	appendForestStringV1(&preimage, start.Assertion.ClaimID)
	appendTemporalEndpointReceiptCommitmentV1(&preimage, start)
	if end != nil {
		preimage.WriteByte(byte(TemporalEndpointValidToV1))
		appendTemporalEndpointReceiptCommitmentV1(&preimage, end)
	} else {
		preimage.WriteByte(byte(TemporalEndpointOpenEndV1))
		appendTemporalEndpointReceiptCommitmentV1(&preimage, open)
	}
	return sha256.Sum256(preimage.Bytes())
}

func appendTemporalEndpointReceiptCommitmentV1(dst *bytes.Buffer, entry *temporalEndpointReceiptV1) {
	appendForestStringV1(dst, entry.Assertion.AssertionID)
	appendForestStringV1(dst, entry.Projection.ReceiptDigest)
	appendForestStringV1(dst, entry.Projection.AssertionDigest)
	_ = binary.Write(dst, binary.BigEndian, entry.Projection.OwnerSequence)
	_ = binary.Write(dst, binary.BigEndian, entry.Projection.ReceiptLogLeafIndex)
	if entry.Assertion.Kind == TemporalEndpointValidFromV1 ||
		entry.Assertion.Kind == TemporalEndpointValidToV1 {
		dst.Write(appendIntervalInstantV1(nil, entry.Assertion.Instant))
	}
}
