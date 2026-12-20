package temporalrange

import (
	"bytes"
	"crypto/sha256"
	"encoding/binary"
	"errors"
	"fmt"
	"hash"
	"io"
	"strings"
	"unicode/utf8"
)

const projectionAuditDomainV1 = "MYCELIX-OWNER-TEMPORAL-PROJECTION-AUDIT-V0.1\x00"
const projectionInventoryDomainV1 = "MYCELIX-OWNER-ACCEPTED-RECEIPT-INVENTORY-V0.1\x00"
const canonicalKnowledgeReceiptMagicV1 = "MYCELIX-KNOWLEDGE-RECEIPT-V1\x00"
const canonicalKnowledgeReceiptStemV1 = "MYCELIX-KNOWLEDGE-RECEIPT-V1"

const (
	maxProjectionReceiptsV1                   = 100_000
	maxProjectionReceiptBytesV1               = 64 * 1024 * 1024
	maxProjectionAssertionPayloadBytesV1      = 1 * 1024 * 1024
	maxProjectionAssertionPayloadTotalBytesV1 = 64 * 1024 * 1024
	maxProjectionDependenciesV1               = 10_000
)

type ReceiptProjectionClassV1 uint8

const (
	ReceiptProjectsIntervalAssertionV1 ReceiptProjectionClassV1 = 1
	ReceiptIsNonTemporalV1             ReceiptProjectionClassV1 = 2
)

// AcceptedReceiptProjectionV1 carries supplied projection metadata for one canonical
// knowledge receipt leaf. The generic V1 replay validates receipt and payload bytes but reports
// interval semantics as NotEvaluated. The MYCITAE1 endpoint mapper requires legacy AssertionRef,
// ValidFrom and ValidTo fields to be zero and derives interval records from exact payload bytes.
type AcceptedReceiptProjectionV1 struct {
	ReceiptLogLeafIndex        uint64
	OwnerSequence              uint64
	ReceiptDigest              string
	AssertionDigest            string
	AssertionPayloadBytes      []byte
	CanonicalReceiptEntryBytes []byte
	AssertionID                string
	Class                      ReceiptProjectionClassV1
	AssertionRef               string
	ValidFrom                  IntervalInstantV1
	ValidTo                    IntervalEndV1
}

// AcceptedReceiptInventoryV1 carries every leaf in a declared owner-log prefix, including
// entries not using the V1 knowledge-receipt envelope. This package recomputes the RFC 9162 root against the declared root
// digest, but does not authenticate the checkpoint that makes that root authoritative.
type OwnerLogLeafV1 struct {
	LeafIndex     uint64
	OwnerSequence uint64
	EntryBytes    []byte
}

type AcceptedReceiptInventoryV1 struct {
	OwnerRef           string
	OwnerHistoryRef    string
	OwnerSequenceCut   uint64
	TreeSize           uint64
	OwnerLogRootDigest string
	LogLeaves          []OwnerLogLeafV1
	Receipts           []AcceptedReceiptProjectionV1
}

type ProjectionReplayDispositionV1 string

type ReceiptInventoryAuthenticationV1 string

const (
	ProjectionMatchesSuppliedAcceptedInventoryV1 ProjectionReplayDispositionV1    = "ProjectionMatchesSuppliedAcceptedInventory"
	ReceiptInventoryAuthenticationNotEvaluatedV1 ReceiptInventoryAuthenticationV1 = "NotEvaluated"
	ReceiptLogRootRecomputedButTrustExternalV1   ReceiptInventoryAuthenticationV1 = "LogRootRecomputedButTrustExternal"
)

type ProjectionMappingAuthenticationV1 string

const ProjectionMappingAuthenticationNotEvaluatedV1 ProjectionMappingAuthenticationV1 = "NotEvaluated"

type OwnerProjectionReplayAuditV1 struct {
	Disposition                     ProjectionReplayDispositionV1
	ReceiptInventoryAuthentication  ReceiptInventoryAuthenticationV1
	ProjectionMappingAuthentication ProjectionMappingAuthenticationV1
	OwnerRef                        string
	OwnerHistoryRef                 string
	OwnerSequenceCut                uint64
	TreeSize                        uint64
	ReceiptCount                    uint64
	NonKnowledgeReceiptLeafCount    uint64
	IntervalAssertionCount          uint64
	NonTemporalReceiptCount         uint64
	InventoryDigest                 [32]byte
	DerivedIntervalIndexRoot        [32]byte
	AuditDigest                     [32]byte
	RecomputedOwnerLogRoot          [32]byte
	OwnerLogRootMatches             bool
	HasOwnerGaps                    bool
}

var (
	ErrProjectionInventoryMismatch = errors.New("accepted receipt inventory does not match owner binding")
	ErrProjectionLeafCoverage      = errors.New("receipt log leaf positions are incomplete or non-canonical")
	ErrProjectionSequenceOrder     = errors.New("owner receipt sequences are not strictly increasing within the cut")
	ErrProjectionReceiptClass      = errors.New("unsupported or malformed receipt projection class")
	ErrProjectionIndexRootMismatch = errors.New("replayed temporal index root does not match owner binding")
	ErrProjectionAuditMismatch     = errors.New("projection audit digest does not match owner binding")
	ErrProjectionReceiptOmitted    = errors.New("canonical knowledge receipt leaf has no temporal projection disposition")
)

// ComputeOwnerProjectionReplayAuditV1 independently rebuilds the interval index from the
// supplied canonical owner-log inventory and computes its deterministic projection audit digest.
//
// This function recomputes each canonical receipt digest and the RFC 9162 Merkle Tree Hash
// over all declared log leaves. It therefore proves that the supplied ordered receipt bytes
// match the claimed owner-log root. It does NOT authenticate that root's checkpoint/signature,
// nor does it independently derive the supplied temporal projection from the assertion payload.
// The checkpoint/frontier layer must authenticate the root; a separately qualified mapper must
// establish the interval projection semantics before source-complete reliance is permitted.
func ComputeOwnerProjectionReplayAuditV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventory AcceptedReceiptInventoryV1,
) (OwnerProjectionReplayAuditV1, error) {
	manifest := TemporalFrontierIndexManifestV1{
		VerifierRef: scope.VerifierRef, PolicyEpochRef: scope.PolicyEpochRef,
		FrontierDigest: scope.SourceFrontierDigest, IntervalProfile: intervalProfileV1,
		QueryScope: scope, Owners: []OwnerIntervalIndexBindingV1{binding},
	}
	if validateTemporalFrontierManifestV1(manifest) != nil {
		return OwnerProjectionReplayAuditV1{}, ErrForestMalformed
	}
	if inventory.OwnerRef != binding.OwnerRef ||
		inventory.OwnerHistoryRef != binding.OwnerHistoryRef ||
		inventory.OwnerSequenceCut != binding.OwnerSequence ||
		inventory.TreeSize != binding.TreeSize ||
		inventory.OwnerLogRootDigest != binding.OwnerLogRootDigest {
		return OwnerProjectionReplayAuditV1{}, ErrProjectionInventoryMismatch
	}
	if inventory.TreeSize > maxProjectionReceiptsV1 ||
		uint64(len(inventory.LogLeaves)) != inventory.TreeSize ||
		uint64(len(inventory.Receipts)) > inventory.TreeSize {
		return OwnerProjectionReplayAuditV1{}, ErrProjectionLeafCoverage
	}

	projectionsByLeaf := make(map[uint64]AcceptedReceiptProjectionV1, len(inventory.Receipts))
	for _, projection := range inventory.Receipts {
		if projection.ReceiptLogLeafIndex >= inventory.TreeSize ||
			len(projection.CanonicalReceiptEntryBytes) == 0 ||
			validateIntervalDigestV1(projection.ReceiptDigest) != nil {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionLeafCoverage
		}
		if _, exists := projectionsByLeaf[projection.ReceiptLogLeafIndex]; exists {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionLeafCoverage
		}
		projectionsByLeaf[projection.ReceiptLogLeafIndex] = projection
	}

	records := make([]IntervalRecordV1, 0, len(inventory.Receipts))
	var totalLogBytes uint64
	var totalAssertionPayloadBytes uint64
	var nonTemporal uint64
	var nonKnowledgeReceiptLeaves uint64
	var previousSequence uint64
	for i, leaf := range inventory.LogLeaves {
		if leaf.LeafIndex != uint64(i) {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionLeafCoverage
		}
		if leaf.OwnerSequence == 0 || leaf.OwnerSequence > binding.OwnerSequence ||
			(i > 0 && leaf.OwnerSequence <= previousSequence) {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionSequenceOrder
		}
		expectedLeafIndex, ok := ownerLeafIndexForSequenceV1(binding, leaf.OwnerSequence)
		if !ok || expectedLeafIndex != uint64(i) {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionSequenceOrder
		}
		leafBytes := uint64(len(leaf.EntryBytes))
		if leafBytes > maxProjectionReceiptBytesV1-totalLogBytes {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionLeafCoverage
		}
		totalLogBytes += leafBytes
		previousSequence = leaf.OwnerSequence

		projection, hasProjection := projectionsByLeaf[leaf.LeafIndex]
		isKnowledgeReceipt := bytes.HasPrefix(leaf.EntryBytes, []byte(canonicalKnowledgeReceiptMagicV1))
		looksLikeKnowledgeReceipt := bytes.HasPrefix(leaf.EntryBytes, []byte(canonicalKnowledgeReceiptStemV1))
		if looksLikeKnowledgeReceipt && !isKnowledgeReceipt {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptClass
		}
		if !isKnowledgeReceipt {
			if hasProjection {
				return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptClass
			}
			nonKnowledgeReceiptLeaves++
			continue
		}
		if !hasProjection {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptOmitted
		}
		if projection.ReceiptLogLeafIndex != leaf.LeafIndex ||
			projection.OwnerSequence != leaf.OwnerSequence ||
			!bytes.Equal(projection.CanonicalReceiptEntryBytes, leaf.EntryBytes) {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionInventoryMismatch
		}
		canonical, err := decodeCanonicalKnowledgeReceiptEntryV1(leaf.EntryBytes)
		if err != nil {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptClass
		}
		if canonical.VerifierRef != scope.VerifierRef ||
			canonical.PolicyEpochRef != scope.PolicyEpochRef ||
			canonical.OwnerRef != binding.OwnerRef ||
			canonical.OwnerSequence != leaf.OwnerSequence ||
			canonical.AssertionID != projection.AssertionID {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionInventoryMismatch
		}
		if canonical.ReceiptDigest != projection.ReceiptDigest ||
			canonical.AssertionDigest != projection.AssertionDigest ||
			validateIntervalDigestV1(projection.AssertionDigest) != nil ||
			len(projection.AssertionPayloadBytes) == 0 ||
			len(projection.AssertionPayloadBytes) > maxProjectionAssertionPayloadBytesV1 {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptClass
		}
		payloadBytes := uint64(len(projection.AssertionPayloadBytes))
		if payloadBytes > maxProjectionAssertionPayloadTotalBytesV1-totalAssertionPayloadBytes {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptClass
		}
		totalAssertionPayloadBytes += payloadBytes
		payloadDigest := sha256.Sum256(projection.AssertionPayloadBytes)
		if fmt.Sprintf("sha256:%x", payloadDigest) != projection.AssertionDigest {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptClass
		}
		if projection.Class == ReceiptProjectsIntervalAssertionV1 {
			record := IntervalRecordV1{
				AssertionRef:  projection.AssertionRef,
				ValidFrom:     projection.ValidFrom,
				ValidTo:       projection.ValidTo,
				ReceiptDigest: projection.ReceiptDigest,
			}
			if projection.AssertionRef == "" || projection.AssertionRef != canonical.AssertionID ||
				validateIntervalRecordV1(record) != nil {
				return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptClass
			}
			records = append(records, record)
		} else if projection.Class == ReceiptIsNonTemporalV1 {
			if projection.AssertionRef != "" ||
				projection.ValidFrom != (IntervalInstantV1{}) ||
				projection.ValidTo != (IntervalEndV1{}) {
				return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptClass
			}
			nonTemporal++
		} else {
			return OwnerProjectionReplayAuditV1{}, ErrProjectionReceiptClass
		}
		delete(projectionsByLeaf, leaf.LeafIndex)
	}
	if len(projectionsByLeaf) != 0 {
		return OwnerProjectionReplayAuditV1{}, ErrProjectionInventoryMismatch
	}

	recomputedLogRoot := rfc9162TreeHashLeavesV1(inventory.LogLeaves)
	if fmt.Sprintf("sha256:%x", recomputedLogRoot) != binding.OwnerLogRootDigest {
		return OwnerProjectionReplayAuditV1{}, ErrProjectionInventoryMismatch
	}

	tree, err := NewIntervalTreeV1(scope, records)
	if err != nil {
		return OwnerProjectionReplayAuditV1{}, err
	}
	if tree.RootHash() != binding.IntervalIndexRoot {
		return OwnerProjectionReplayAuditV1{}, ErrProjectionIndexRootMismatch
	}

	inventoryDigest := hashAcceptedReceiptInventoryV1(scope, binding, inventory)
	auditDigest := hashOwnerProjectionAuditV1(
		scope, binding, inventoryDigest, tree.RootHash(),
		uint64(len(inventory.Receipts)), nonKnowledgeReceiptLeaves, uint64(len(records)), nonTemporal,
	)
	hasGaps := len(binding.Gaps) > 0
	return OwnerProjectionReplayAuditV1{
		Disposition:                     ProjectionMatchesSuppliedAcceptedInventoryV1,
		ReceiptInventoryAuthentication:  ReceiptLogRootRecomputedButTrustExternalV1,
		ProjectionMappingAuthentication: ProjectionMappingAuthenticationNotEvaluatedV1,
		OwnerRef:                        binding.OwnerRef,
		OwnerHistoryRef:                 binding.OwnerHistoryRef,
		OwnerSequenceCut:                binding.OwnerSequence,
		TreeSize:                        binding.TreeSize,
		ReceiptCount:                    uint64(len(inventory.Receipts)),
		NonKnowledgeReceiptLeafCount:    nonKnowledgeReceiptLeaves,
		IntervalAssertionCount:          uint64(len(records)),
		NonTemporalReceiptCount:         nonTemporal,
		InventoryDigest:                 inventoryDigest,
		DerivedIntervalIndexRoot:        tree.RootHash(),
		AuditDigest:                     auditDigest,
		RecomputedOwnerLogRoot:          recomputedLogRoot,
		OwnerLogRootMatches:             true,
		HasOwnerGaps:                    hasGaps,
	}, nil
}

// VerifyOwnerProjectionReplayAuditV1 also checks that the computed audit digest is the exact
// digest committed by the owner binding / verifier checkpoint.
func VerifyOwnerProjectionReplayAuditV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventory AcceptedReceiptInventoryV1,
) (OwnerProjectionReplayAuditV1, error) {
	audit, err := ComputeOwnerProjectionReplayAuditV1(scope, binding, inventory)
	if err != nil {
		return OwnerProjectionReplayAuditV1{}, err
	}
	if binding.ProjectionAuditDigest == "" ||
		binding.ProjectionAuditDigest != fmt.Sprintf("sha256:%x", audit.AuditDigest) {
		return OwnerProjectionReplayAuditV1{}, ErrProjectionAuditMismatch
	}
	return audit, nil
}

func ownerSequenceIsGapV1(gaps []OwnerGapRangeV1, sequence uint64) bool {
	for _, gap := range gaps {
		if sequence < gap.First {
			return false
		}
		if sequence <= gap.Last {
			return true
		}
	}
	return false
}

func hashAcceptedReceiptInventoryV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventory AcceptedReceiptInventoryV1,
) [32]byte {
	// Stream the canonical V1 preimage directly into SHA-256. The byte order and
	// field framing intentionally match the original bytes.Buffer implementation.
	digest := sha256.New()
	writeProjectionByteV1(digest, 0x50)
	_, _ = io.WriteString(digest, projectionInventoryDomainV1)
	writeProjectionScopeV1(digest, scope)
	writeProjectionStringV1(digest, binding.OwnerRef)
	writeProjectionStringV1(digest, binding.OwnerHistoryRef)
	writeProjectionUint64V1(digest, binding.OwnerSequence)
	writeProjectionUint64V1(digest, binding.TreeSize)
	writeProjectionStringV1(digest, binding.OwnerLogRootDigest)

	// Commit every owner-log leaf, including non-knowledge events, without
	// materializing a second copy of the entire inventory preimage.
	writeProjectionUint64V1(digest, uint64(len(inventory.LogLeaves)))
	for _, leaf := range inventory.LogLeaves {
		writeProjectionUint64V1(digest, leaf.LeafIndex)
		writeProjectionUint64V1(digest, leaf.OwnerSequence)
		writeProjectionUint32V1(digest, uint32(len(leaf.EntryBytes)))
		_, _ = digest.Write(leaf.EntryBytes)
	}

	// Commit each explicit semantic projection in its supplied canonical order.
	writeProjectionUint64V1(digest, uint64(len(inventory.Receipts)))
	for _, receipt := range inventory.Receipts {
		writeProjectionUint64V1(digest, receipt.ReceiptLogLeafIndex)
		writeProjectionUint64V1(digest, receipt.OwnerSequence)
		writeProjectionStringV1(digest, receipt.ReceiptDigest)
		writeProjectionStringV1(digest, receipt.AssertionDigest)
		writeProjectionUint32V1(digest, uint32(len(receipt.AssertionPayloadBytes)))
		_, _ = digest.Write(receipt.AssertionPayloadBytes)
		writeProjectionUint32V1(digest, uint32(len(receipt.CanonicalReceiptEntryBytes)))
		_, _ = digest.Write(receipt.CanonicalReceiptEntryBytes)
		writeProjectionStringV1(digest, receipt.AssertionID)
		writeProjectionByteV1(digest, byte(receipt.Class))
		if receipt.Class == ReceiptProjectsIntervalAssertionV1 {
			record := IntervalRecordV1{
				AssertionRef:  receipt.AssertionRef,
				ValidFrom:     receipt.ValidFrom,
				ValidTo:       receipt.ValidTo,
				ReceiptDigest: receipt.ReceiptDigest,
			}
			writeProjectionRecordV1(digest, record)
		}
	}
	return projectionHashSumV1(digest)
}

func hashOwnerProjectionAuditV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventoryDigest [32]byte,
	indexRoot [32]byte,
	receiptCount uint64,
	nonKnowledgeReceiptLeafCount uint64,
	intervalCount uint64,
	nonTemporalCount uint64,
) [32]byte {
	digest := sha256.New()
	writeProjectionByteV1(digest, 0x51)
	_, _ = io.WriteString(digest, projectionAuditDomainV1)
	writeProjectionScopeV1(digest, scope)
	writeProjectionStringV1(digest, binding.OwnerRef)
	writeProjectionStringV1(digest, binding.OwnerHistoryRef)
	writeProjectionUint64V1(digest, binding.OwnerSequence)
	writeProjectionUint64V1(digest, binding.TreeSize)
	writeProjectionStringV1(digest, binding.OwnerLogRootDigest)
	_, _ = digest.Write(inventoryDigest[:])
	_, _ = digest.Write(indexRoot[:])
	writeProjectionUint64V1(digest, receiptCount)
	writeProjectionUint64V1(digest, nonKnowledgeReceiptLeafCount)
	writeProjectionUint64V1(digest, intervalCount)
	writeProjectionUint64V1(digest, nonTemporalCount)
	writeProjectionUint32V1(digest, uint32(len(binding.Gaps)))
	for _, gap := range binding.Gaps {
		writeProjectionUint64V1(digest, gap.First)
		writeProjectionUint64V1(digest, gap.Last)
	}
	return projectionHashSumV1(digest)
}

func writeProjectionByteV1(dst hash.Hash, value byte) {
	var encoded [1]byte
	encoded[0] = value
	_, _ = dst.Write(encoded[:])
}

func writeProjectionUint32V1(dst hash.Hash, value uint32) {
	var encoded [4]byte
	binary.BigEndian.PutUint32(encoded[:], value)
	_, _ = dst.Write(encoded[:])
}

func writeProjectionUint64V1(dst hash.Hash, value uint64) {
	var encoded [8]byte
	binary.BigEndian.PutUint64(encoded[:], value)
	_, _ = dst.Write(encoded[:])
}

func writeProjectionInt64V1(dst hash.Hash, value int64) {
	writeProjectionUint64V1(dst, uint64(value))
}

func writeProjectionStringV1(dst hash.Hash, value string) {
	writeProjectionUint32V1(dst, uint32(len(value)))
	_, _ = io.WriteString(dst, value)
}

func writeProjectionScopeV1(dst hash.Hash, scope IntervalScopeV1) {
	writeProjectionStringV1(dst, scope.VerifierRef)
	writeProjectionStringV1(dst, scope.PolicyEpochRef)
	writeProjectionStringV1(dst, scope.NamespaceRef)
	writeProjectionStringV1(dst, scope.SubjectRef)
	writeProjectionStringV1(dst, scope.ClaimID)
	writeProjectionStringV1(dst, scope.SourceFrontierDigest)
}

func writeProjectionRecordV1(dst hash.Hash, record IntervalRecordV1) {
	writeProjectionStringV1(dst, record.AssertionRef)
	writeProjectionInt64V1(dst, record.ValidFrom.Seconds)
	writeProjectionUint32V1(dst, record.ValidFrom.Nanos)
	if record.ValidTo.Open {
		writeProjectionByteV1(dst, 1)
		return
	}
	writeProjectionByteV1(dst, 0)
	writeProjectionInt64V1(dst, record.ValidTo.At.Seconds)
	writeProjectionUint32V1(dst, record.ValidTo.At.Nanos)
}

func projectionHashSumV1(digest hash.Hash) [32]byte {
	var result [32]byte
	copy(result[:], digest.Sum(nil))
	return result
}

func appendIntervalScopeBytesV1(dst *bytes.Buffer, scope IntervalScopeV1) {
	appendForestStringV1(dst, scope.VerifierRef)
	appendForestStringV1(dst, scope.PolicyEpochRef)
	appendForestStringV1(dst, scope.NamespaceRef)
	appendForestStringV1(dst, scope.SubjectRef)
	appendForestStringV1(dst, scope.ClaimID)
	appendForestStringV1(dst, scope.SourceFrontierDigest)
}

func appendIntervalRecordBytesV1(dst *bytes.Buffer, record IntervalRecordV1) {
	appendForestStringV1(dst, record.AssertionRef)
	_ = binary.Write(dst, binary.BigEndian, record.ValidFrom.Seconds)
	_ = binary.Write(dst, binary.BigEndian, record.ValidFrom.Nanos)
	if record.ValidTo.Open {
		dst.WriteByte(1)
		return
	}
	dst.WriteByte(0)
	_ = binary.Write(dst, binary.BigEndian, record.ValidTo.At.Seconds)
	_ = binary.Write(dst, binary.BigEndian, record.ValidTo.At.Nanos)
}

type canonicalKnowledgeReceiptFieldsV1 struct {
	ReceiptID       string
	VerifierRef     string
	PolicyEpochRef  string
	AssertionID     string
	AssertionDigest string
	OwnerRef        string
	OwnerSequence   uint64
	ReceiptDigest   string
}

func decodeCanonicalKnowledgeReceiptEntryV1(entry []byte) (canonicalKnowledgeReceiptFieldsV1, error) {
	var fields canonicalKnowledgeReceiptFieldsV1
	if len(entry) == 0 || len(entry) > 64*1024 {
		return fields, ErrProjectionReceiptClass
	}
	reader := bytes.NewReader(entry)
	magic := make([]byte, len(canonicalKnowledgeReceiptMagicV1))
	if _, err := io.ReadFull(reader, magic); err != nil || string(magic) != canonicalKnowledgeReceiptMagicV1 {
		return fields, ErrProjectionReceiptClass
	}
	stringsOut := []*string{
		&fields.ReceiptID, &fields.VerifierRef, &fields.PolicyEpochRef,
		&fields.AssertionID, &fields.AssertionDigest, &fields.OwnerRef,
	}
	for _, field := range stringsOut {
		value, err := readCanonicalReceiptStringV1(reader)
		if err != nil {
			return fields, err
		}
		*field = value
	}
	if validateIntervalDigestV1(fields.AssertionDigest) != nil {
		return fields, ErrProjectionReceiptClass
	}
	if binary.Read(reader, binary.BigEndian, &fields.OwnerSequence) != nil || fields.OwnerSequence == 0 {
		return fields, ErrProjectionReceiptClass
	}
	var dependencyCount uint32
	if binary.Read(reader, binary.BigEndian, &dependencyCount) != nil || dependencyCount > maxProjectionDependenciesV1 {
		return fields, ErrProjectionReceiptClass
	}
	previousOwner := ""
	var previousSequence uint64
	for i := uint32(0); i < dependencyCount; i++ {
		owner, err := readCanonicalReceiptStringV1(reader)
		if err != nil {
			return fields, err
		}
		var sequence uint64
		if binary.Read(reader, binary.BigEndian, &sequence) != nil || sequence == 0 {
			return fields, ErrProjectionReceiptClass
		}
		if owner == fields.OwnerRef && sequence >= fields.OwnerSequence {
			return fields, ErrProjectionReceiptClass
		}
		if i > 0 && (owner < previousOwner || (owner == previousOwner && sequence <= previousSequence)) {
			return fields, ErrProjectionReceiptClass
		}
		previousOwner, previousSequence = owner, sequence
	}
	if reader.Len() != 0 {
		return fields, ErrProjectionReceiptClass
	}
	sum := sha256.Sum256(entry)
	fields.ReceiptDigest = fmt.Sprintf("sha256:%x", sum)
	return fields, nil
}

func readCanonicalReceiptStringV1(reader *bytes.Reader) (string, error) {
	var length uint32
	if binary.Read(reader, binary.BigEndian, &length) != nil ||
		length == 0 || length > 1_024 || uint64(length) > uint64(reader.Len()) {
		return "", ErrProjectionReceiptClass
	}
	data := make([]byte, int(length))
	if _, err := io.ReadFull(reader, data); err != nil || !utf8.Valid(data) {
		return "", ErrProjectionReceiptClass
	}
	value := string(data)
	if strings.TrimSpace(value) == "" {
		return "", ErrProjectionReceiptClass
	}
	return value, nil
}

func ownerLeafIndexForSequenceV1(binding OwnerIntervalIndexBindingV1, sequence uint64) (uint64, bool) {
	if sequence == 0 || sequence > binding.OwnerSequence || ownerSequenceIsGapV1(binding.Gaps, sequence) {
		return 0, false
	}
	var missingBefore uint64
	for _, gap := range binding.Gaps {
		if gap.Last >= sequence {
			break
		}
		width := gap.Last - gap.First + 1
		if ^uint64(0)-missingBefore < width {
			return 0, false
		}
		missingBefore += width
	}
	if sequence-1 < missingBefore {
		return 0, false
	}
	return sequence - 1 - missingBefore, true
}

func rfc9162LeafHashV1(entry []byte) [32]byte {
	preimage := make([]byte, 1+len(entry))
	preimage[0] = 0x00
	copy(preimage[1:], entry)
	return sha256.Sum256(preimage)
}

func rfc9162NodeHashV1(left, right [32]byte) [32]byte {
	var preimage [65]byte
	preimage[0] = 0x01
	copy(preimage[1:33], left[:])
	copy(preimage[33:], right[:])
	return sha256.Sum256(preimage[:])
}

func rfc9162LargestPowerOfTwoLessThanV1(value int) int {
	power := 1
	for power<<1 < value {
		power <<= 1
	}
	return power
}

func rfc9162TreeHashV1(entries [][]byte) [32]byte {
	if len(entries) == 0 {
		return sha256.Sum256(nil)
	}
	leaves := make([][32]byte, len(entries))
	for i, entry := range entries {
		leaves[i] = rfc9162LeafHashV1(entry)
	}
	var treeHash func([][32]byte) [32]byte
	treeHash = func(values [][32]byte) [32]byte {
		switch len(values) {
		case 0:
			return sha256.Sum256(nil)
		case 1:
			return values[0]
		default:
			split := rfc9162LargestPowerOfTwoLessThanV1(len(values))
			left := treeHash(values[:split])
			right := treeHash(values[split:])
			return rfc9162NodeHashV1(left, right)
		}
	}
	return treeHash(leaves)
}

// rfc9162TreeHashLeavesV1 computes the RFC 9162 Merkle Tree Hash in one pass.
// It retains only the uncombined binary peaks, so auxiliary hash memory is O(log n).
// The input order is significant and must already be the canonical leaf-index order.
func rfc9162TreeHashLeavesV1(leaves []OwnerLogLeafV1) [32]byte {
	if len(leaves) == 0 {
		return sha256.Sum256(nil)
	}

	peaks := make([][32]byte, 0, 64)
	for leafIndex, leaf := range leaves {
		node := rfc9162LeafHashV1(leaf.EntryBytes)
		carry := uint64(leafIndex)
		for carry&1 == 1 {
			if len(peaks) == 0 {
				// This cannot occur for a valid append sequence, but fail closed
				// instead of indexing outside the peak stack.
				return [32]byte{}
			}
			left := peaks[len(peaks)-1]
			peaks = peaks[:len(peaks)-1]
			node = rfc9162NodeHashV1(left, node)
			carry >>= 1
		}
		peaks = append(peaks, node)
	}

	// The remaining peaks represent descending left-to-right power-of-two
	// subtrees. Fold right-to-left to match RFC 9162's largest-power split.
	root := peaks[len(peaks)-1]
	for i := len(peaks) - 2; i >= 0; i-- {
		root = rfc9162NodeHashV1(peaks[i], root)
	}
	return root
}
