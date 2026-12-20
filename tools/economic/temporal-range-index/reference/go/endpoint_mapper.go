package temporalrange

import (
	"bytes"
	"crypto/sha256"
	"encoding/binary"
	"errors"
	"fmt"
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
	AssertionID        string
	SubjectRef         string
	ClaimID            string
	ValidityIntervalRef string
	Kind               TemporalEndpointKindV1
	Instant            IntervalInstantV1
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

var (
	ErrTemporalEndpointMalformed = errors.New("malformed canonical temporal endpoint payload")
	ErrTemporalEndpointScope     = errors.New("temporal endpoint does not match verifier query scope")
	ErrTemporalEndpointConflict  = errors.New("multiple competing endpoints exist for one validity interval")
	ErrTemporalEndpointIncomplete = errors.New("validity interval lacks a start or explicit terminal endpoint")
	ErrTemporalEndpointInventory = errors.New("temporal endpoint inventory does not match owner binding")
)

// EncodeTemporalEndpointAssertionV1 emits the canonical MYCITAE1 endpoint payload.
// Strings are UTF-8, non-empty, length-prefixed with u16 big-endian lengths.
// VALID_FROM and VALID_TO carry seconds+i32? No: exact i64 seconds + u32 nanos.
// OPEN_END carries no instant bytes and is therefore not inferred from omission.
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
	if len(payload) < len(temporalEndpointPayloadMagicV1)+1 || len(payload) > maxTemporalEndpointPayloadBytesV1 {
		return TemporalEndpointAssertionV1{}, ErrTemporalEndpointMalformed
	}
	reader := bytes.NewReader(payload)
	magic := make([]byte, len(temporalEndpointPayloadMagicV1))
	if _, err := reader.Read(magic); err != nil || string(magic) != temporalEndpointPayloadMagicV1 {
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
	if _, err := reader.Read(lengthBytes[:]); err != nil {
		return "", ErrTemporalEndpointMalformed
	}
	length := int(binary.BigEndian.Uint16(lengthBytes[:]))
	if length == 0 || length > maxTemporalEndpointStringBytesV1 || reader.Len() < length {
		return "", ErrTemporalEndpointMalformed
	}
	value := make([]byte, length)
	if _, err := reader.Read(value); err != nil || !utf8.Valid(value) {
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
	if _, err := reader.Read(encoded[:]); err != nil {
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

// ProjectTemporalEndpointIntervalsV1 derives complete intervals from the exact
// endpoint payloads supplied in an accepted owner inventory.
//
// This first profile intentionally has no correction resolver: more than one
// start or terminal endpoint for the same interval reference is Conflict. The
// caller must provide an endpoint set already filtered to the declared frontier;
// causal correction selection is not inferred here. The resulting projection
// digest commits to both endpoint assertion IDs, payload digests and receipt digests.
func ProjectTemporalEndpointIntervalsV1(
	scope IntervalScopeV1,
	binding OwnerIntervalIndexBindingV1,
	inventory AcceptedReceiptInventoryV1,
) ([]TemporalIntervalProjectionV1, error) {
	if validateIntervalScopeV1(scope) != nil ||
		validateIntervalStringV1(binding.OwnerRef) != nil ||
		validateIntervalStringV1(binding.OwnerHistoryRef) != nil ||
		validateIntervalDigestV1(binding.OwnerLogRootDigest) != nil ||
		inventory.OwnerRef != binding.OwnerRef ||
		inventory.OwnerHistoryRef != binding.OwnerHistoryRef ||
		inventory.OwnerSequenceCut != binding.OwnerSequence ||
		inventory.TreeSize != binding.TreeSize ||
		inventory.OwnerLogRootDigest != binding.OwnerLogRootDigest {
		return nil, ErrTemporalEndpointInventory
	}
	if uint64(len(inventory.Receipts)) > maxTemporalEndpointAssertionsV1 {
		return nil, ErrTemporalEndpointInventory
	}

	groups := make(map[string]*temporalEndpointGroupV1)
	for _, projection := range inventory.Receipts {
		if projection.Class == ReceiptIsNonTemporalV1 {
			continue
		}
		if projection.Class != ReceiptProjectsIntervalAssertionV1 ||
			validateIntervalDigestV1(projection.ReceiptDigest) != nil ||
			validateIntervalDigestV1(projection.AssertionDigest) != nil ||
			projection.AssertionID == "" ||
			len(projection.AssertionPayloadBytes) == 0 ||
			len(projection.AssertionPayloadBytes) > maxProjectionAssertionPayloadBytesV1 {
			return nil, ErrTemporalEndpointMalformed
		}
		payloadDigest := sha256.Sum256(projection.AssertionPayloadBytes)
		if fmt.Sprintf("sha256:%x", payloadDigest) != projection.AssertionDigest {
			return nil, ErrTemporalEndpointMalformed
		}
		assertion, err := DecodeTemporalEndpointAssertionV1(projection.AssertionPayloadBytes)
		if err != nil || assertion.AssertionID != projection.AssertionID {
			return nil, ErrTemporalEndpointMalformed
		}
		if assertion.SubjectRef != scope.SubjectRef || assertion.ClaimID != scope.ClaimID {
			return nil, ErrTemporalEndpointScope
		}

		group := groups[assertion.ValidityIntervalRef]
		if group == nil {
			group = &temporalEndpointGroupV1{}
			groups[assertion.ValidityIntervalRef] = group
		}
		entry := &temporalEndpointReceiptV1{Projection: projection, Assertion: assertion}
		switch assertion.Kind {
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
		record := IntervalRecordV1{
			AssertionRef: ref,
			ValidFrom:    start.Assertion.Instant,
			ValidTo:      validTo,
			ReceiptDigest: temporalIntervalProjectionDigestV1(
				scope, binding, ref, start, end, open,
			),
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
		projection.ProjectionDigest = sha256.Sum256(
			[]byte(record.ReceiptDigest),
		)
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
) string {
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
	digest := sha256.Sum256(preimage.Bytes())
	return fmt.Sprintf("sha256:%x", digest)
}

func appendTemporalEndpointReceiptCommitmentV1(dst *bytes.Buffer, entry *temporalEndpointReceiptV1) {
	appendForestStringV1(dst, entry.Assertion.AssertionID)
	appendForestStringV1(dst, entry.Projection.ReceiptDigest)
	appendForestStringV1(dst, entry.Projection.AssertionDigest)
	_ = binary.Write(dst, binary.BigEndian, entry.Projection.OwnerSequence)
	_ = binary.Write(dst, binary.BigEndian, entry.Projection.ReceiptLogLeafIndex)
	if entry.Assertion.Kind == TemporalEndpointValidFromV1 ||
		entry.Assertion.Kind == TemporalEndpointValidToV1 {
		appendIntervalInstantV1(dst, entry.Assertion.Instant)
	}
}
