package temporalrange

import (
	"bytes"
	"fmt"
	"testing"
)

type endpointFixtureReceiptV1 struct {
	Assertion TemporalEndpointAssertionV1
	Sequence  uint64
}

func endpointFixtureV1(
	t *testing.T,
	scope IntervalScopeV1,
	fixtures []endpointFixtureReceiptV1,
) (OwnerIntervalIndexBindingV1, AcceptedReceiptInventoryV1, []TemporalIntervalProjectionV1) {
	return endpointFixtureForOwnerV1(t, scope, fixtures, "owner:temporal-fixture", "history:temporal-fixture:v1")
}

func endpointFixtureForOwnerV1(
	t *testing.T,
	scope IntervalScopeV1,
	fixtures []endpointFixtureReceiptV1,
	owner string,
	history string,
) (OwnerIntervalIndexBindingV1, AcceptedReceiptInventoryV1, []TemporalIntervalProjectionV1) {
	t.Helper()
	if len(fixtures) == 0 {
		t.Fatal("endpoint fixture must contain at least one receipt")
	}
	logLeaves := make([]OwnerLogLeafV1, 0, len(fixtures))
	receipts := make([]AcceptedReceiptProjectionV1, 0, len(fixtures))
	logEntries := make([][]byte, 0, len(fixtures))
	for i, fixture := range fixtures {
		if fixture.Sequence == 0 {
			fixture.Sequence = uint64(i + 1)
		}
		payload, err := EncodeTemporalEndpointAssertionV1(fixture.Assertion)
		if err != nil {
			t.Fatalf("encode endpoint %q: %v", fixture.Assertion.AssertionID, err)
		}
		assertionDigest := receiptDigestFixtureV1(payload)
		entry := canonicalReceiptFixtureV1(
			scope,
			fmt.Sprintf("receipt:%03d", i+1),
			fixture.Assertion.AssertionID,
			assertionDigest,
			owner,
			fixture.Sequence,
		)
		receiptDigest := receiptDigestFixtureV1(entry)
		leafIndex := uint64(i)
		logLeaves = append(logLeaves, OwnerLogLeafV1{
			LeafIndex: leafIndex, OwnerSequence: fixture.Sequence, EntryBytes: entry,
		})
		logEntries = append(logEntries, entry)
		receipts = append(receipts, AcceptedReceiptProjectionV1{
			ReceiptLogLeafIndex:        leafIndex,
			OwnerSequence:              fixture.Sequence,
			ReceiptDigest:              receiptDigest,
			AssertionDigest:            assertionDigest,
			AssertionPayloadBytes:      payload,
			CanonicalReceiptEntryBytes: entry,
			AssertionID:                fixture.Assertion.AssertionID,
			Class:                      ReceiptProjectsIntervalAssertionV1,
		})
	}
	logRoot := rfc9162TreeHashV1(logEntries)
	binding := OwnerIntervalIndexBindingV1{
		OwnerRef:           owner,
		OwnerHistoryRef:    history,
		OwnerSequence:      uint64(len(fixtures)),
		TreeSize:           uint64(len(fixtures)),
		OwnerLogRootDigest: fmt.Sprintf("sha256:%x", logRoot),
	}
	inventory := AcceptedReceiptInventoryV1{
		OwnerRef:           binding.OwnerRef,
		OwnerHistoryRef:    binding.OwnerHistoryRef,
		OwnerSequenceCut:   binding.OwnerSequence,
		TreeSize:           binding.TreeSize,
		OwnerLogRootDigest: binding.OwnerLogRootDigest,
		LogLeaves:          logLeaves,
		Receipts:           receipts,
	}
	projections, err := ProjectTemporalEndpointIntervalsV1(scope, binding, inventory)
	if err != nil {
		return binding, inventory, nil
	}
	records := make([]IntervalRecordV1, len(projections))
	for i := range projections {
		records[i] = projections[i].Record
	}
	tree, err := NewIntervalTreeV1(scope, records)
	if err != nil {
		t.Fatalf("build expected interval tree: %v", err)
	}
	binding.IntervalIndexRoot = tree.RootHash()
	return binding, inventory, projections
}

func endpointAssertionFixtureV1(id, intervalRef string, kind TemporalEndpointKindV1, seconds int64, nanos uint32) TemporalEndpointAssertionV1 {
	return TemporalEndpointAssertionV1{
		AssertionID:         id,
		SubjectRef:          "subject:grant:42",
		ClaimID:             "claim:active",
		ValidityIntervalRef: intervalRef,
		Kind:                kind,
		Instant:             IntervalInstantV1{Seconds: seconds, Nanos: nanos},
	}
}

func TestTemporalEndpointPayloadRoundTripAndExactInstant(t *testing.T) {
	cases := []TemporalEndpointAssertionV1{
		endpointAssertionFixtureV1("assertion:start", "interval:A", TemporalEndpointValidFromV1, -1, 999_999_999),
		endpointAssertionFixtureV1("assertion:end", "interval:A", TemporalEndpointValidToV1, 0, 1),
		endpointAssertionFixtureV1("assertion:open", "interval:B", TemporalEndpointOpenEndV1, 0, 0),
	}
	for _, want := range cases {
		encoded, err := EncodeTemporalEndpointAssertionV1(want)
		if err != nil {
			t.Fatal(err)
		}
		got, err := DecodeTemporalEndpointAssertionV1(encoded)
		if err != nil {
			t.Fatal(err)
		}
		if got != want {
			t.Fatalf("round-trip mismatch: got %+v want %+v", got, want)
		}
		reencoded, err := EncodeTemporalEndpointAssertionV1(got)
		if err != nil || !bytes.Equal(encoded, reencoded) {
			t.Fatalf("encoding is not canonical: %v", err)
		}
	}
}

func TestTemporalEndpointDecoderRejectsMalformedEncodings(t *testing.T) {
	valid, err := EncodeTemporalEndpointAssertionV1(
		endpointAssertionFixtureV1("assertion:start", "interval:A", TemporalEndpointValidFromV1, 1, 2),
	)
	if err != nil {
		t.Fatal(err)
	}
	cases := map[string][]byte{
		"bad magic": append([]byte("BADMAGIC"), valid[8:]...),
		"truncated": valid[:len(valid)-1],
		"trailing":  append(append([]byte(nil), valid...), 0),
		"unknown kind": func() []byte {
			changed := append([]byte(nil), valid...)
			changed[len(changed)-13] = 0xff
			return changed
		}(),
		"invalid utf8": func() []byte {
			changed := append([]byte(nil), valid...)
			changed[10] = 0xff
			return changed
		}(),
	}
	for name, payload := range cases {
		t.Run(name, func(t *testing.T) {
			if _, err := DecodeTemporalEndpointAssertionV1(payload); err == nil {
				t.Fatal("malformed endpoint payload accepted")
			}
		})
	}
	open := endpointAssertionFixtureV1("assertion:open", "interval:A", TemporalEndpointOpenEndV1, 1, 0)
	if _, err := EncodeTemporalEndpointAssertionV1(open); err == nil {
		t.Fatal("OPEN endpoint accepted an implicit timestamp")
	}
	invalidNanos := endpointAssertionFixtureV1("assertion:bad-nanos", "interval:A", TemporalEndpointValidFromV1, 1, 1_000_000_000)
	if _, err := EncodeTemporalEndpointAssertionV1(invalidNanos); err == nil {
		t.Fatal("invalid nanoseconds accepted")
	}
}

func TestTemporalEndpointMapperSeparatesDisjointValidityEpisodes(t *testing.T) {
	scope := intervalScopeFixtureV1()
	fixtures := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
		{Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 20, 0)},
		{Assertion: endpointAssertionFixtureV1("start:B", "interval:B", TemporalEndpointValidFromV1, 30, 0)},
		{Assertion: endpointAssertionFixtureV1("end:B", "interval:B", TemporalEndpointValidToV1, 40, 0)},
	}
	binding, inventory, projections := endpointFixtureV1(t, scope, fixtures)
	if len(projections) != 2 {
		t.Fatalf("got %d intervals, want 2", len(projections))
	}
	if projections[0].ValidityIntervalRef != "interval:A" ||
		projections[1].ValidityIntervalRef != "interval:B" {
		t.Fatalf("intervals not sorted or paired by identity: %+v", projections)
	}
	if projections[0].StartAssertionID != "start:A" || projections[0].EndAssertionID != "end:A" ||
		projections[1].StartAssertionID != "start:B" || projections[1].EndAssertionID != "end:B" {
		t.Fatalf("cross-interval endpoint pairing: %+v", projections)
	}
	if projections[0].Record.ValidFrom != intervalPointV1(10, 0) ||
		projections[0].Record.ValidTo != intervalFiniteV1(20, 0) ||
		projections[1].Record.ValidFrom != intervalPointV1(30, 0) ||
		projections[1].Record.ValidTo != intervalFiniteV1(40, 0) {
		t.Fatalf("unexpected interval bounds: %+v", projections)
	}
	audit, err := ComputeOwnerEndpointProjectionReplayAuditV1(scope, binding, inventory)
	if err != nil {
		t.Fatal(err)
	}
	if audit.ProjectionMappingAuthentication != ProjectionMappedFromCanonicalValidityEndpointsV1 ||
		!audit.OwnerLogRootMatches || audit.IntervalAssertionCount != 2 {
		t.Fatalf("mapping audit did not preserve qualification boundary: %+v", audit)
	}
	if audit.DerivedIntervalIndexRoot != binding.IntervalIndexRoot {
		t.Fatal("derived interval root does not match the bound root")
	}
}

func TestTemporalEndpointMapperRejectsCrossIntervalEndpointPairing(t *testing.T) {
	scope := intervalScopeFixtureV1()
	fixtures := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
		{Assertion: endpointAssertionFixtureV1("end:B", "interval:B", TemporalEndpointValidToV1, 20, 0)},
	}
	binding, inventory, _ := endpointFixtureV1(t, scope, fixtures)
	_, err := ProjectTemporalEndpointIntervalsV1(scope, binding, inventory)
	if err != ErrTemporalEndpointIncomplete {
		t.Fatalf("cross-interval endpoints must not pair: got %v", err)
	}
}

func TestTemporalEndpointMapperRequiresExplicitOpenEnd(t *testing.T) {
	scope := intervalScopeFixtureV1()
	incomplete := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
	}
	binding, inventory, _ := endpointFixtureV1(t, scope, incomplete)
	if _, err := ProjectTemporalEndpointIntervalsV1(scope, binding, inventory); err != ErrTemporalEndpointIncomplete {
		t.Fatalf("missing end must be Indeterminate/incomplete, got %v", err)
	}

	open := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
		{Assertion: endpointAssertionFixtureV1("open:A", "interval:A", TemporalEndpointOpenEndV1, 0, 0)},
	}
	_, inventory, projections := endpointFixtureV1(t, scope, open)
	if len(projections) != 1 || !projections[0].ExplicitOpenEnd || !projections[0].Record.ValidTo.Open {
		t.Fatalf("explicit open endpoint not preserved: %+v", projections)
	}
	auditBinding, _, _ := endpointFixtureV1(t, scope, open)
	auditBinding.IntervalIndexRoot = [32]byte{}
	records := []IntervalRecordV1{projections[0].Record}
	tree, err := NewIntervalTreeV1(scope, records)
	if err != nil {
		t.Fatal(err)
	}
	auditBinding.IntervalIndexRoot = tree.RootHash()
	if _, err := ComputeOwnerEndpointProjectionReplayAuditV1(scope, auditBinding, inventory); err != nil {
		t.Fatal(err)
	}
}

func TestTemporalEndpointMapperRejectsDuplicateAndConflictingEndpoints(t *testing.T) {
	scope := intervalScopeFixtureV1()
	cases := map[string][]endpointFixtureReceiptV1{
		"duplicate start": {
			{Assertion: endpointAssertionFixtureV1("start:A1", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
			{Assertion: endpointAssertionFixtureV1("start:A2", "interval:A", TemporalEndpointValidFromV1, 11, 0)},
			{Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 20, 0)},
		},
		"duplicate finite end": {
			{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
			{Assertion: endpointAssertionFixtureV1("end:A1", "interval:A", TemporalEndpointValidToV1, 20, 0)},
			{Assertion: endpointAssertionFixtureV1("end:A2", "interval:A", TemporalEndpointValidToV1, 21, 0)},
		},
		"finite plus open": {
			{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
			{Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 20, 0)},
			{Assertion: endpointAssertionFixtureV1("open:A", "interval:A", TemporalEndpointOpenEndV1, 0, 0)},
		},
	}
	for name, fixtures := range cases {
		t.Run(name, func(t *testing.T) {
			binding, inventory, _ := endpointFixtureV1(t, scope, fixtures)
			_, err := ProjectTemporalEndpointIntervalsV1(scope, binding, inventory)
			if err != ErrTemporalEndpointConflict {
				t.Fatalf("competing endpoints must fail closed: got %v", err)
			}
		})
	}
}

func TestTemporalEndpointMapperRejectsWrongScopeAndTamperedPayload(t *testing.T) {
	scope := intervalScopeFixtureV1()
	fixtures := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
		{Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 20, 0)},
	}
	binding, inventory, _ := endpointFixtureV1(t, scope, fixtures)
	wrongScope := scope
	wrongScope.SubjectRef = "subject:elsewhere"
	if _, err := ProjectTemporalEndpointIntervalsV1(wrongScope, binding, inventory); err == nil {
		t.Fatal("scope substitution accepted")
	}
	tampered := inventory
	tampered.Receipts = append([]AcceptedReceiptProjectionV1(nil), inventory.Receipts...)
	tampered.Receipts[0].AssertionPayloadBytes = append([]byte(nil), inventory.Receipts[0].AssertionPayloadBytes...)
	tampered.Receipts[0].AssertionPayloadBytes[len(tampered.Receipts[0].AssertionPayloadBytes)-1] ^= 1
	if _, err := ProjectTemporalEndpointIntervalsV1(scope, binding, tampered); err == nil {
		t.Fatal("payload tampering accepted")
	}
	tampered = inventory
	tampered.LogLeaves = append([]OwnerLogLeafV1(nil), inventory.LogLeaves...)
	tampered.LogLeaves[0].EntryBytes = append([]byte(nil), inventory.LogLeaves[0].EntryBytes...)
	tampered.LogLeaves[0].EntryBytes[len(tampered.LogLeaves[0].EntryBytes)-1] ^= 1
	if _, err := ProjectTemporalEndpointIntervalsV1(scope, binding, tampered); err == nil {
		t.Fatal("owner log tampering accepted")
	}
}

func TestTemporalEndpointMapperProjectionDigestIsDeterministic(t *testing.T) {
	scope := intervalScopeFixtureV1()
	fixtures := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 125_000_000)},
		{Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 30, 750_000_000)},
	}
	binding, inventory, first := endpointFixtureV1(t, scope, fixtures)
	second, err := ProjectTemporalEndpointIntervalsV1(scope, binding, inventory)
	if err != nil {
		t.Fatal(err)
	}
	if len(first) != 1 || len(second) != 1 ||
		first[0].ProjectionDigest != second[0].ProjectionDigest ||
		first[0].Record.ReceiptDigest != second[0].Record.ReceiptDigest {
		t.Fatalf("endpoint projection commitment is not deterministic: first=%+v second=%+v", first, second)
	}
}

func TestTemporalEndpointMapperHonorsOwnerSequenceGaps(t *testing.T) {
	scope := intervalScopeFixtureV1()
	fixtures := []endpointFixtureReceiptV1{
		{
			Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0),
			Sequence:  1,
		},
		{
			Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 20, 0),
			Sequence:  3,
		},
	}
	binding, inventory, _ := endpointFixtureV1(t, scope, fixtures)
	binding.OwnerSequence = 3
	binding.Gaps = []OwnerGapRangeV1{{First: 2, Last: 2}}
	inventory.OwnerSequenceCut = 3

	projections, err := ProjectTemporalEndpointIntervalsV1(scope, binding, inventory)
	if err != nil {
		t.Fatal(err)
	}
	if len(projections) != 1 || projections[0].StartAssertionID != "start:A" ||
		projections[0].EndAssertionID != "end:A" {
		t.Fatalf("gap changed endpoint pairing: %+v", projections)
	}
	tree, err := NewIntervalTreeV1(scope, []IntervalRecordV1{projections[0].Record})
	if err != nil {
		t.Fatal(err)
	}
	binding.IntervalIndexRoot = tree.RootHash()
	audit, err := ComputeOwnerEndpointProjectionReplayAuditV1(scope, binding, inventory)
	if err != nil {
		t.Fatal(err)
	}
	if !audit.HasOwnerGaps || audit.OwnerSequenceCut != 3 || audit.TreeSize != 2 {
		t.Fatalf("gap provenance missing from audit: %+v", audit)
	}
}
