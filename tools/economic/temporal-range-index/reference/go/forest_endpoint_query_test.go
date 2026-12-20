package temporalrange

import (
	"fmt"
	"testing"
)

func TestEndpointAwareQueryRequiresQueryProofAndEveryOwnerProjection(t *testing.T) {
	scope := intervalScopeFixtureV1()
	fixturesA := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
		{Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 20, 0)},
	}
	fixturesB := []endpointFixtureReceiptV1{
		{
			Assertion: endpointAssertionFixtureV1("start:B", "interval:B", TemporalEndpointValidFromV1, 30, 0),
			Sequence:  1,
		},
		{
			Assertion: endpointAssertionFixtureV1("open:B", "interval:B", TemporalEndpointOpenEndV1, 0, 0),
			Sequence:  3,
		},
	}
	bindingA, inventoryA, projectionsA := endpointFixtureForOwnerV1(
		t, scope, fixturesA, "owner:A", "history:A:v1",
	)
	bindingB, inventoryB, projectionsB := endpointFixtureForOwnerV1(
		t, scope, fixturesB, "owner:B", "history:B:v1",
	)
	bindingB.OwnerSequence = 3
	bindingB.Gaps = []OwnerGapRangeV1{{First: 2, Last: 2}}
	inventoryB.OwnerSequenceCut = 3

	// The mapped projection commitment binds the owner cut and gaps. Rebuild the
	// second owner's index root under the updated declared cut before replay.
	projectionsB, err := ProjectTemporalEndpointIntervalsV1(scope, bindingB, inventoryB)
	if err != nil {
		t.Fatal(err)
	}
	recordsB := make([]IntervalRecordV1, len(projectionsB))
	for i, projection := range projectionsB {
		recordsB[i] = projection.Record
	}
	treeB, err := NewIntervalTreeV1(scope, recordsB)
	if err != nil {
		t.Fatal(err)
	}
	bindingB.IntervalIndexRoot = treeB.RootHash()

	auditA, err := ComputeOwnerEndpointProjectionReplayAuditV1(scope, bindingA, inventoryA)
	if err != nil {
		t.Fatal(err)
	}
	bindingA.ProjectionAuditDigest = fmt.Sprintf("sha256:%x", auditA.AuditDigest)
	auditB, err := ComputeOwnerEndpointProjectionReplayAuditV1(scope, bindingB, inventoryB)
	if err != nil {
		t.Fatal(err)
	}
	bindingB.ProjectionAuditDigest = fmt.Sprintf("sha256:%x", auditB.AuditDigest)

	manifest := TemporalFrontierIndexManifestV1{
		VerifierRef:     scope.VerifierRef,
		PolicyEpochRef:  scope.PolicyEpochRef,
		FrontierDigest:  scope.SourceFrontierDigest,
		IntervalProfile: intervalProfileV1,
		QueryScope:      scope,
		Owners:          []OwnerIntervalIndexBindingV1{bindingA, bindingB},
	}
	forestRoot, err := TemporalFrontierForestRootV1(manifest)
	if err != nil {
		t.Fatal(err)
	}
	treeA, err := NewIntervalTreeV1(scope, []IntervalRecordV1{projectionsA[0].Record})
	if err != nil {
		t.Fatal(err)
	}
	treeB, err := NewIntervalTreeV1(scope, []IntervalRecordV1{projectionsB[0].Record})
	if err != nil {
		t.Fatal(err)
	}
	query := intervalPointV1(15, 0)
	proofA, err := treeA.ProvePointQueryV1(query)
	if err != nil {
		t.Fatal(err)
	}
	proofB, err := treeB.ProvePointQueryV1(query)
	if err != nil {
		t.Fatal(err)
	}
	queryProof := TemporalFrontierQueryProofV1{
		Manifest: manifest,
		Query:    query,
		OwnerProofs: []OwnerIntervalQueryProofV1{
			{OwnerRef: "owner:A", Proof: proofA},
			{OwnerRef: "owner:B", Proof: proofB},
		},
	}

	result, err := VerifyTemporalFrontierEndpointAwareQueryV1(
		scope.VerifierRef,
		scope.PolicyEpochRef,
		scope.SourceFrontierDigest,
		scope,
		[]string{"owner:B", "owner:A"},
		query,
		queryProof,
		forestRoot,
		[]AcceptedReceiptInventoryV1{inventoryA, inventoryB},
	)
	if err != nil {
		t.Fatal(err)
	}
	if result.Query.Disposition != CompleteForDeclaredIndexForestV1 ||
		result.Query.ProjectionCompleteness != ProjectionMappedForDeclaredOwnerInventoriesV1 {
		t.Fatalf("query did not carry strict endpoint mapping status: %+v", result.Query)
	}
	if result.Query.OwnerCount != 2 || !result.Query.HasOwnerGaps ||
		result.ProjectionReplay.ProjectionMappingAuthentication != ProjectionMappedFromCanonicalValidityEndpointsV1 {
		t.Fatalf("query lost owner or gap evidence: %+v", result)
	}
	if len(result.Query.Records) != 1 || result.Query.Records[0].OwnerRef != "owner:A" ||
		result.Query.Records[0].Record.AssertionRef != "interval:A" {
		t.Fatalf("unexpected point-query result: %+v", result.Query.Records)
	}

	changedInventory := inventoryB
	changedInventory.LogLeaves = append([]OwnerLogLeafV1(nil), inventoryB.LogLeaves...)
	changedInventory.LogLeaves[0].EntryBytes = append([]byte(nil), inventoryB.LogLeaves[0].EntryBytes...)
	changedInventory.LogLeaves[0].EntryBytes[len(changedInventory.LogLeaves[0].EntryBytes)-1] ^= 1
	if _, err := VerifyTemporalFrontierEndpointAwareQueryV1(
		scope.VerifierRef, scope.PolicyEpochRef, scope.SourceFrontierDigest,
		scope, []string{"owner:A", "owner:B"}, query, queryProof, forestRoot,
		[]AcceptedReceiptInventoryV1{inventoryA, changedInventory},
	); err == nil {
		t.Fatal("query accepted a tampered owner inventory")
	}
}

func TestEndpointAwareQueryRejectsQueryProofAndRootSubstitution(t *testing.T) {
	scope := intervalScopeFixtureV1()
	fixtures := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
		{Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 20, 0)},
	}
	binding, inventory, projections := endpointFixtureForOwnerV1(t, scope, fixtures, "owner:A", "history:A:v1")
	audit, err := ComputeOwnerEndpointProjectionReplayAuditV1(scope, binding, inventory)
	if err != nil {
		t.Fatal(err)
	}
	binding.ProjectionAuditDigest = fmt.Sprintf("sha256:%x", audit.AuditDigest)
	manifest := TemporalFrontierIndexManifestV1{
		VerifierRef: scope.VerifierRef, PolicyEpochRef: scope.PolicyEpochRef,
		FrontierDigest: scope.SourceFrontierDigest, IntervalProfile: intervalProfileV1,
		QueryScope: scope, Owners: []OwnerIntervalIndexBindingV1{binding},
	}
	root, err := TemporalFrontierForestRootV1(manifest)
	if err != nil {
		t.Fatal(err)
	}
	tree, err := NewIntervalTreeV1(scope, []IntervalRecordV1{projections[0].Record})
	if err != nil {
		t.Fatal(err)
	}
	query := intervalPointV1(15, 0)
	proof, err := tree.ProvePointQueryV1(query)
	if err != nil {
		t.Fatal(err)
	}
	queryProof := TemporalFrontierQueryProofV1{
		Manifest: manifest, Query: query,
		OwnerProofs: []OwnerIntervalQueryProofV1{{OwnerRef: "owner:A", Proof: proof}},
	}

	wrongQuery := intervalPointV1(16, 0)
	if _, err := VerifyTemporalFrontierEndpointAwareQueryV1(
		scope.VerifierRef, scope.PolicyEpochRef, scope.SourceFrontierDigest,
		scope, []string{"owner:A"}, wrongQuery, queryProof, root,
		[]AcceptedReceiptInventoryV1{inventory},
	); err != ErrIntervalQueryMismatch {
		t.Fatalf("query substitution did not fail closed: %v", err)
	}

	wrongRoot := [32]byte{0x5A}
	if _, err := VerifyTemporalFrontierEndpointAwareQueryV1(
		scope.VerifierRef, scope.PolicyEpochRef, scope.SourceFrontierDigest,
		scope, []string{"owner:A"}, query, queryProof, wrongRoot,
		[]AcceptedReceiptInventoryV1{inventory},
	); err != ErrForestRootMismatch {
		t.Fatalf("root substitution did not fail closed: %v", err)
	}
}
