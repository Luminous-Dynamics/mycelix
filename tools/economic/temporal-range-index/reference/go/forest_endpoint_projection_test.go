package temporalrange

import (
	"fmt"
	"testing"
)

func TestFrontierEndpointProjectionReplayComposesEveryOwner(t *testing.T) {
	scope := intervalScopeFixtureV1()
	ownerAFixtures := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
		{Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 20, 0)},
	}
	ownerBFixtures := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:B", "interval:B", TemporalEndpointValidFromV1, 30, 0)},
		{Assertion: endpointAssertionFixtureV1("open:B", "interval:B", TemporalEndpointOpenEndV1, 0, 0)},
	}
	bindingA, inventoryA, _ := endpointFixtureForOwnerV1(
		t, scope, ownerAFixtures, "owner:A", "history:A:v1",
	)
	bindingB, inventoryB, _ := endpointFixtureForOwnerV1(
		t, scope, ownerBFixtures, "owner:B", "history:B:v1",
	)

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

	result, err := VerifyTemporalFrontierEndpointProjectionReplayV1(
		scope.VerifierRef,
		scope.PolicyEpochRef,
		scope.SourceFrontierDigest,
		scope,
		[]string{"owner:B", "owner:A"},
		forestRoot,
		manifest,
		[]AcceptedReceiptInventoryV1{inventoryA, inventoryB},
	)
	if err != nil {
		t.Fatal(err)
	}
	if result.Disposition != ProjectionMatchesAllSuppliedOwnerInventoriesV1 ||
		result.ReceiptInventoryAuthentication != ReceiptLogRootRecomputedButTrustExternalV1 ||
		result.ProjectionMappingAuthentication != ProjectionMappedFromCanonicalValidityEndpointsV1 {
		t.Fatalf("unexpected endpoint forest replay status: %+v", result)
	}
	if result.OwnerCount != 2 || len(result.OwnerAudits) != 2 ||
		result.ForestRoot != forestRoot || result.MappingDigest == ([32]byte{}) {
		t.Fatalf("incomplete endpoint forest replay result: %+v", result)
	}
	if result.OwnerAudits[0].OwnerRef != "owner:A" ||
		result.OwnerAudits[1].OwnerRef != "owner:B" {
		t.Fatalf("owner replay order/provenance changed: %+v", result.OwnerAudits)
	}
	if result.OwnerAudits[1].IntervalAssertionCount != 1 ||
		result.OwnerAudits[1].ProjectionMappingAuthentication != ProjectionMappedFromCanonicalValidityEndpointsV1 {
		t.Fatalf("explicit open interval was not mapped: %+v", result.OwnerAudits[1])
	}

	replayed, err := VerifyTemporalFrontierEndpointProjectionReplayV1(
		scope.VerifierRef, scope.PolicyEpochRef, scope.SourceFrontierDigest,
		scope, []string{"owner:A", "owner:B"}, forestRoot, manifest,
		[]AcceptedReceiptInventoryV1{inventoryA, inventoryB},
	)
	if err != nil {
		t.Fatal(err)
	}
	if replayed.MappingDigest != result.MappingDigest {
		t.Fatal("forest endpoint replay digest is not deterministic")
	}
}

func TestFrontierEndpointProjectionReplayRejectsOwnerSetAndInventorySubstitution(t *testing.T) {
	scope := intervalScopeFixtureV1()
	fixtures := []endpointFixtureReceiptV1{
		{Assertion: endpointAssertionFixtureV1("start:A", "interval:A", TemporalEndpointValidFromV1, 10, 0)},
		{Assertion: endpointAssertionFixtureV1("end:A", "interval:A", TemporalEndpointValidToV1, 20, 0)},
	}
	binding, inventory, _ := endpointFixtureForOwnerV1(t, scope, fixtures, "owner:A", "history:A:v1")
	audit, err := ComputeOwnerEndpointProjectionReplayAuditV1(scope, binding, inventory)
	if err != nil {
		t.Fatal(err)
	}
	binding.ProjectionAuditDigest = fmt.Sprintf("sha256:%x", audit.AuditDigest)
	manifest := TemporalFrontierIndexManifestV1{
		VerifierRef:     scope.VerifierRef,
		PolicyEpochRef:  scope.PolicyEpochRef,
		FrontierDigest:  scope.SourceFrontierDigest,
		IntervalProfile: intervalProfileV1,
		QueryScope:      scope,
		Owners:          []OwnerIntervalIndexBindingV1{binding},
	}
	root, err := TemporalFrontierForestRootV1(manifest)
	if err != nil {
		t.Fatal(err)
	}

	if _, err := VerifyTemporalFrontierEndpointProjectionReplayV1(
		scope.VerifierRef, scope.PolicyEpochRef, scope.SourceFrontierDigest,
		scope, []string{"owner:A", "owner:B"}, root, manifest,
		[]AcceptedReceiptInventoryV1{inventory},
	); err != ErrForestProjectionOwnerSetMismatch {
		t.Fatalf("omitted owner did not fail closed: %v", err)
	}

	changedInventory := inventory
	changedInventory.OwnerRef = "owner:B"
	if _, err := VerifyTemporalFrontierEndpointProjectionReplayV1(
		scope.VerifierRef, scope.PolicyEpochRef, scope.SourceFrontierDigest,
		scope, []string{"owner:A"}, root, manifest,
		[]AcceptedReceiptInventoryV1{changedInventory},
	); err != ErrForestProjectionInventoryMismatch {
		t.Fatalf("inventory owner substitution was accepted: %v", err)
	}

	wrongRoot := [32]byte{0x99}
	if _, err := VerifyTemporalFrontierEndpointProjectionReplayV1(
		scope.VerifierRef, scope.PolicyEpochRef, scope.SourceFrontierDigest,
		scope, []string{"owner:A"}, wrongRoot, manifest,
		[]AcceptedReceiptInventoryV1{inventory},
	); err != ErrForestRootMismatch {
		t.Fatalf("forest-root substitution was accepted: %v", err)
	}

	wrongAudit := binding
	wrongAudit.ProjectionAuditDigest = "sha256:" + fmt.Sprintf("%064x", 123)
	wrongManifest := manifest
	wrongManifest.Owners = []OwnerIntervalIndexBindingV1{wrongAudit}
	wrongAuditRoot, err := TemporalFrontierForestRootV1(wrongManifest)
	if err != nil {
		t.Fatal(err)
	}
	if _, err := VerifyTemporalFrontierEndpointProjectionReplayV1(
		scope.VerifierRef, scope.PolicyEpochRef, scope.SourceFrontierDigest,
		scope, []string{"owner:A"}, wrongAuditRoot, wrongManifest,
		[]AcceptedReceiptInventoryV1{inventory},
	); err != ErrProjectionAuditMismatch {
		t.Fatalf("uncommitted owner replay audit was accepted: %v", err)
	}
}
