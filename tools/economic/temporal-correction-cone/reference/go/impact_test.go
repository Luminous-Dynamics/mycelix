package correctioncone

import (
	"crypto/sha256"
	"errors"
	"fmt"
	"math/rand"
	"sort"
	"testing"
)

func digestFixture(value string) string {
	digest := sha256.Sum256([]byte(value))
	return fmt.Sprintf("sha256:%x", digest)
}

func frontier(a, b uint64) Frontier {
	return Frontier{
		UniverseRef:      "universe:economic:v1",
		RegistryEpochRef: "registry:epoch:7",
		Cuts: []OwnerCut{
			{OwnerRef: "owner:A", Sequence: a},
			{OwnerRef: "owner:B", Sequence: b},
		},
	}
}

func stepFixture(
	id string,
	f Frontier,
	consumed []string,
	parents ...string,
) ExecutionStep {
	bindings := make([]ParentStepBinding, 0, len(parents))
	for _, parentID := range parents {
		bindings = append(bindings, ParentStepBinding{
			ParentStepID:      parentID,
			OutputStateDigest: digestFixture(parentID + ":output-state"),
			OutputProofDigest: digestFixture(parentID + ":output-proof"),
		})
	}
	inputStateDigest := digestFixture(id + ":input-state")
	inputProofDigest := digestFixture(id + ":input-proof")
	if len(bindings) > 0 {
		inputStateDigest = parentOutputSetDigestV1(
			"MYCELIX-STEP-PARENT-STATE-SET-V1\x00", bindings, true,
		)
		inputProofDigest = parentOutputSetDigestV1(
			"MYCELIX-STEP-PARENT-PROOF-SET-V1\x00", bindings, false,
		)
	}
	return ExecutionStep{
		StepID:                   id,
		Frontier:                 f,
		InputStateDigest:         inputStateDigest,
		OutputStateDigest:        digestFixture(id + ":output-state"),
		InputProofDigest:         inputProofDigest,
		OutputProofDigest:        digestFixture(id + ":output-proof"),
		ReceiptPrefixDigest:      digestFixture(id + ":receipt-prefix"),
		ProgramDigest:            digestFixture("program:v1"),
		PolicyDigest:             digestFixture("policy:v1"),
		QueryPlanDigest:          digestFixture("query-plan:v1"),
		ConsumedReceiptDigests:   consumed,
		ConsumedReceiptSetDigest: consumedReceiptSetDigestV1(consumed),
		ParentStepIDs:            parents,
		ParentStepBindings:       bindings,
	}
}

func fixture() (Correction, []ReceiptRecord, []ExecutionStep) {
	oldReceipt := digestFixture("receipt:grant:old")
	unrelatedReceipt := digestFixture("receipt:unrelated")
	correctionReceipt := digestFixture("receipt:grant:correction")
	receipts := []ReceiptRecord{
		{Digest: oldReceipt, OwnerRef: "owner:A", OwnerSequence: 5},
		{Digest: unrelatedReceipt, OwnerRef: "owner:B", OwnerSequence: 4},
		{Digest: correctionReceipt, OwnerRef: "owner:A", OwnerSequence: 11},
	}
	f0 := frontier(10, 10)
	f1 := frontier(11, 12)
	correction := Correction{
		ReceiptDigest:            correctionReceipt,
		OwnerRef:                 "owner:A",
		OwnerSequence:            11,
		AcceptedFrontier:         f1,
		SupersededReceiptDigests: []string{oldReceipt},
		CausalDependencyDigests:  []string{oldReceipt},
	}
	steps := []ExecutionStep{
		stepFixture("root", f0, nil),
		stepFixture("direct", f0, []string{oldReceipt}, "root"),
		stepFixture("branch-left", f0, nil, "direct"),
		stepFixture("branch-right", f0, nil, "direct"),
		stepFixture("unrelated-consumer", f0, []string{unrelatedReceipt}),
		stepFixture("unrelated-descendant", f0, nil, "unrelated-consumer"),
	}
	return correction, receipts, steps
}

func TestImpactConeFindsExactTransitiveDAGClosure(t *testing.T) {
	correction, receipts, steps := fixture()
	result, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	wantImpact := []string{"branch-left", "branch-right", "direct"}
	wantBoundary := []string{"root"}
	if !equalStrings(result.ImpactStepIDs, wantImpact) {
		t.Fatalf("impact=%v want %v", result.ImpactStepIDs, wantImpact)
	}
	if !equalStrings(result.BoundaryStepIDs, wantBoundary) {
		t.Fatalf("boundary=%v want %v", result.BoundaryStepIDs, wantBoundary)
	}
	if result.Disposition != ImpactConeComputed || result.ImpactDigest == ([32]byte{}) {
		t.Fatalf("unexpected impact result: %+v", result)
	}
}

func TestImpactConeIsIndependentOfInputOrder(t *testing.T) {
	correction, receipts, steps := fixture()
	first, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	for i, j := 0, len(steps)-1; i < j; i, j = i+1, j-1 {
		steps[i], steps[j] = steps[j], steps[i]
	}
	for i, j := 0, len(receipts)-1; i < j; i, j = i+1, j-1 {
		receipts[i], receipts[j] = receipts[j], receipts[i]
	}
	second, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	if first.ImpactDigest != second.ImpactDigest ||
		!equalStrings(first.ImpactStepIDs, second.ImpactStepIDs) {
		t.Fatal("impact result changed when input iteration order changed")
	}
}

func TestClaimedImpactMustMatchExactClosure(t *testing.T) {
	correction, receipts, steps := fixture()
	if _, err := VerifyClaimedImpact(correction, receipts, steps, []string{
		"direct", "branch-left", "branch-right",
	}); err != nil {
		t.Fatal(err)
	}
	if _, err := VerifyClaimedImpact(correction, receipts, steps, []string{
		"direct", "branch-left",
	}); err != ErrImpactSetMismatch {
		t.Fatalf("omitted descendant accepted: %v", err)
	}
	if _, err := VerifyClaimedImpact(correction, receipts, steps, []string{
		"direct", "branch-left", "branch-right", "unrelated-descendant",
	}); err != ErrImpactSetMismatch {
		t.Fatalf("unrelated extra accepted: %v", err)
	}
	if _, err := VerifyClaimedImpact(correction, receipts, steps, []string{
		"direct", "direct", "branch-left", "branch-right",
	}); err != ErrDuplicateReference {
		t.Fatalf("duplicate claimed step accepted: %v", err)
	}
}

func TestStaleActiveHeadsMustBeRejected(t *testing.T) {
	correction, receipts, steps := fixture()
	result, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	if err := VerifyNoStaleActiveHeads(result, []string{"unrelated-descendant"}); err != nil {
		t.Fatal(err)
	}
	if err := VerifyNoStaleActiveHeads(result, []string{"branch-right"}); !errors.Is(err, ErrStaleActiveHead) {
		t.Fatalf("invalidated active head accepted: %v", err)
	}
}

func TestMissingOrUnprovenSupersessionFailsClosed(t *testing.T) {
	correction, receipts, steps := fixture()
	missing := correction
	missing.SupersededReceiptDigests = []string{digestFixture("receipt:missing")}
	missing.CausalDependencyDigests = []string{digestFixture("receipt:missing")}
	if _, err := ComputeImpactCone(missing, receipts, steps); err != ErrMissingSupersededReceipt {
		t.Fatalf("missing predecessor accepted: %v", err)
	}

	unproven := correction
	unproven.CausalDependencyDigests = nil
	if _, err := ComputeImpactCone(unproven, receipts, steps); err != ErrCorrectionNotCausal {
		t.Fatalf("unproven correction accepted: %v", err)
	}
}

func TestOwnerVectorFrontierIsPartialOrderNotScalarSequence(t *testing.T) {
	a := frontier(10, 20)
	b := frontier(11, 19)
	dominates, err := frontierDominates(b, a)
	if err != nil {
		t.Fatal(err)
	}
	if dominates {
		t.Fatal("incomparable owner vectors were treated as ordered")
	}
	strict, err := frontierStrictlyDominates(b, a)
	if err != nil {
		t.Fatal(err)
	}
	if strict {
		t.Fatal("incomparable owner vectors treated as a strict advance")
	}
	dominatesLater, err := frontierDominates(frontier(11, 21), a)
	if err != nil || !dominatesLater {
		t.Fatal("coordinate-wise later frontier should dominate")
	}
}

func TestCorrectionMustBeAfterAffectedStepInOwnerVectorOrder(t *testing.T) {
	correction, receipts, steps := fixture()
	correction.AcceptedFrontier = frontier(10, 10)
	correction.OwnerSequence = 10
	for i := range receipts {
		if receipts[i].Digest == correction.ReceiptDigest {
			receipts[i].OwnerSequence = 10
		}
	}
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrCorrectionNotAfterStep {
		t.Fatalf("correction not after affected step was accepted: %v", err)
	}
}

func TestStepGraphRejectsCyclesAndMissingParents(t *testing.T) {
	correction, receipts, steps := fixture()
	steps = append(steps,
		stepFixture("cycle-a", frontier(10, 10), nil, "cycle-b"),
		stepFixture("cycle-b", frontier(10, 10), nil, "cycle-a"),
	)
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrStepDependencyCycle {
		t.Fatalf("cycle accepted: %v", err)
	}

	_, receipts, steps = fixture()
	steps = append(steps, stepFixture("orphan", frontier(10, 10), nil, "missing"))
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrStepDependencyMissing {
		t.Fatalf("missing parent accepted: %v", err)
	}
}

func TestFrontierUniverseAndRegistryEpochMustMatch(t *testing.T) {
	correction, receipts, steps := fixture()
	steps[0].Frontier.RegistryEpochRef = "registry:epoch:8"
	if _, err := ComputeImpactCone(correction, receipts, steps); err == nil {
		t.Fatal("changed registry epoch accepted")
	}
	correction.AcceptedFrontier.UniverseRef = "universe:other"
	if _, err := ComputeImpactCone(correction, receipts, steps); err == nil {
		t.Fatal("changed owner universe accepted")
	}
}

func TestStepCannotClaimReceiptOutsideItsAcceptedFrontier(t *testing.T) {
	correction, receipts, steps := fixture()
	oldReceipt := correction.SupersededReceiptDigests[0]
	badConsumer := stepFixture("bad-consumer", frontier(4, 10), []string{oldReceipt})
	steps = append(steps, badConsumer)
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrFrontierNotCovered {
		t.Fatalf("step consuming receipt beyond its frontier was accepted: %v", err)
	}
}

func TestMultipleSupersededReceiptsAreCanonicalized(t *testing.T) {
	correction, receipts, steps := fixture()
	oldA := correction.SupersededReceiptDigests[0]
	oldB := digestFixture("receipt:other-owner:old")
	receipts = append(receipts, ReceiptRecord{
		Digest: oldB, OwnerRef: "owner:B", OwnerSequence: 3,
	})
	correction.SupersededReceiptDigests = []string{oldB, oldA}
	correction.CausalDependencyDigests = []string{oldB, oldA}
	steps = append(steps, stepFixture("two-receipt-consumer", frontier(10, 10), []string{oldA, oldB}))
	result, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	if !equalStrings(result.ImpactStepIDs, []string{
		"branch-left", "branch-right", "direct", "two-receipt-consumer",
	}) {
		t.Fatalf("multiple superseded receipts not fully propagated: %v", result.ImpactStepIDs)
	}
}

func TestNoDirectConsumerProducesExplicitNoDependentSteps(t *testing.T) {
	correction, receipts, steps := fixture()
	for i := range steps {
		steps[i].ConsumedReceiptDigests = nil
		steps[i].ConsumedReceiptSetDigest = consumedReceiptSetDigestV1(nil)
	}
	result, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	if result.Disposition != NoDependentSteps || len(result.ImpactStepIDs) != 0 ||
		len(result.BoundaryStepIDs) != 0 {
		t.Fatalf("unexpected empty impact result: %+v", result)
	}
}

func TestImpactDigestCommitsToTheCompleteDAG(t *testing.T) {
	correction, receipts, steps := fixture()
	first, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	for i := range steps {
		if steps[i].StepID == "unrelated-descendant" {
			steps[i].OutputStateDigest = digestFixture("unrelated-descendant:changed-output")
		}
	}
	second, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	if !equalStrings(first.ImpactStepIDs, second.ImpactStepIDs) {
		t.Fatal("fixture mutation unexpectedly changed the impact set")
	}
	if first.ImpactDigest == second.ImpactDigest {
		t.Fatal("impact digest did not bind the complete execution DAG")
	}
}

func TestUnknownActiveHeadIsRejected(t *testing.T) {
	correction, receipts, steps := fixture()
	result, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	if err := VerifyNoStaleActiveHeads(result, []string{"unknown-step"}); err != ErrMalformed {
		t.Fatalf("unknown active head accepted: %v", err)
	}
}

func TestParentEdgesMustBindExactStateAndProofOutputs(t *testing.T) {
	correction, receipts, steps := fixture()
	for i := range steps {
		if steps[i].StepID == "direct" {
			steps[i].ParentStepBindings[0].OutputStateDigest = digestFixture("forged-parent-state")
		}
	}
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrParentOutputMismatch {
		t.Fatalf("forged parent output binding accepted: %v", err)
	}
}

func TestImpactDigestCommitsToConsumedReceiptMetadata(t *testing.T) {
	correction, receipts, steps := fixture()
	first, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	for i := range receipts {
		if receipts[i].Digest == digestFixture("receipt:unrelated") {
			receipts[i].OwnerSequence = 3
		}
	}
	second, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	if !equalStrings(first.ImpactStepIDs, second.ImpactStepIDs) {
		t.Fatal("receipt metadata fixture unexpectedly changed affected descendants")
	}
	if first.ImpactDigest == second.ImpactDigest {
		t.Fatal("impact digest did not commit to consumed receipt owner/sequence metadata")
	}
}

func TestEveryDeclaredCausalDependencyMustBeInInventoryAndFrontier(t *testing.T) {
	correction, receipts, steps := fixture()
	correction.CausalDependencyDigests = append(
		correction.CausalDependencyDigests, digestFixture("receipt:unavailable-dependency"),
	)
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrMissingSupersededReceipt {
		t.Fatalf("missing causal dependency receipt accepted: %v", err)
	}
}

func TestImpactConeMatchesIndependentRandomizedDAGOracle(t *testing.T) {
	random := rand.New(rand.NewSource(20261220))
	for trial := 0; trial < 250; trial++ {
		correction, receipts, _ := fixture()
		oldReceipt := correction.SupersededReceiptDigests[0]
		steps := make([]ExecutionStep, 1+random.Intn(80))
		steps[0] = stepFixture("step-000", frontier(10, 10), []string{oldReceipt})
		expected := map[string]struct{}{"step-000": {}}

		for i := 1; i < len(steps); i++ {
			id := fmt.Sprintf("step-%03d", i)
			parentCount := random.Intn(4)
			parentSet := map[int]struct{}{}
			for j := 0; j < parentCount; j++ {
				parentSet[random.Intn(i)] = struct{}{}
			}
			parentIndexes := make([]int, 0, len(parentSet))
			for parent := range parentSet {
				parentIndexes = append(parentIndexes, parent)
			}
			sort.Ints(parentIndexes)
			parentIDs := make([]string, 0, len(parentIndexes))
			impactedParent := false
			for _, parent := range parentIndexes {
				parentID := fmt.Sprintf("step-%03d", parent)
				parentIDs = append(parentIDs, parentID)
				if _, ok := expected[parentID]; ok {
					impactedParent = true
				}
			}
			var consumed []string
			consumeOld := random.Intn(9) == 0
			if consumeOld {
				consumed = []string{oldReceipt}
			}
			steps[i] = stepFixture(id, frontier(10, 10), consumed, parentIDs...)
			if consumeOld || impactedParent {
				expected[id] = struct{}{}
			}
		}

		result, err := ComputeImpactCone(correction, receipts, steps)
		if err != nil {
			t.Fatalf("trial %d: %v", trial, err)
		}
		want := make([]string, 0, len(expected))
		for id := range expected {
			want = append(want, id)
		}
		sort.Strings(want)
		if len(result.ImpactStepIDs) != len(want) {
			t.Fatalf("trial %d: impact size=%d oracle size=%d", trial, len(result.ImpactStepIDs), len(want))
		}
		for i := range want {
			if result.ImpactStepIDs[i] != want[i] {
				t.Fatalf("trial %d: impact=%v oracle=%v", trial, result.ImpactStepIDs, want)
			}
		}
	}
}

func TestCorrectionResourceBoundsRejectOversizedSupersessionList(t *testing.T) {
	correction, receipts, steps := fixture()
	correction.SupersededReceiptDigests = make([]string, MaxCorrectionSupersededReceipts+1)
	for i := range correction.SupersededReceiptDigests {
		correction.SupersededReceiptDigests[i] = digestFixture(fmt.Sprintf("oversized:%d", i))
	}
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrMalformed {
		t.Fatalf("oversized supersession list accepted: %v", err)
	}
}

func TestChildInputsMustCommitToExactParentOutputSet(t *testing.T) {
	correction, receipts, steps := fixture()
	for i := range steps {
		if steps[i].StepID == "direct" {
			steps[i].InputStateDigest = digestFixture("forged-child-input-state")
		}
	}
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrParentOutputMismatch {
		t.Fatalf("child input state not bound to parent output set: %v", err)
	}

	correction, receipts, steps = fixture()
	for i := range steps {
		if steps[i].StepID == "direct" {
			steps[i].InputProofDigest = digestFixture("forged-child-input-proof")
		}
	}
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrParentOutputMismatch {
		t.Fatalf("child input proof not bound to parent output set: %v", err)
	}
}

func TestMergedStepInputCommitsToAllParentOutputs(t *testing.T) {
	correction, receipts, steps := fixture()
	parentA := stepFixture("merge-parent-a", frontier(10, 10), nil)
	parentB := stepFixture("merge-parent-b", frontier(10, 10), nil)
	steps = append(steps, parentA, parentB)
	merged := stepFixture("merge-result", frontier(10, 10), nil, "merge-parent-a", "merge-parent-b")
	steps = append(steps, merged)

	result, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	for _, id := range result.ImpactStepIDs {
		if id == "merge-result" {
			t.Fatal("independent merge parents must not be invalidated by unrelated receipt correction")
		}
	}
}

func TestImpactDigestCommitsToEntireSuppliedReceiptInventory(t *testing.T) {
	correction, receipts, steps := fixture()
	first, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	receipts = append(receipts, ReceiptRecord{
		Digest:        digestFixture("receipt:unrelated:late-added"),
		OwnerRef:      "owner:B",
		OwnerSequence: 7,
	})
	second, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	if !equalStrings(first.ImpactStepIDs, second.ImpactStepIDs) {
		t.Fatal("adding an unrelated inventory receipt changed the impact set")
	}
	if first.ImpactDigest == second.ImpactDigest {
		t.Fatal("impact digest did not commit to the complete supplied receipt inventory")
	}
}

func TestConsumedReceiptSetMustMatchCanonicalStepCommitment(t *testing.T) {
	correction, receipts, steps := fixture()
	for i := range steps {
		if steps[i].StepID == "direct" {
			steps[i].ConsumedReceiptDigests = nil
		}
	}
	if _, err := ComputeImpactCone(correction, receipts, steps); err != ErrConsumedReceiptSetMismatch {
		t.Fatalf("changed consumed-receipt list accepted without updating commitment: %v", err)
	}
}

func TestRequalificationOrderIsTopologicalAndExact(t *testing.T) {
	correction, receipts, steps := fixture()
	result, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		t.Fatal(err)
	}
	if !equalStrings(result.ImpactStepIDs, []string{"branch-left", "branch-right", "direct"}) {
		t.Fatalf("unexpected impact set: %v", result.ImpactStepIDs)
	}
	position := make(map[string]int, len(result.RequalificationOrder))
	for i, id := range result.RequalificationOrder {
		position[id] = i
	}
	if len(position) != len(result.ImpactStepIDs) {
		t.Fatalf("requalification order has %d IDs, impact has %d", len(position), len(result.ImpactStepIDs))
	}
	for _, step := range steps {
		_, impacted := position[step.StepID]
		if !impacted {
			continue
		}
		for _, parentID := range step.ParentStepIDs {
			parentPosition, parentImpacted := position[parentID]
			if parentImpacted && parentPosition >= position[step.StepID] {
				t.Fatalf("parent %q does not precede child %q in requalification order: %v",
					parentID, step.StepID, result.RequalificationOrder)
			}
		}
	}
}
