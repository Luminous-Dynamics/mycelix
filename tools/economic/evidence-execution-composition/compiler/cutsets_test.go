package compiler

import (
	"reflect"
	"testing"
)

func TestEvidenceChannelMinimalCutSetsRespectORBranches(t *testing.T) {
	root := ObligationNode{
		ID: "root", Kind: All,
		Children: []ObligationNode{
			{ID: "a", Kind: Atom, ObligationID: "A"},
			{
				ID: "choice", Kind: Any,
				Children: []ObligationNode{
					{ID: "b", Kind: Atom, ObligationID: "B"},
					{ID: "c", Kind: Atom, ObligationID: "C"},
				},
			},
		},
	}
	result, err := FindMinimalCutSets(root, []Candidate{
		candidate("channel-a", []string{"A"}, 1),
		candidate("channel-b", []string{"B"}, 1),
		candidate("channel-c", []string{"C"}, 1),
	}, testContext(), EvidenceChannelCutSets, 24, 1<<16, 100)
	if err != nil {
		t.Fatal(err)
	}
	want := [][]string{{"channel-a"}, {"channel-b", "channel-c"}}
	got := make([][]string, len(result.CutSets))
	for i, cut := range result.CutSets {
		got[i] = cut.IDs
		if cut.ResultingDisposition != Indeterminate {
			t.Fatalf("evidence loss must not become a false proposition claim: %+v", cut)
		}
	}
	if result.Status != CutSetsExact || !result.Exhaustive || !result.AllCutSetsReturned ||
		!reflect.DeepEqual(got, want) || result.MinimalCutSetCount != 2 {
		t.Fatalf("unexpected evidence-channel cuts: %+v", result)
	}
	if result.PlanIsProbabilityClaim || result.LossMeansPropositionFalse {
		t.Fatalf("cut-set result overclaims: %+v", result)
	}
}

func TestFailureDomainCutSetsPreserveResidualCommonCauses(t *testing.T) {
	root := ObligationNode{
		ID: "root", Kind: All,
		Children: []ObligationNode{
			{ID: "a", Kind: Atom, ObligationID: "A"},
			{ID: "b", Kind: Atom, ObligationID: "B"},
		},
	}
	aShared := candidate("a-shared", []string{"A"}, 1)
	aUnique := candidate("a-unique", []string{"A"}, 1)
	bShared := candidate("b-shared", []string{"B"}, 1)
	bUnique := candidate("b-unique", []string{"B"}, 1)
	aShared.FailureDomains = []FailureDomain{{Class: "operator", ID: "shared"}}
	aUnique.FailureDomains = []FailureDomain{{Class: "operator", ID: "a-unique"}}
	bShared.FailureDomains = []FailureDomain{{Class: "operator", ID: "shared"}}
	bUnique.FailureDomains = []FailureDomain{{Class: "operator", ID: "b-unique"}}

	ctx := testContext()
	ctx.Independence = []IndependenceConstraint{{
		ID: "A-and-B-independent", Obligations: []string{"A", "B"}, DisjointClasses: []string{"operator"},
	}}
	result, err := FindMinimalCutSets(root, []Candidate{aShared, aUnique, bShared, bUnique}, ctx, FailureDomainCutSets, 24, 1<<16, 100)
	if err != nil {
		t.Fatal(err)
	}
	found := false
	for _, cut := range result.CutSets {
		if reflect.DeepEqual(cut.IDs, []string{"a-unique", "b-unique"}) {
			found = true
			if len(cut.ResidualSharedLineage) != 1 ||
				cut.ResidualSharedLineage[0].ID != "shared" ||
				!reflect.DeepEqual(cut.ResidualSharedLineage[0].SurvivingEvidenceChannels, []string{"a-shared", "b-shared"}) {
				t.Fatalf("residual common cause lost: %+v", cut)
			}
		}
	}
	if !found || result.Status != CutSetsExact || !result.AllCutSetsReturned {
		t.Fatalf("expected a-unique + b-unique minimal domain cut: %+v", result)
	}
}

func TestFailureDomainCutSetsRejectMissingLineage(t *testing.T) {
	root := ObligationNode{ID: "root", Kind: Atom, ObligationID: "A"}
	candidateWithoutLineage := candidate("no-lineage", []string{"A"}, 1)
	candidateWithoutLineage.FailureDomains = nil
	if _, err := FindMinimalCutSets(root, []Candidate{candidateWithoutLineage}, testContext(), FailureDomainCutSets, 24, 100, 10); err == nil {
		t.Fatal("failure-domain cuts accepted an evidence channel with missing lineage")
	}
}

func TestCutSetsRequireEstablishedBaselineAndRespectSearchBounds(t *testing.T) {
	root := ObligationNode{
		ID: "root", Kind: All,
		Children: []ObligationNode{
			{ID: "a", Kind: Atom, ObligationID: "A"},
			{ID: "b", Kind: Atom, ObligationID: "B"},
		},
	}
	partial, err := FindMinimalCutSets(root, []Candidate{candidate("only-a", []string{"A"}, 1)}, testContext(), EvidenceChannelCutSets, 24, 100, 10)
	if err != nil {
		t.Fatal(err)
	}
	if partial.Status != CutSetsBaselineNotEstablished || len(partial.CutSets) != 0 {
		t.Fatalf("an unestablished baseline must not receive minimal defeaters: %+v", partial)
	}
	full, err := FindMinimalCutSets(root, []Candidate{
		candidate("only-a", []string{"A"}, 1), candidate("only-b", []string{"B"}, 1),
	}, testContext(), EvidenceChannelCutSets, 24, 2, 10)
	if err != nil {
		t.Fatal(err)
	}
	if full.Status != CutSetsSearchLimited || full.Exhaustive {
		t.Fatalf("search cap falsely claimed exact cut sets: %+v", full)
	}
}

func TestCutSetModelDigestIsPermutationInvariant(t *testing.T) {
	rootA := ObligationNode{ID: "root", Kind: All, Children: []ObligationNode{
		{ID: "a", Kind: Atom, ObligationID: "A"}, {ID: "b", Kind: Atom, ObligationID: "B"},
	}}
	rootB := ObligationNode{ID: "root", Kind: All, Children: []ObligationNode{
		{ID: "b", Kind: Atom, ObligationID: "B"}, {ID: "a", Kind: Atom, ObligationID: "A"},
	}}
	candidatesA := []Candidate{candidate("a", []string{"A"}, 1), candidate("b", []string{"B"}, 1)}
	candidatesB := []Candidate{candidate("b", []string{"B"}, 1), candidate("a", []string{"A"}, 1)}
	left, err := FindMinimalCutSets(rootA, candidatesA, testContext(), EvidenceChannelCutSets, 24, 100, 10)
	if err != nil {
		t.Fatal(err)
	}
	right, err := FindMinimalCutSets(rootB, candidatesB, testContext(), EvidenceChannelCutSets, 24, 100, 10)
	if err != nil {
		t.Fatal(err)
	}
	if left.ModelDigest != right.ModelDigest || !reflect.DeepEqual(left.CutSets, right.CutSets) {
		t.Fatalf("input permutation changed cut model: left=%+v right=%+v", left, right)
	}
}

func TestCutSetOutputLimitIsExplicitAndEvaluationCountIncludesMinimalityChecks(t *testing.T) {
	root := ObligationNode{ID: "root", Kind: All, Children: []ObligationNode{
		{ID: "a", Kind: Atom, ObligationID: "A"},
		{ID: "b", Kind: Atom, ObligationID: "B"},
	}}
	result, err := FindMinimalCutSets(root, []Candidate{
		candidate("a", []string{"A"}, 1),
		candidate("b", []string{"B"}, 1),
	}, testContext(), EvidenceChannelCutSets, 24, 100, 1)
	if err != nil {
		t.Fatal(err)
	}
	if result.Status != CutSetsOutputLimited || result.AllCutSetsReturned ||
		!result.Exhaustive || result.MinimalCutSetCount != 2 || len(result.CutSets) != 1 {
		t.Fatalf("cut-set output truncation was not disclosed: %+v", result)
	}
	if result.EvaluatedSubsets <= result.TotalSubsets {
		t.Fatalf("minimality checks were omitted from work accounting: %+v", result)
	}
}

func TestFailureDomainCutSetsRejectConflictingClassForSameID(t *testing.T) {
	root := ObligationNode{ID: "root", Kind: All, Children: []ObligationNode{
		{ID: "a", Kind: Atom, ObligationID: "A"},
		{ID: "b", Kind: Atom, ObligationID: "B"},
	}}
	a := candidate("a", []string{"A"}, 1)
	b := candidate("b", []string{"B"}, 1)
	a.FailureDomains = []FailureDomain{{Class: "operator", ID: "same-id"}}
	b.FailureDomains = []FailureDomain{{Class: "signing-key", ID: "same-id"}}
	if _, err := FindMinimalCutSets(root, []Candidate{a, b}, testContext(), FailureDomainCutSets, 24, 100, 10); err == nil {
		t.Fatal("one failure-domain ID was accepted with conflicting classes")
	}
}
