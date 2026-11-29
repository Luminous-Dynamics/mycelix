package compiler

import (
	"fmt"
	"math/rand"
	"reflect"
	"sort"
	"strings"
	"testing"
)

func testDigest(ch string) string {
	return "sha256:" + stringsRepeat(ch, 64)
}

func stringsRepeat(s string, n int) string {
	out := ""
	for len(out) < n {
		out += s
	}
	return out[:n]
}

func testContext() Context {
	return Context{
		SubjectDigest:  testDigest("1"),
		ScopeDigest:    testDigest("2"),
		FrontierDigest: testDigest("3"),
		ProfileDigest:  testDigest("4"),
		CostProfileRef: "microcost-v1",
		CostUnit:       "microcredits",
		MaxSubsets:     1 << 16,
		MaxPlans:       100,
	}
}

func candidate(id string, covers []string, cost uint64) Candidate {
	ctx := testContext()
	return Candidate{
		ID:             id,
		Covers:         covers,
		Disposition:    VerifiedWithinProfile,
		SubjectDigest:  ctx.SubjectDigest,
		ScopeDigest:    ctx.ScopeDigest,
		FrontierDigest: ctx.FrontierDigest,
		ProfileDigest:  ctx.ProfileDigest,
		FailureDomains: []FailureDomain{{Class: "operator", ID: "operator:" + id}},
		CostUnits:      cost,
	}
}

func TestExactANDORMinimum(t *testing.T) {
	root := ObligationNode{
		ID:   "root",
		Kind: All,
		Children: []ObligationNode{
			{ID: "source", Kind: Atom, ObligationID: "source"},
			{
				ID:   "authority",
				Kind: Any,
				Children: []ObligationNode{
					{ID: "signed", Kind: Atom, ObligationID: "signed-authority"},
					{ID: "formal", Kind: Atom, ObligationID: "formal-authority"},
				},
			},
			{ID: "action", Kind: Atom, ObligationID: "action"},
		},
	}

	result, err := MinimizeEvidence(root, []Candidate{
		candidate("source-evidence", []string{"source"}, 5),
		candidate("signed-evidence", []string{"signed-authority"}, 10),
		candidate("formal-evidence", []string{"formal-authority"}, 4),
		candidate("action-evidence", []string{"action"}, 3),
	}, testContext())
	if err != nil {
		t.Fatal(err)
	}

	want := [][]string{{"action-evidence", "formal-evidence", "source-evidence"}}
	if result.Status != OptimalExact || result.OptimalCostUnits != 12 ||
		result.MinimumEvidenceCount != 3 || !reflect.DeepEqual(result.OptimalPlans, want) ||
		!result.Exhaustive {
		t.Fatalf("unexpected exact optimum: %+v", result)
	}
	if !result.PlanIsNotEvidenceQualification || result.ActionAuthorized {
		t.Fatalf("unsafe output boundary: %+v", result)
	}
}

func TestExcludesWrongScopeUnqualifiedAndFailedDomain(t *testing.T) {
	root := ObligationNode{ID: "root", Kind: Atom, ObligationID: "source"}
	good := candidate("good", []string{"source"}, 5)
	wrongScope := candidate("wrong-scope", []string{"source"}, 1)
	wrongScope.ScopeDigest = testDigest("9")
	unknownObligation := candidate("unknown-obligation", []string{"missing"}, 1)
	unqualified := candidate("unqualified", []string{"source"}, 1)
	unqualified.Disposition = Indeterminate
	failedLineage := candidate("failed-lineage", []string{"source"}, 1)
	failedLineage.FailureDomains = append(failedLineage.FailureDomains,
		FailureDomain{Class: "operator", ID: "shared"})

	ctx := testContext()
	ctx.FailedDomains = []string{"shared"}
	result, err := MinimizeEvidence(root, []Candidate{
		wrongScope, unknownObligation, unqualified, failedLineage, good,
	}, ctx)
	if err != nil {
		t.Fatal(err)
	}
	if result.Status != OptimalExact || result.OptimalCostUnits != 5 ||
		result.AdmissibleCount != 1 || len(result.Excluded) != 4 {
		t.Fatalf("bad candidate filtering: %+v", result)
	}
}

func TestIndependenceRequiresDistinctCandidatesAndDisjointLineage(t *testing.T) {
	root := ObligationNode{
		ID: "root", Kind: All,
		Children: []ObligationNode{
			{ID: "a", Kind: Atom, ObligationID: "a"},
			{ID: "b", Kind: Atom, ObligationID: "b"},
		},
	}
	aShared := candidate("a-shared", []string{"a"}, 1)
	bShared := candidate("b-shared", []string{"b"}, 1)
	aShared.FailureDomains = []FailureDomain{{Class: "operator", ID: "shared"}}
	bShared.FailureDomains = []FailureDomain{{Class: "operator", ID: "shared"}}

	ctx := testContext()
	ctx.Independence = []IndependenceConstraint{{
		ID: "two-sources", Obligations: []string{"a", "b"},
		DisjointClasses: []string{"operator"},
	}}
	result, err := MinimizeEvidence(root, []Candidate{
		aShared,
		bShared,
		candidate("a-independent", []string{"a"}, 3),
		candidate("b-independent", []string{"b"}, 3),
	}, ctx)
	if err != nil {
		t.Fatal(err)
	}

	want := [][]string{
		{"a-independent", "b-shared"},
		{"a-shared", "b-independent"},
	}
	if result.OptimalCostUnits != 4 || !reflect.DeepEqual(result.OptimalPlans, want) {
		t.Fatalf("common-cause pair accepted or minima differ: %+v", result)
	}
}

func TestMissingLineageIsNotIndependence(t *testing.T) {
	root := ObligationNode{
		ID: "root", Kind: All,
		Children: []ObligationNode{
			{ID: "a", Kind: Atom, ObligationID: "a"},
			{ID: "b", Kind: Atom, ObligationID: "b"},
		},
	}
	a := candidate("a", []string{"a"}, 1)
	b := candidate("b", []string{"b"}, 1)
	b.FailureDomains = nil

	ctx := testContext()
	ctx.Independence = []IndependenceConstraint{{
		ID: "independent", Obligations: []string{"a", "b"},
		DisjointClasses: []string{"operator"},
	}}
	result, err := MinimizeEvidence(root, []Candidate{a, b}, ctx)
	if err != nil {
		t.Fatal(err)
	}
	if result.Status != NoPlan {
		t.Fatalf("missing lineage became independence: %+v", result)
	}
}

func TestPermutationInvariantAndSearchLimitHonest(t *testing.T) {
	rootA := ObligationNode{
		ID: "root", Kind: All,
		Children: []ObligationNode{
			{ID: "a", Kind: Atom, ObligationID: "a"},
			{ID: "b", Kind: Atom, ObligationID: "b"},
		},
	}
	rootB := ObligationNode{
		ID: "root", Kind: All,
		Children: []ObligationNode{
			{ID: "b", Kind: Atom, ObligationID: "b"},
			{ID: "a", Kind: Atom, ObligationID: "a"},
		},
	}
	items := []Candidate{
		candidate("a1", []string{"a"}, 2),
		candidate("b1", []string{"b"}, 2),
	}
	left, err := MinimizeEvidence(rootA, items, testContext())
	if err != nil {
		t.Fatal(err)
	}
	items[0], items[1] = items[1], items[0]
	right, err := MinimizeEvidence(rootB, items, testContext())
	if err != nil {
		t.Fatal(err)
	}
	if left.ExpressionDigest != right.ExpressionDigest || left.ContextDigest != right.ContextDigest ||
		!reflect.DeepEqual(left.OptimalPlans, right.OptimalPlans) {
		t.Fatal("input permutation changed canonical result")
	}

	ctx := testContext()
	ctx.MaxSubsets = 2
	limited, err := MinimizeEvidence(
		ObligationNode{ID: "root", Kind: Atom, ObligationID: "a"},
		[]Candidate{
			candidate("a1", []string{"a"}, 1),
			candidate("a2", []string{"a"}, 2),
		}, ctx,
	)
	if err != nil {
		t.Fatal(err)
	}
	if limited.Status != SearchLimited || limited.Exhaustive {
		t.Fatalf("search cap falsely claimed optimality: %+v", limited)
	}
}

func TestInvalidExpressionAndProfileDigestRejected(t *testing.T) {
	if _, err := MinimizeEvidence(ObligationNode{ID: "root", Kind: All}, nil, testContext()); err == nil {
		t.Fatal("empty AND accepted")
	}
	ctx := testContext()
	ctx.ProfileDigest = "bad"
	if _, err := MinimizeEvidence(ObligationNode{ID: "root", Kind: Atom, ObligationID: "x"}, nil, ctx); err == nil {
		t.Fatal("invalid profile digest accepted")
	}
}

func TestIndependenceConstraintCannotTurnORAlternativesIntoAND(t *testing.T) {
	root := ObligationNode{
		ID: "root", Kind: All,
		Children: []ObligationNode{
			{ID: "required", Kind: Atom, ObligationID: "source"},
			{
				ID: "choice", Kind: Any,
				Children: []ObligationNode{
					{ID: "alt-a", Kind: Atom, ObligationID: "authority-a"},
					{ID: "alt-b", Kind: Atom, ObligationID: "authority-b"},
				},
			},
		},
	}
	ctx := testContext()
	ctx.Independence = []IndependenceConstraint{{
		ID:              "invalid-branch-constraint",
		Obligations:     []string{"authority-a", "authority-b"},
		DisjointClasses: []string{"operator"},
	}}
	if _, err := MinimizeEvidence(root, nil, ctx); err == nil {
		t.Fatal("independence constraint across mutually exclusive alternatives accepted")
	}
}

func referenceAtomicCoverOptimum(candidates []Candidate, obligationIDs []string) (uint64, int, [][]string, bool) {
	bestCost := ^uint64(0)
	bestCount := int(^uint(0) >> 1)
	plans := [][]string{}
	found := false
	for mask := uint64(0); mask < uint64(1)<<uint(len(candidates)); mask++ {
		covered := map[string]bool{}
		ids := []string{}
		cost := uint64(0)
		for i, candidate := range candidates {
			if mask&(uint64(1)<<uint(i)) == 0 {
				continue
			}
			ids = append(ids, candidate.ID)
			cost += candidate.CostUnits
			for _, obligationID := range candidate.Covers {
				covered[obligationID] = true
			}
		}
		complete := true
		for _, obligationID := range obligationIDs {
			if !covered[obligationID] {
				complete = false
				break
			}
		}
		if !complete {
			continue
		}
		sort.Strings(ids)
		if !found || cost < bestCost || (cost == bestCost && len(ids) < bestCount) {
			found = true
			bestCost, bestCount = cost, len(ids)
			plans = [][]string{ids}
		} else if cost == bestCost && len(ids) == bestCount {
			plans = append(plans, ids)
		}
	}
	sort.Slice(plans, func(i, j int) bool {
		return strings.Join(plans[i], "\x00") < strings.Join(plans[j], "\x00")
	})
	return bestCost, bestCount, plans, found
}

func TestDifferentialAgainstIndependentAtomicCoverOracle(t *testing.T) {
	rng := rand.New(rand.NewSource(0xD1CC))
	for caseIndex := 0; caseIndex < 64; caseIndex++ {
		obligationCount := 2 + rng.Intn(4)
		candidateCount := 4 + rng.Intn(5)
		obligationIDs := make([]string, obligationCount)
		children := make([]ObligationNode, obligationCount)
		for i := 0; i < obligationCount; i++ {
			obligationIDs[i] = fmt.Sprintf("obligation-%02d", i)
			children[i] = ObligationNode{ID: fmt.Sprintf("atom-%02d", i), Kind: Atom, ObligationID: obligationIDs[i]}
		}
		root := ObligationNode{ID: "root", Kind: All, Children: children}
		candidates := make([]Candidate, candidateCount)
		for i := 0; i < candidateCount; i++ {
			covers := []string{}
			for _, obligationID := range obligationIDs {
				if rng.Intn(2) == 0 {
					covers = append(covers, obligationID)
				}
			}
			if len(covers) == 0 {
				covers = append(covers, obligationIDs[rng.Intn(len(obligationIDs))])
			}
			candidates[i] = candidate(fmt.Sprintf("candidate-%02d", i), covers, uint64(1+rng.Intn(20)))
		}
		wantCost, wantCount, wantPlans, wantFound := referenceAtomicCoverOptimum(candidates, obligationIDs)
		got, err := MinimizeEvidence(root, candidates, testContext())
		if err != nil {
			t.Fatalf("case %d: %v", caseIndex, err)
		}
		if !wantFound {
			if got.Status != NoPlan {
				t.Fatalf("case %d: reference says no plan, compiler returned %+v", caseIndex, got)
			}
			continue
		}
		if got.Status != OptimalExact || got.OptimalCostUnits != wantCost ||
			got.MinimumEvidenceCount != wantCount || !reflect.DeepEqual(got.OptimalPlans, wantPlans) {
			t.Fatalf("case %d: compiler differs from independent oracle\n got: %+v\nwant cost=%d count=%d plans=%v", caseIndex, got, wantCost, wantCount, wantPlans)
		}
	}
}
