package compiler

import (
	"reflect"
	"testing"
)

func digest(ch string) string { return "sha256:" + stringsRepeat(ch,64) }
func stringsRepeat(s string,n int)string{out:="";for len(out)<n{out+=s};return out[:n]}
func context()Context{return Context{SubjectDigest:digest("1"),ScopeDigest:digest("2"),FrontierDigest:digest("3"),ProfileDigest:digest("4"),CostProfileRef:"microcost-v1",CostUnit:"microcredits",MaxSubsets:1<<16,MaxPlans:100}}
func cand(id string,covers []string,cost uint64)Candidate{c:=context();return Candidate{ID:id,Covers:covers,Disposition:VerifiedWithinProfile,SubjectDigest:c.SubjectDigest,ScopeDigest:c.ScopeDigest,FrontierDigest:c.FrontierDigest,ProfileDigest:c.ProfileDigest,FailureDomains:[]FailureDomain{{"operator","operator:"+id}},CostUnits:cost}}

func TestExactANDORMinimum(t *testing.T){root:=ObligationNode{ID:"root",Kind:All,Children:[]ObligationNode{{ID:"source",Kind:Atom,ObligationID:"source"},{ID:"authority",Kind:Any,Children:[]ObligationNode{{ID:"signed",Kind:Atom,ObligationID:"signed-authority"},{ID:"formal",Kind:Atom,ObligationID:"formal-authority"}}},{ID:"action",Kind:Atom,ObligationID:"action"}}};r,e:=MinimizeEvidence(root,[]Candidate{cand("source-evidence",[]string{"source"},5),cand("signed-evidence",[]string{"signed-authority"},10),cand("formal-evidence",[]string{"formal-authority"},4),cand("action-evidence",[]string{"action"},3)},context());if e!=nil{t.Fatal(e)};want:=[][]string{{"action-evidence","formal-evidence","source-evidence"}};if r.Status!=OptimalExact||r.OptimalCostUnits!=12||r.MinimumEvidenceCount!=3||!reflect.DeepEqual(r.OptimalPlans,want)||!r.Exhaustive{t.Fatalf("unexpected exact optimum: %+v",r)};if !r.PlanIsNotEvidenceQualification||r.ActionAuthorized{t.Fatalf("unsafe output boundary: %+v",r)}}

func TestExcludesWrongScopeUnqualifiedAndFailedDomain(t *testing.T){root:=ObligationNode{ID:"root",Kind:Atom,ObligationID:"source"};good:=cand("good",[]string{"source"},5);wrong:=cand("wrong",[]string{"source"},1);wrong.ScopeDigest=digest("9");unknown:=cand("unknown",[]string{"missing"},1);bad:=cand("bad",[]string{"source"},1);bad.Disposition=Indeterminate;failed:=cand("failed",[]string{"source"},1);failed.FailureDomains=append(failed.FailureDomains,FailureDomain{"operator","shared"});ctx:=context();ctx.FailedDomains=[]string{"shared"};r,e:=MinimizeEvidence(root,[]Candidate{wrong,unknown,bad,failed,good},ctx);if e!=nil{t.Fatal(e)};if r.Status!=OptimalExact||r.OptimalCostUnits!=5||r.AdmissibleCount!=1||len(r.Excluded)!=4{t.Fatalf("bad candidate filtering: %+v",r)}}

func TestIndependenceRequiresDistinctCandidatesAndDisjointLineage(t *testing.T){root:=ObligationNode{ID:"root",Kind:All,Children:[]ObligationNode{{ID:"a",Kind:Atom,ObligationID:"a"},{ID:"b",Kind:Atom,ObligationID:"b"}}};a:=cand("a-shared",[]string{"a"},1);b:=cand("b-shared",[]string{"b"},1);a.FailureDomains=[]FailureDomain{{"operator","shared"}};b.FailureDomains=[]FailureDomain{{"operator","shared"}};ai:=cand("a-independent",[]string{"a"},3);bi:=cand("b-independent",[]string{"b"},3);ctx:=context();ctx.Independence=[]IndependenceConstraint{{ID:"two-sources",Obligations:[]string{"a","b"},DisjointClasses:[]string{"operator"}}};r,e:=MinimizeEvidence(root,[]Candidate{a,b,ai,bi},ctx);if e!=nil{t.Fatal(e)};want:=[][]string{{"a-independent","b-shared"},{"a-shared","b-independent"}};if r.OptimalCostUnits!=4||!reflect.DeepEqual(r.OptimalPlans,want){t.Fatalf("common-cause pair accepted or minima differ: %+v",r)}}

func TestMissingLineageIsNotIndependence(t *testing.T){root:=ObligationNode{ID:"root",Kind:All,Children:[]ObligationNode{{ID:"a",Kind:Atom,ObligationID:"a"},{ID:"b",Kind:Atom,ObligationID:"b"}}};a:=cand("a",[]string{"a"},1);b:=cand("b",[]string{"b"},1);b.FailureDomains=nil;ctx:=context();ctx.Independence=[]IndependenceConstraint{{ID:"independent",Obligations:[]string{"a","b"},DisjointClasses:[]string{"operator"}}};r,e:=MinimizeEvidence(root,[]Candidate{a,b},ctx);if e!=nil{t.Fatal(e)};if r.Status!=NoPlan{t.Fatalf("missing lineage became independence: %+v",r)}}

func TestPermutationInvariantAndSearchLimitHonest(t *testing.T){a:=ObligationNode{ID:"root",Kind:All,Children:[]ObligationNode{{ID:"a",Kind:Atom,ObligationID:"a"},{ID:"b",Kind:Atom,ObligationID:"b"}}};b:=ObligationNode{ID:"root",Kind:All,Children:[]ObligationNode{{ID:"b",Kind:Atom,ObligationID:"b"},{ID:"a",Kind:Atom,ObligationID:"a"}}};items:=[]Candidate{cand("a1",[]string{"a"},2),cand("b1",[]string{"b"},2)};left,e:=MinimizeEvidence(a,items,context());if e!=nil{t.Fatal(e)};items[0],items[1]=items[1],items[0];right,e:=MinimizeEvidence(b,items,context());if e!=nil{t.Fatal(e)};if left.ExpressionDigest!=right.ExpressionDigest||left.ContextDigest!=right.ContextDigest||!reflect.DeepEqual(left.OptimalPlans,right.OptimalPlans){t.Fatal("input permutation changed canonical result")};ctx:=context();ctx.MaxSubsets=2;r,e:=MinimizeEvidence(ObligationNode{ID:"root",Kind:Atom,ObligationID:"a"},[]Candidate{cand("a1",[]string{"a"},1),cand("a2",[]string{"a"},2)},ctx);if e!=nil{t.Fatal(e)};if r.Status!=SearchLimited||r.Exhaustive{t.Fatalf("search cap falsely claimed optimality: %+v",r)}}

func TestInvalidExpressionAndProfileDigestRejected(t *testing.T){if _,e:=MinimizeEvidence(ObligationNode{ID:"root",Kind:All},nil,context());e==nil{t.Fatal("empty AND accepted")};ctx:=context();ctx.ProfileDigest="bad";if _,e:=MinimizeEvidence(ObligationNode{ID:"root",Kind:Atom,ObligationID:"x"},nil,ctx);e==nil{t.Fatal("invalid profile digest accepted")}}


func TestIndependenceConstraintCannotTurnORAlternativesIntoAND(t *testing.T) {
	root := ObligationNode{ID: "root", Kind: All, Children: []ObligationNode{
		{ID: "required", Kind: Atom, ObligationID: "source"},
		{ID: "choice", Kind: Any, Children: []ObligationNode{
			{ID: "alt-a", Kind: Atom, ObligationID: "authority-a"},
			{ID: "alt-b", Kind: Atom, ObligationID: "authority-b"},
		}},
	}}
	ctx := context()
	ctx.Independence = []IndependenceConstraint{{
		ID: "invalid-branch-constraint", Obligations: []string{"authority-a", "authority-b"},
		DisjointClasses: []string{"operator"},
	}}
	if _, err := MinimizeEvidence(root, nil, ctx); err == nil {
		t.Fatal("independence constraint across mutually exclusive alternatives accepted")
	}
}
