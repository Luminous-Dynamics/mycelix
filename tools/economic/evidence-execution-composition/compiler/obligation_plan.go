package compiler

import (
	"crypto/sha256"
	"encoding/hex"
	"encoding/json"
	"errors"
	"fmt"
	"math"
	"sort"
	"strings"
)

type NodeKind string

const (
	Atom NodeKind = "atom"
	All  NodeKind = "all_of"
	Any  NodeKind = "any_of"
)

type ObligationNode struct {
	ID           string           `json:"id"`
	Kind         NodeKind         `json:"kind"`
	ObligationID string           `json:"obligation_id,omitempty"`
	Children     []ObligationNode `json:"children,omitempty"`
}

type EvidenceDisposition string

const (
	VerifiedWithinProfile EvidenceDisposition = "VerifiedWithinProfile"
	Rejected              EvidenceDisposition = "Rejected"
	Indeterminate         EvidenceDisposition = "Indeterminate"
	UnsupportedByProfile  EvidenceDisposition = "UnsupportedByProfile"
	NotEvaluated          EvidenceDisposition = "NotEvaluated"
	NotApplicable         EvidenceDisposition = "NotApplicable"
)

type FailureDomain struct {
	Class string `json:"class"`
	ID    string `json:"id"`
}

type Candidate struct {
	ID             string              `json:"id"`
	Covers         []string            `json:"covers"`
	Disposition    EvidenceDisposition `json:"disposition"`
	SubjectDigest  string              `json:"subject_digest"`
	ScopeDigest    string              `json:"scope_digest"`
	FrontierDigest string              `json:"frontier_digest"`
	ProfileDigest  string              `json:"profile_digest"`
	FailureDomains []FailureDomain     `json:"failure_domains"`
	CostUnits      uint64              `json:"cost_units"`
}

type IndependenceConstraint struct {
	ID              string   `json:"id"`
	Obligations     []string `json:"obligations"`
	DisjointClasses []string `json:"disjoint_classes"`
}

type Context struct {
	SubjectDigest  string                   `json:"subject_digest"`
	ScopeDigest    string                   `json:"scope_digest"`
	FrontierDigest string                   `json:"frontier_digest"`
	ProfileDigest  string                   `json:"profile_digest"`
	FailedDomains  []string                 `json:"failed_domains,omitempty"`
	Independence   []IndependenceConstraint `json:"independence,omitempty"`
	CostProfileRef string                   `json:"cost_profile_ref"`
	CostUnit       string                   `json:"cost_unit"`
	MaxSubsets     uint64                   `json:"max_subsets"`
	MaxPlans       int                      `json:"max_plans"`
}

type Exclusion struct {
	CandidateID string `json:"candidate_id"`
	Code        string `json:"code"`
}

type Status string

const (
	OptimalExact  Status = "OPTIMAL_EXACT"
	NoPlan        Status = "NO_ADMISSIBLE_PLAN"
	SearchLimited Status = "SEARCH_LIMIT_REACHED"
)

type Result struct {
	Status                        Status      `json:"status"`
	ExpressionDigest              string      `json:"expression_digest"`
	ContextDigest                 string      `json:"context_digest"`
	CostProfileRef                string      `json:"cost_profile_ref"`
	CostUnit                      string      `json:"cost_unit"`
	OptimalCostUnits              uint64      `json:"optimal_cost_units,omitempty"`
	MinimumEvidenceCount          int         `json:"minimum_evidence_count,omitempty"`
	OptimalPlans                  [][]string  `json:"optimal_plans,omitempty"`
	AllOptimalPlansReturned       bool        `json:"all_optimal_plans_returned"`
	AdmissibleCount               int         `json:"admissible_count"`
	Excluded                      []Exclusion `json:"excluded"`
	EvaluatedSubsets              uint64      `json:"evaluated_subsets"`
	TotalSubsets                  uint64      `json:"total_subsets"`
	Exhaustive                    bool        `json:"exhaustive"`
	PlanIsNotEvidenceQualification bool        `json:"plan_is_not_evidence_qualification"`
	ActionAuthorized              bool        `json:"action_authorized"`
}

func identifier(s string) bool { return s != "" && len(s) <= 256 && strings.TrimSpace(s) == s }

func sha256Ref(s string) bool {
	if !strings.HasPrefix(s, "sha256:") || len(s) != 71 || strings.ToLower(s) != s {
		return false
	}
	b, err := hex.DecodeString(strings.TrimPrefix(s, "sha256:"))
	return err == nil && len(b) == sha256.Size
}

func hashJSON(v any) (string, error) {
	b, err := json.Marshal(v)
	if err != nil {
		return "", err
	}
	h := sha256.Sum256(b)
	return "sha256:" + hex.EncodeToString(h[:]), nil
}

func compile(root ObligationNode) (ObligationNode, map[string]bool, map[string]bool, string, error) {
	nodes, obligations, count := map[string]bool{}, map[string]bool{}, 0
	var walk func(ObligationNode, int) (ObligationNode, error)
	walk = func(n ObligationNode, depth int) (ObligationNode, error) {
		count++
		if count > 4096 || depth > 128 {
			return n, errors.New("obligation expression exceeds node/depth limit")
		}
		if !identifier(n.ID) || nodes[n.ID] {
			return n, fmt.Errorf("invalid or duplicate node ID %q", n.ID)
		}
		nodes[n.ID] = true
		switch n.Kind {
		case Atom:
			if !identifier(n.ObligationID) || len(n.Children) != 0 {
				return n, fmt.Errorf("invalid atom %q", n.ID)
			}
			obligations[n.ObligationID] = true
		case All, Any:
			if n.ObligationID != "" || len(n.Children) == 0 {
				return n, fmt.Errorf("invalid operator %q", n.ID)
			}
			children := make([]ObligationNode, 0, len(n.Children))
			for _, child := range n.Children {
				c, err := walk(child, depth+1)
				if err != nil {
					return n, err
				}
				children = append(children, c)
			}
			sort.Slice(children, func(i, j int) bool {
				a, _ := json.Marshal(children[i])
				b, _ := json.Marshal(children[j])
				return string(a) < string(b)
			})
			n.Children = children
		default:
			return n, fmt.Errorf("unsupported node kind %q", n.Kind)
		}
		return n, nil
	}
	c, err := walk(root, 1)
	if err != nil {
		return c, nil, nil, "", err
	}
	mandatory := requiredObligations(c)
	d, err := hashJSON(c)
	return c, obligations, mandatory, d, err
}

// requiredObligations returns atoms that occur on every satisfying branch:
// All unions child requirements; Any intersects them. Independence constraints
// must be scoped to this co-required set, never to mutually exclusive options.
func requiredObligations(n ObligationNode) map[string]bool {
	switch n.Kind {
	case Atom:
		return map[string]bool{n.ObligationID: true}
	case All:
		out := map[string]bool{}
		for _, child := range n.Children {
			for id := range requiredObligations(child) {
				out[id] = true
			}
		}
		return out
	case Any:
		if len(n.Children) == 0 {
			return map[string]bool{}
		}
		out := requiredObligations(n.Children[0])
		for _, child := range n.Children[1:] {
			next := requiredObligations(child)
			for id := range out {
				if !next[id] {
					delete(out, id)
				}
			}
		}
		return out
	default:
		return map[string]bool{}
	}
}

func validateContext(c Context, obligations, mandatory map[string]bool) (map[string]bool, string, error) {
	for label, d := range map[string]string{
		"subject": c.SubjectDigest, "scope": c.ScopeDigest,
		"frontier": c.FrontierDigest, "profile": c.ProfileDigest,
	} {
		if !sha256Ref(d) {
			return nil, "", fmt.Errorf("%s digest must be lowercase sha256", label)
		}
	}
	if !identifier(c.CostProfileRef) || !identifier(c.CostUnit) || c.MaxSubsets == 0 || c.MaxPlans < 0 {
		return nil, "", errors.New("invalid cost profile, unit or search limits")
	}
	failed := map[string]bool{}
	for _, id := range c.FailedDomains {
		if !identifier(id) || failed[id] {
			return nil, "", fmt.Errorf("invalid/duplicate failed domain %q", id)
		}
		failed[id] = true
	}
	constraintIDs := map[string]bool{}
	for _, x := range c.Independence {
		if !identifier(x.ID) || constraintIDs[x.ID] || len(x.Obligations) < 2 || len(x.DisjointClasses) == 0 {
			return nil, "", fmt.Errorf("invalid independence constraint %q", x.ID)
		}
		constraintIDs[x.ID] = true
		seen := map[string]bool{}
		for _, id := range x.Obligations {
			if !obligations[id] || !mandatory[id] || seen[id] {
				return nil, "", fmt.Errorf("invalid/duplicate obligation %q in %s", id, x.ID)
			}
			seen[id] = true
		}
		seen = map[string]bool{}
		for _, cl := range x.DisjointClasses {
			if !identifier(cl) || seen[cl] {
				return nil, "", fmt.Errorf("invalid/duplicate domain class %q in %s", cl, x.ID)
			}
			seen[cl] = true
		}
	}
	canonical := c
	canonical.FailedDomains = append([]string(nil), c.FailedDomains...)
	sort.Strings(canonical.FailedDomains)
	canonical.Independence = append([]IndependenceConstraint(nil), c.Independence...)
	for i := range canonical.Independence {
		canonical.Independence[i].Obligations = append([]string(nil), c.Independence[i].Obligations...)
		sort.Strings(canonical.Independence[i].Obligations)
		canonical.Independence[i].DisjointClasses = append([]string(nil), c.Independence[i].DisjointClasses...)
		sort.Strings(canonical.Independence[i].DisjointClasses)
	}
	sort.Slice(canonical.Independence, func(i, j int) bool {
		return canonical.Independence[i].ID < canonical.Independence[j].ID
	})
	d, err := hashJSON(canonical)
	return failed, d, err
}

func prepare(input []Candidate, c Context, obligations, failed map[string]bool) ([]Candidate, []Exclusion, error) {
	seen := map[string]bool{}
	ok := []Candidate{}
	excluded := []Exclusion{}
	for _, raw := range input {
		if !identifier(raw.ID) || seen[raw.ID] {
			return nil, nil, fmt.Errorf("invalid/duplicate candidate ID %q", raw.ID)
		}
		seen[raw.ID] = true
		x := raw
		x.Covers = append([]string(nil), raw.Covers...)
		sort.Strings(x.Covers)
		x.FailureDomains = append([]FailureDomain(nil), raw.FailureDomains...)
		sort.Slice(x.FailureDomains, func(i, j int) bool {
			if x.FailureDomains[i].Class == x.FailureDomains[j].Class {
				return x.FailureDomains[i].ID < x.FailureDomains[j].ID
			}
			return x.FailureDomains[i].Class < x.FailureDomains[j].Class
		})
		ex := func(code string) { excluded = append(excluded, Exclusion{x.ID, code}) }
		switch {
		case x.Disposition != VerifiedWithinProfile:
			ex("EVIDENCE_NOT_ESTABLISHED")
			continue
		case x.SubjectDigest != c.SubjectDigest:
			ex("SUBJECT_MISMATCH")
			continue
		case x.ScopeDigest != c.ScopeDigest:
			ex("SCOPE_MISMATCH")
			continue
		case x.FrontierDigest != c.FrontierDigest:
			ex("FRONTIER_MISMATCH")
			continue
		case x.ProfileDigest != c.ProfileDigest:
			ex("PROFILE_MISMATCH")
			continue
		case len(x.Covers) == 0:
			ex("NO_OBLIGATION_COVERAGE")
			continue
		}
		bad := false
		for i, id := range x.Covers {
			if !identifier(id) || !obligations[id] || (i > 0 && x.Covers[i-1] == id) {
				bad = true
				break
			}
		}
		if bad {
			ex("INVALID_OBLIGATION_COVERAGE")
			continue
		}
		for i, d := range x.FailureDomains {
			if !identifier(d.Class) || !identifier(d.ID) || (i > 0 && x.FailureDomains[i-1] == d) || failed[d.ID] {
				bad = true
				break
			}
		}
		if bad {
			ex("INVALID_OR_FAILED_LINEAGE")
			continue
		}
		ok = append(ok, x)
	}
	sort.Slice(ok, func(i, j int) bool { return ok[i].ID < ok[j].ID })
	sort.Slice(excluded, func(i, j int) bool {
		if excluded[i].CandidateID == excluded[j].CandidateID {
			return excluded[i].Code < excluded[j].Code
		}
		return excluded[i].CandidateID < excluded[j].CandidateID
	})
	return ok, excluded, nil
}

func evaluate(n ObligationNode, covered map[string]bool) bool {
	switch n.Kind {
	case Atom:
		return covered[n.ObligationID]
	case All:
		for _, ch := range n.Children {
			if !evaluate(ch, covered) {
				return false
			}
		}
		return true
	case Any:
		for _, ch := range n.Children {
			if evaluate(ch, covered) {
				return true
			}
		}
	}
	return false
}

func disjoint(a, b Candidate, classes []string) bool {
	for _, cl := range classes {
		left, right := map[string]bool{}, map[string]bool{}
		for _, d := range a.FailureDomains {
			if d.Class == cl {
				left[d.ID] = true
			}
		}
		for _, d := range b.FailureDomains {
			if d.Class == cl {
				right[d.ID] = true
			}
		}
		if len(left) == 0 || len(right) == 0 {
			return false
		}
		for id := range left {
			if right[id] {
				return false
			}
		}
	}
	return true
}

func independent(selected []Candidate, constraints []IndependenceConstraint) bool {
	for _, x := range constraints {
		choices := make([][]Candidate, len(x.Obligations))
		for i, id := range x.Obligations {
			for _, c := range selected {
				for _, covered := range c.Covers {
					if covered == id {
						choices[i] = append(choices[i], c)
						break
					}
				}
			}
			if len(choices[i]) == 0 {
				return false
			}
		}
		used := map[string]bool{}
		assigned := []Candidate{}
		var search func(int) bool
		search = func(i int) bool {
			if i == len(choices) {
				return true
			}
			for _, c := range choices[i] {
				if used[c.ID] {
					continue
				}
				valid := true
				for _, prior := range assigned {
					if !disjoint(prior, c, x.DisjointClasses) {
						valid = false
						break
					}
				}
				if !valid {
					continue
				}
				used[c.ID] = true
				assigned = append(assigned, c)
				if search(i + 1) {
					return true
				}
				assigned = assigned[:len(assigned)-1]
				delete(used, c.ID)
			}
			return false
		}
		if !search(0) {
			return false
		}
	}
	return true
}

// MinimizeEvidence performs exact subset enumeration over at most 24 admissible
// candidates. It returns a plan over metadata, never a qualified certificate or
// an action authorization. The full DJCC verifier must re-check acquired bytes.
func MinimizeEvidence(root ObligationNode, candidates []Candidate, ctx Context) (Result, error) {
	expr, obligations, mandatory, exprDigest, err := compile(root)
	if err != nil {
		return Result{}, err
	}
	failed, ctxDigest, err := validateContext(ctx, obligations, mandatory)
	if err != nil {
		return Result{}, err
	}
	admissible, excluded, err := prepare(candidates, ctx, obligations, failed)
	if err != nil {
		return Result{}, err
	}
	if len(admissible) > 24 {
		return Result{}, errors.New("exact solver limit is 24 admissible candidates")
	}
	r := Result{
		Status: NoPlan, ExpressionDigest: exprDigest, ContextDigest: ctxDigest,
		CostProfileRef: ctx.CostProfileRef, CostUnit: ctx.CostUnit,
		AllOptimalPlansReturned: true, AdmissibleCount: len(admissible),
		Excluded: excluded, PlanIsNotEvidenceQualification: true, ActionAuthorized: false,
	}
	total := uint64(1) << uint(len(admissible))
	r.TotalSubsets = total
	if total > ctx.MaxSubsets {
		r.Status = SearchLimited
		return r, nil
	}
	r.Exhaustive = true
	bestCost, bestCount := uint64(math.MaxUint64), math.MaxInt
	limit := ctx.MaxPlans
	if limit == 0 {
		limit = 1000
	}
	for mask := uint64(0); mask < total; mask++ {
		r.EvaluatedSubsets++
		selected, covered, cost := []Candidate{}, map[string]bool{}, uint64(0)
		for i, c := range admissible {
			if mask&(uint64(1)<<uint(i)) == 0 {
				continue
			}
			if math.MaxUint64-cost < c.CostUnits {
				return Result{}, errors.New("candidate cost sum overflows uint64")
			}
			cost += c.CostUnits
			selected = append(selected, c)
			for _, id := range c.Covers {
				covered[id] = true
			}
		}
		if !evaluate(expr, covered) || !independent(selected, ctx.Independence) {
			continue
		}
		ids := make([]string, len(selected))
		for i, c := range selected {
			ids[i] = c.ID
		}
		sort.Strings(ids)
		if cost < bestCost || (cost == bestCost && len(ids) < bestCount) {
			bestCost, bestCount = cost, len(ids)
			r.OptimalPlans = [][]string{ids}
			r.AllOptimalPlansReturned = true
		} else if cost == bestCost && len(ids) == bestCount {
			if len(r.OptimalPlans) < limit {
				r.OptimalPlans = append(r.OptimalPlans, ids)
			} else {
				r.AllOptimalPlansReturned = false
			}
		}
	}
	if len(r.OptimalPlans) == 0 {
		return r, nil
	}
	sort.Slice(r.OptimalPlans, func(i, j int) bool {
		return strings.Join(r.OptimalPlans[i], "\x00") < strings.Join(r.OptimalPlans[j], "\x00")
	})
	r.Status, r.OptimalCostUnits, r.MinimumEvidenceCount = OptimalExact, bestCost, bestCount
	return r, nil
}