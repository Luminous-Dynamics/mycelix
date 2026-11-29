package compiler

import (
	"errors"
	"fmt"
	"sort"
	"strings"
)

type CutSetMode string

const (
	EvidenceChannelCutSets CutSetMode = "evidence_channel"
	FailureDomainCutSets   CutSetMode = "failure_domain"
)

type CutSetStatus string

const (
	CutSetsExact                  CutSetStatus = "CUT_SETS_EXACT"
	CutSetsSearchLimited          CutSetStatus = "CUT_SET_SEARCH_LIMIT_REACHED"
	CutSetsOutputLimited          CutSetStatus = "CUT_SET_OUTPUT_LIMIT_REACHED"
	CutSetsBaselineNotEstablished CutSetStatus = "BASELINE_NOT_ESTABLISHED"
)

type ResidualSharedDomain struct {
	Class                     string   `json:"class"`
	ID                        string   `json:"id"`
	SurvivingEvidenceChannels []string `json:"surviving_evidence_channels"`
}

type MinimalCutSet struct {
	IDs                       []string               `json:"ids"`
	AffectedEvidenceChannels  []string               `json:"affected_evidence_channels"`
	SurvivingEvidenceChannels []string               `json:"surviving_evidence_channels"`
	AffectedFailureDomains    []FailureDomain        `json:"affected_failure_domains"`
	ResidualSharedLineage     []ResidualSharedDomain `json:"residual_shared_lineage"`
	ResultingDisposition      EvidenceDisposition    `json:"resulting_disposition"`
}

type CutSetResult struct {
	Status                    CutSetStatus    `json:"status"`
	Mode                      CutSetMode      `json:"mode"`
	ExpressionDigest          string          `json:"expression_digest"`
	ContextDigest             string          `json:"context_digest"`
	ModelDigest               string          `json:"model_digest"`
	TotalSubsets              uint64          `json:"total_subsets"`
	EvaluatedSubsets          uint64          `json:"evaluated_subsets"`
	Exhaustive                bool            `json:"exhaustive"`
	AllCutSetsReturned        bool            `json:"all_cut_sets_returned"`
	MinimalCutSetCount        uint64          `json:"minimal_cut_set_count"`
	CutSets                   []MinimalCutSet `json:"cut_sets"`
	PlanIsProbabilityClaim    bool            `json:"plan_is_probability_claim"`
	LossMeansPropositionFalse bool            `json:"loss_means_proposition_false"`
}

type cutModel struct {
	Mode       CutSetMode  `json:"mode"`
	Expression string      `json:"expression_digest"`
	Context    string      `json:"context_digest"`
	Candidates []Candidate `json:"candidates"`
}

// FindMinimalCutSets computes all inclusion-minimal evidence-channel or
// failure-domain removals that make the originally established obligation
// expression cease to be established under the declared finite model.
//
// This is structural analysis only: it makes no probability claim and evidence
// loss results in Indeterminate, not an assertion that the underlying
// proposition is false. Failure-domain mode requires disclosed lineage for
// every admissible evidence channel. maxElements is a hard finite-model bound;
// maxSubsets and maxResults bound work and result materialization.
func FindMinimalCutSets(
	root ObligationNode,
	candidates []Candidate,
	ctx Context,
	mode CutSetMode,
	maxElements int,
	maxSubsets uint64,
	maxResults int,
) (CutSetResult, error) {
	if mode != EvidenceChannelCutSets && mode != FailureDomainCutSets {
		return CutSetResult{}, fmt.Errorf("unsupported cut-set mode %q", mode)
	}
	if maxElements < 1 || maxElements > 24 || maxSubsets == 0 || maxResults < 1 {
		return CutSetResult{}, errors.New("cut-set limits must be positive; maxElements must be between 1 and 24")
	}
	expr, obligations, mandatory, exprDigest, err := compile(root)
	if err != nil {
		return CutSetResult{}, err
	}
	failed, ctxDigest, err := validateContext(ctx, obligations, mandatory)
	if err != nil {
		return CutSetResult{}, err
	}
	admissible, _, err := prepare(candidates, ctx, obligations, failed)
	if err != nil {
		return CutSetResult{}, err
	}

	result := CutSetResult{
		Status: CutSetsBaselineNotEstablished, Mode: mode,
		ExpressionDigest: exprDigest, ContextDigest: ctxDigest,
		AllCutSetsReturned: true, CutSets: []MinimalCutSet{},
		PlanIsProbabilityClaim: false, LossMeansPropositionFalse: false,
	}
	if len(admissible) == 0 {
		return result, nil
	}
	if mode == FailureDomainCutSets {
		domainClasses := map[string]string{}
		for _, candidate := range admissible {
			if len(candidate.FailureDomains) == 0 {
				return CutSetResult{}, fmt.Errorf("failure-domain cut sets require disclosed lineage for candidate %q", candidate.ID)
			}
			for _, domain := range candidate.FailureDomains {
				if priorClass, exists := domainClasses[domain.ID]; exists && priorClass != domain.Class {
					return CutSetResult{}, fmt.Errorf("failure-domain ID %q has conflicting classes %q and %q", domain.ID, priorClass, domain.Class)
				}
				domainClasses[domain.ID] = domain.Class
			}
		}
	}

	// Sort and copy every candidate component so the cut-model digest is
	// invariant to candidate, coverage and lineage row order.
	canonicalCandidates := make([]Candidate, len(admissible))
	for i, candidate := range admissible {
		canonicalCandidates[i] = candidate
		canonicalCandidates[i].Covers = append([]string(nil), candidate.Covers...)
		sort.Strings(canonicalCandidates[i].Covers)
		canonicalCandidates[i].FailureDomains = append([]FailureDomain(nil), candidate.FailureDomains...)
		sort.Slice(canonicalCandidates[i].FailureDomains, func(a, b int) bool {
			if canonicalCandidates[i].FailureDomains[a].Class == canonicalCandidates[i].FailureDomains[b].Class {
				return canonicalCandidates[i].FailureDomains[a].ID < canonicalCandidates[i].FailureDomains[b].ID
			}
			return canonicalCandidates[i].FailureDomains[a].Class < canonicalCandidates[i].FailureDomains[b].Class
		})
	}
	modelDigest, err := hashJSON(cutModel{Mode: mode, Expression: exprDigest, Context: ctxDigest, Candidates: canonicalCandidates})
	if err != nil {
		return CutSetResult{}, err
	}
	result.ModelDigest = modelDigest

	elements := make([]string, 0, len(admissible))
	if mode == EvidenceChannelCutSets {
		for _, candidate := range admissible {
			elements = append(elements, candidate.ID)
		}
	} else {
		domainSet := map[string]bool{}
		for _, candidate := range admissible {
			for _, domain := range candidate.FailureDomains {
				domainSet[domain.ID] = true
			}
		}
		for id := range domainSet {
			elements = append(elements, id)
		}
	}
	sort.Strings(elements)
	if len(elements) > maxElements {
		return CutSetResult{}, fmt.Errorf("cut-set model has %d removable elements; configured maximum is %d", len(elements), maxElements)
	}
	total := uint64(1) << uint(len(elements))
	result.TotalSubsets = total
	if total > maxSubsets {
		result.Status = CutSetsSearchLimited
		return result, nil
	}

	// Build an element-to-candidate relation once. In evidence-channel mode
	// each element removes one candidate; in failure-domain mode one domain may
	// remove several evidence channels that share it.
	candidateIndexesByElement := make([][]int, len(elements))
	for elementIndex, elementID := range elements {
		for candidateIndex, candidate := range admissible {
			remove := false
			if mode == EvidenceChannelCutSets {
				remove = candidate.ID == elementID
			} else {
				for _, domain := range candidate.FailureDomains {
					if domain.ID == elementID {
						remove = true
						break
					}
				}
			}
			if remove {
				candidateIndexesByElement[elementIndex] = append(candidateIndexesByElement[elementIndex], candidateIndex)
			}
		}
	}

	evaluatedMasks := uint64(0)
	maskFails := func(mask uint64) bool {
		evaluatedMasks++
		removedCandidates := make([]bool, len(admissible))
		for elementIndex := range elements {
			if mask&(uint64(1)<<uint(elementIndex)) == 0 {
				continue
			}
			for _, candidateIndex := range candidateIndexesByElement[elementIndex] {
				removedCandidates[candidateIndex] = true
			}
		}
		survivors := make([]Candidate, 0, len(admissible))
		covered := map[string]bool{}
		for i, candidate := range admissible {
			if removedCandidates[i] {
				continue
			}
			survivors = append(survivors, candidate)
			for _, obligationID := range candidate.Covers {
				covered[obligationID] = true
			}
		}
		return !evaluate(expr, covered) || !independent(survivors, ctx.Independence)
	}

	// If the original package is not established, there is no meaningful
	// defeater set relative to an established baseline.
	if maskFails(0) {
		result.EvaluatedSubsets = evaluatedMasks
		return result, nil
	}
	result.Status = CutSetsExact
	result.Exhaustive = true

	for mask := uint64(1); mask < total; mask++ {
		if !maskFails(mask) {
			continue
		}
		minimal := true
		for elementIndex := range elements {
			bit := uint64(1) << uint(elementIndex)
			if mask&bit == 0 {
				continue
			}
			if maskFails(mask &^ bit) {
				minimal = false
				break
			}
		}
		if !minimal {
			continue
		}

		removedElements := []string{}
		for elementIndex, elementID := range elements {
			if mask&(uint64(1)<<uint(elementIndex)) != 0 {
				removedElements = append(removedElements, elementID)
			}
		}
		removedCandidates := make([]bool, len(admissible))
		for elementIndex := range elements {
			if mask&(uint64(1)<<uint(elementIndex)) == 0 {
				continue
			}
			for _, candidateIndex := range candidateIndexesByElement[elementIndex] {
				removedCandidates[candidateIndex] = true
			}
		}
		cut := MinimalCutSet{IDs: removedElements, ResultingDisposition: Indeterminate}
		affectedDomains := map[FailureDomain]bool{}
		for i, candidate := range admissible {
			if removedCandidates[i] {
				cut.AffectedEvidenceChannels = append(cut.AffectedEvidenceChannels, candidate.ID)
				for _, domain := range candidate.FailureDomains {
					affectedDomains[domain] = true
				}
			} else {
				cut.SurvivingEvidenceChannels = append(cut.SurvivingEvidenceChannels, candidate.ID)
			}
		}
		for domain := range affectedDomains {
			cut.AffectedFailureDomains = append(cut.AffectedFailureDomains, domain)
		}
		sort.Strings(cut.AffectedEvidenceChannels)
		sort.Strings(cut.SurvivingEvidenceChannels)
		sort.Slice(cut.AffectedFailureDomains, func(i, j int) bool {
			if cut.AffectedFailureDomains[i].Class == cut.AffectedFailureDomains[j].Class {
				return cut.AffectedFailureDomains[i].ID < cut.AffectedFailureDomains[j].ID
			}
			return cut.AffectedFailureDomains[i].Class < cut.AffectedFailureDomains[j].Class
		})
		cut.ResidualSharedLineage = residualSharedDomains(admissible, removedCandidates)
		result.MinimalCutSetCount++
		if len(result.CutSets) < maxResults {
			result.CutSets = append(result.CutSets, cut)
		} else {
			result.AllCutSetsReturned = false
		}
	}
	result.EvaluatedSubsets = evaluatedMasks
	if !result.AllCutSetsReturned {
		result.Status = CutSetsOutputLimited
	}
	sort.Slice(result.CutSets, func(i, j int) bool {
		if len(result.CutSets[i].IDs) != len(result.CutSets[j].IDs) {
			return len(result.CutSets[i].IDs) < len(result.CutSets[j].IDs)
		}
		return strings.Join(result.CutSets[i].IDs, "\x00") < strings.Join(result.CutSets[j].IDs, "\x00")
	})
	return result, nil
}

func residualSharedDomains(candidates []Candidate, removed []bool) []ResidualSharedDomain {
	byDomain := map[FailureDomain][]string{}
	for i, candidate := range candidates {
		if i < len(removed) && removed[i] {
			continue
		}
		for _, domain := range candidate.FailureDomains {
			byDomain[domain] = append(byDomain[domain], candidate.ID)
		}
	}
	shared := []ResidualSharedDomain{}
	for domain, sources := range byDomain {
		if len(sources) < 2 {
			continue
		}
		sort.Strings(sources)
		shared = append(shared, ResidualSharedDomain{Class: domain.Class, ID: domain.ID, SurvivingEvidenceChannels: sources})
	}
	sort.Slice(shared, func(i, j int) bool {
		if shared[i].Class == shared[j].Class {
			return shared[i].ID < shared[j].ID
		}
		return shared[i].Class < shared[j].Class
	})
	return shared
}