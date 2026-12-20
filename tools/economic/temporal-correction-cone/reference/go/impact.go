package correctioncone

import (
	"container/heap"
	"crypto/sha256"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"sort"
	"strings"
	"unicode/utf8"
)

const (
	MaxCorrectionSupersededReceipts   = 10_000
	MaxCorrectionDependencyReceipts   = 100_000
	MaxReceiptInventoryRecords        = 1_000_000
	MaxExecutionSteps                 = 100_000
	MaxStepParents                    = 1_000
	MaxStepConsumedReceipts           = 100_000
	MaxTotalExecutionEdges            = 2_000_000
	MaxTotalConsumedReceiptReferences = 5_000_000
	MaxFrontierOwners                 = 100_000
	MaxTotalFrontierCoordinates       = 2_000_000
	MaxReferenceBytes                 = 1_024
)

type OwnerCut struct {
	OwnerRef string
	Sequence uint64
}

// Frontier is an owner-coordinate vector, never a scalar global sequence.
// UniverseRef and RegistryEpochRef must match before two vectors are compared.
type Frontier struct {
	UniverseRef      string
	RegistryEpochRef string
	Cuts             []OwnerCut
}

type OwnerGapRangeV1 struct {
	First uint64
	Last  uint64
}

type OwnerHistoryBindingV1 struct {
	OwnerRef          string
	OwnerHistoryRef   string
	SequenceCut       uint64
	TreeSize          uint64
	OwnerLogRootDigest string
	Gaps              []OwnerGapRangeV1
}

// GraphAdmissionContextV1 binds the immutable verifier/policy/frontier context
// and stable owner-history generations for a validated execution transcript.
type GraphAdmissionContextV1 struct {
	VerifierRef       string
	PolicyEpochRef    string
	FrontierDigest    string
	AcceptedFrontier  Frontier
	Owners            []OwnerHistoryBindingV1
}

type ReceiptRecord struct {
	Digest        string
	OwnerRef      string
	OwnerSequence uint64
}

// ParentStepBinding authenticates the predecessor outputs named by one DAG edge.
type ParentStepBinding struct {
	ParentStepID      string
	OutputStateDigest string
	OutputProofDigest string
}

// ExecutionStep binds state/proof artifacts and exact consumed evidence. Parent
// bindings authenticate the predecessor outputs named by the DAG edges.
type ExecutionStep struct {
	StepID                   string
	Frontier                 Frontier
	InputStateDigest         string
	OutputStateDigest        string
	InputProofDigest         string
	OutputProofDigest        string
	ReceiptPrefixDigest      string
	ProgramDigest            string
	PolicyDigest             string
	QueryPlanDigest          string
	ConsumedReceiptDigests   []string
	ConsumedReceiptSetDigest string
	ParentStepIDs            []string
	ParentStepBindings       []ParentStepBinding
}

// Correction describes a newly accepted receipt and the exact receipts it
// supersedes. Every superseded digest must also appear in CausalDependencyDigests.
type Correction struct {
	ReceiptDigest            string
	OwnerRef                 string
	OwnerSequence            uint64
	AcceptedFrontier         Frontier
	SupersededReceiptDigests []string
	CausalDependencyDigests  []string
}

type Disposition string

const (
	ImpactConeComputed Disposition = "ImpactConeComputedForSuppliedDAG"
	NoDependentSteps   Disposition = "NoDependentStepsInSuppliedDAG"
)

type Result struct {
	Disposition          Disposition
	CorrectionDigest     [32]byte
	GraphDigest          [32]byte
	StepCount            int
	StepIDs              []string
	ImpactStepIDs        []string
	RequalificationOrder []string
	BoundaryStepIDs      []string
	ImpactDigest         [32]byte
}

var (
	ErrMalformed                  = errors.New("malformed correction-impact input")
	ErrDigestMalformed            = errors.New("malformed sha256 digest")
	ErrFrontierIncomparable       = errors.New("frontiers have incompatible owner universes or registry epochs")
	ErrFrontierNotCovered         = errors.New("accepted frontier does not cover required owner cut")
	ErrCorrectionNotCausal        = errors.New("correction does not causally depend on every superseded receipt")
	ErrMissingSupersededReceipt   = errors.New("superseded receipt is absent from the authenticated receipt inventory")
	ErrCorrectionSequence         = errors.New("correction sequence does not follow same-owner superseded receipt")
	ErrCorrectionNotAfterStep     = errors.New("correction frontier does not strictly advance beyond an affected step frontier")
	ErrStepDependencyMissing      = errors.New("execution step references a missing parent step")
	ErrStepDependencyCycle        = errors.New("execution step dependency graph contains a cycle")
	ErrImpactSetMismatch          = errors.New("claimed correction impact set differs from independently computed closure")
	ErrStaleActiveHead            = errors.New("active state/proof head depends on superseded evidence")
	ErrDuplicateReference         = errors.New("duplicate identity or dependency reference")
	ErrParentOutputMismatch       = errors.New("parent state/proof binding does not match referenced execution step")
	ErrConsumedReceiptSetMismatch = errors.New("consumed receipt set does not match its canonical commitment")
)

type normalizedInput struct {
	context          GraphAdmissionContextV1
	receipts         map[string]ReceiptRecord
	receiptOrder     []string
	steps            []ExecutionStep
	stepIndex        map[string]int
	childOffsets     []int
	childIndices     []int
	receiptConsumers map[string][]int
	order            []int
}

// ValidatedExecutionGraphV1 is an immutable, admitted execution transcript.
// Its fields are private and its constructor deep-copies all caller-owned slices.
// The graph digest commits the complete supplied receipt inventory and DAG;
// upstream checkpoint verification must still authenticate those inputs.
type ValidatedExecutionGraphV1 struct {
	input      normalizedInput
	graphDigest [32]byte
}

func (g *ValidatedExecutionGraphV1) GraphDigest() [32]byte {
	if g == nil {
		return [32]byte{}
	}
	return g.graphDigest
}

func cloneExecutionStepsV1(steps []ExecutionStep) []ExecutionStep {
	cloned := make([]ExecutionStep, len(steps))
	for i, step := range steps {
		step.Frontier.Cuts = append([]OwnerCut(nil), step.Frontier.Cuts...)
		step.ConsumedReceiptDigests = append([]string(nil), step.ConsumedReceiptDigests...)
		step.ParentStepIDs = append([]string(nil), step.ParentStepIDs...)
		step.ParentStepBindings = append([]ParentStepBinding(nil), step.ParentStepBindings...)
		cloned[i] = step
	}
	return cloned
}

// BuildValidatedExecutionGraphV1 authenticates internal consistency of the
// supplied receipt inventory and execution DAG once, then stores immutable
// indexed structures for repeated correction-impact queries.
func BuildValidatedExecutionGraphV1(
	context GraphAdmissionContextV1,
	receipts []ReceiptRecord,
	steps []ExecutionStep,
) (*ValidatedExecutionGraphV1, error) {
	if len(receipts) > MaxReceiptInventoryRecords || len(steps) > MaxExecutionSteps {
		return nil, ErrMalformed
	}
	ownedContext := cloneGraphAdmissionContextV1(context)
	ownedReceipts := append([]ReceiptRecord(nil), receipts...)
	ownedSteps := cloneExecutionStepsV1(steps)
	input, err := validateExecutionGraphV1(ownedContext, ownedReceipts, ownedSteps)
	if err != nil {
		return nil, err
	}
	digest := hashExecutionGraphV1(input.context, input.steps, input.receiptOrder, input.receipts)
	return &ValidatedExecutionGraphV1{input: input, graphDigest: digest}, nil
}


// ComputeImpactCone validates the receipt, frontier and step evidence, then
// computes the exact transitive descendant closure of steps that consumed a
// superseded receipt. The returned boundary is the set of unaffected parent
// steps from which a recomputation may safely resume.
func ComputeImpactCone(
	correction Correction,
	receipts []ReceiptRecord,
	steps []ExecutionStep,
) (Result, error) {
	graph, err := BuildValidatedExecutionGraphV1(receipts, steps)
	if err != nil {
		return Result{}, err
	}
	result, err := graph.ComputeImpactCone(correction)
	if err != nil {
		return Result{}, err
	}
	result.StepIDs = make([]string, len(graph.input.steps))
	for i, step := range graph.input.steps {
		result.StepIDs[i] = step.StepID
	}
	return result, nil
}

// ComputeImpactCone evaluates a correction against an already admitted graph.
// Its direct-consumer lookup is indexed by receipt digest; descendants are
// traversed in the CSR graph. The admitted graph is not mutated.
func (g *ValidatedExecutionGraphV1) ComputeImpactCone(correction Correction) (Result, error) {
	if g == nil {
		return Result{}, ErrMalformed
	}
	correction, err := validateCorrectionAgainstGraphV1(correction, g)
	if err != nil {
		return Result{}, err
	}
	input := &g.input
	stepCount := len(input.steps)
	correctionDigest := hashCorrection(correction)

	// The reverse receipt-consumer index seeds only direct consumers. A sparse
	// map tracks the cone so a small correction does not allocate O(total steps).
	impacted := make(map[int]struct{})
	queue := make([]int, 0)
	for _, digest := range correction.SupersededReceiptDigests {
		for _, stepIndex := range input.receiptConsumers[digest] {
			if _, exists := impacted[stepIndex]; exists {
				continue
			}
			impacted[stepIndex] = struct{}{}
			queue = append(queue, stepIndex)
		}
	}
	for head := 0; head < len(queue); head++ {
		current := queue[head]
		for edge := input.childOffsets[current]; edge < input.childOffsets[current+1]; edge++ {
			child := input.childIndices[edge]
			if _, exists := impacted[child]; exists {
				continue
			}
			impacted[child] = struct{}{}
			queue = append(queue, child)
		}
	}

	impactIndexes := make([]int, 0, len(impacted))
	for index := range impacted {
		impactIndexes = append(impactIndexes, index)
	}
	sort.Ints(impactIndexes)

	boundary := make(map[int]struct{})
	impactIDs := make([]string, 0, len(impactIndexes))
	for _, index := range impactIndexes {
		step := input.steps[index]
		impactIDs = append(impactIDs, step.StepID)
		strictlyAfter, err := frontierStrictlyDominates(correction.AcceptedFrontier, step.Frontier)
		if err != nil {
			return Result{}, err
		}
		if !strictlyAfter {
			return Result{}, ErrCorrectionNotAfterStep
		}
		for _, parentID := range step.ParentStepIDs {
			parentIndex := input.stepIndex[parentID]
			if _, invalidated := impacted[parentIndex]; !invalidated {
				boundary[parentIndex] = struct{}{}
			}
		}
	}

	boundaryIndexes := make([]int, 0, len(boundary))
	for index := range boundary {
		boundaryIndexes = append(boundaryIndexes, index)
	}
	sort.Ints(boundaryIndexes)
	boundaryIDs := make([]string, len(boundaryIndexes))
	for i, index := range boundaryIndexes {
		boundaryIDs[i] = input.steps[index].StepID
	}

	requalificationIndexes, err := topologicalOrderSubsetV1(input, impacted)
	if err != nil {
		return Result{}, err
	}
	requalificationOrder := make([]string, len(requalificationIndexes))
	for i, index := range requalificationIndexes {
		requalificationOrder[i] = input.steps[index].StepID
	}

	disposition := ImpactConeComputed
	if len(impactIDs) == 0 {
		disposition = NoDependentSteps
	}
	impactDigest := hashImpactResult(
		correctionDigest, g.graphDigest, correction.AcceptedFrontier,
		impactIDs, requalificationOrder, boundaryIDs,
	)
	return Result{
		Disposition:          disposition,
		CorrectionDigest:     correctionDigest,
		GraphDigest:          g.graphDigest,
		StepCount:            stepCount,
		ImpactStepIDs:        impactIDs,
		RequalificationOrder: requalificationOrder,
		BoundaryStepIDs:      boundaryIDs,
		ImpactDigest:         impactDigest,
	}, nil
}

// VerifyNoStaleActiveHeads checks active IDs against a reusable graph without
// materializing every step ID into the result.
func (g *ValidatedExecutionGraphV1) VerifyNoStaleActiveHeads(
	result Result,
	activeHeadStepIDs []string,
) error {
	if g == nil || result.GraphDigest != g.graphDigest || result.StepCount != len(g.input.steps) {
		return ErrMalformed
	}
	impact, err := normalizeUniqueIDs(result.ImpactStepIDs)
	if err != nil {
		return err
	}
	impacted := make(map[string]struct{}, len(impact))
	for _, id := range impact {
		if _, known := g.input.stepIndex[id]; !known {
			return ErrMalformed
		}
		impacted[id] = struct{}{}
	}
	active, err := normalizeUniqueIDs(activeHeadStepIDs)
	if err != nil {
		return err
	}
	for _, id := range active {
		if _, known := g.input.stepIndex[id]; !known {
			return ErrMalformed
		}
		if _, stale := impacted[id]; stale {
			return fmt.Errorf("%w: %s", ErrStaleActiveHead, id)
		}
	}
	return nil
}

type intMinHeap []int

func (h intMinHeap) Len() int           { return len(h) }
func (h intMinHeap) Less(i, j int) bool { return h[i] < h[j] }
func (h intMinHeap) Swap(i, j int)      { h[i], h[j] = h[j], h[i] }
func (h *intMinHeap) Push(value any)    { *h = append(*h, value.(int)) }
func (h *intMinHeap) Pop() any {
	old := *h
	last := old[len(old)-1]
	*h = old[:len(old)-1]
	return last
}

// topologicalOrderSubsetV1 computes a deterministic parent-before-child order
// only for impacted nodes; work scales with the affected subgraph, not all steps.
func topologicalOrderSubsetV1(
	input *normalizedInput,
	impacted map[int]struct{},
) ([]int, error) {
	indegree := make(map[int]int, len(impacted))
	ready := &intMinHeap{}
	heap.Init(ready)
	for index := range impacted {
		count := 0
		for _, parentID := range input.steps[index].ParentStepIDs {
			parentIndex := input.stepIndex[parentID]
			if _, parentImpacted := impacted[parentIndex]; parentImpacted {
				count++
			}
		}
		indegree[index] = count
		if count == 0 {
			heap.Push(ready, index)
		}
	}
	order := make([]int, 0, len(impacted))
	for ready.Len() > 0 {
		current := heap.Pop(ready).(int)
		order = append(order, current)
		for edge := input.childOffsets[current]; edge < input.childOffsets[current+1]; edge++ {
			child := input.childIndices[edge]
			if _, childImpacted := impacted[child]; !childImpacted {
				continue
			}
			indegree[child]--
			if indegree[child] == 0 {
				heap.Push(ready, child)
			}
		}
	}
	if len(order) != len(impacted) {
		return nil, ErrStepDependencyCycle
	}
	return order, nil
}

func validateCorrectionAgainstGraphV1(
	correction Correction,
	graph *ValidatedExecutionGraphV1,
) (Correction, error) {
	if len(correction.SupersededReceiptDigests) > MaxCorrectionSupersededReceipts ||
		len(correction.CausalDependencyDigests) > MaxCorrectionDependencyReceipts {
		return Correction{}, ErrMalformed
	}
	if validateFrontier(correction.AcceptedFrontier) != nil ||
		!validDigest(correction.ReceiptDigest) ||
		!validReference(correction.OwnerRef) ||
		correction.OwnerSequence == 0 {
		return Correction{}, ErrMalformed
	}
	// Own caller-provided slices before canonicalization: len<=1 normalization
	// intentionally avoids copies, but a validated query must not alias them.
	correction.SupersededReceiptDigests = append([]string(nil), correction.SupersededReceiptDigests...)
	correction.CausalDependencyDigests = append([]string(nil), correction.CausalDependencyDigests...)
	// Own caller-provided slices before any normalization or digesting.
	correction.SupersededReceiptDigests = append([]string(nil), correction.SupersededReceiptDigests...)
	correction.CausalDependencyDigests = append([]string(nil), correction.CausalDependencyDigests...)
	input := &graph.input
	if !frontiersCompatible(correction.AcceptedFrontier, input.context.AcceptedFrontier) {
		return Correction{}, ErrFrontierIncomparable
	}
	graphCoversCorrection, err := frontierDominates(input.context.AcceptedFrontier, correction.AcceptedFrontier)
	if err != nil || !graphCoversCorrection {
		return Correction{}, ErrFrontierNotCovered
	}
	correctionReceipt, ok := input.receipts[correction.ReceiptDigest]
	if !ok || correctionReceipt.OwnerRef != correction.OwnerRef ||
		correctionReceipt.OwnerSequence != correction.OwnerSequence {
		return Correction{}, ErrMalformed
	}
	if !frontierCoversReceipt(correction.AcceptedFrontier, correctionReceipt) {
		return Correction{}, ErrFrontierNotCovered
	}

	superseded, err := normalizeUniqueDigests(correction.SupersededReceiptDigests)
	if err != nil || len(superseded) == 0 || len(superseded) > MaxCorrectionSupersededReceipts {
		return Correction{}, ErrMalformed
	}
	dependencies, err := normalizeUniqueDigests(correction.CausalDependencyDigests)
	if err != nil || len(dependencies) > MaxCorrectionDependencyReceipts {
		return Correction{}, ErrMalformed
	}
	for _, digest := range dependencies {
		record, exists := input.receipts[digest]
		if !exists {
			return Correction{}, ErrMissingSupersededReceipt
		}
		if !frontierCoversReceipt(correction.AcceptedFrontier, record) {
			return Correction{}, ErrFrontierNotCovered
		}
	}
	for _, digest := range superseded {
		record := input.receipts[digest]
		if !containsDigest(dependencies, digest) {
			return Correction{}, ErrCorrectionNotCausal
		}
		if record.OwnerRef == correction.OwnerRef && correction.OwnerSequence <= record.OwnerSequence {
			return Correction{}, ErrCorrectionSequence
		}
	}
	correction.SupersededReceiptDigests = superseded
	correction.CausalDependencyDigests = dependencies
	return correction, nil
}

// VerifyClaimedImpact independently recomputes the impact cone and rejects
// missing, extra, duplicated or non-canonical claimed step identities.
func VerifyClaimedImpact(
	correction Correction,
	receipts []ReceiptRecord,
	steps []ExecutionStep,
	claimedImpactStepIDs []string,
) (Result, error) {
	result, err := ComputeImpactCone(correction, receipts, steps)
	if err != nil {
		return Result{}, err
	}
	claimed, err := normalizeUniqueIDs(claimedImpactStepIDs)
	if err != nil {
		return Result{}, err
	}
	if !equalStrings(result.ImpactStepIDs, claimed) {
		return Result{}, ErrImpactSetMismatch
	}
	return result, nil
}

// VerifyNoStaleActiveHeads ensures no currently advertised active state/proof
// head is inside the recomputed invalidation cone. Historical nodes remain in
// the immutable DAG; callers must move the active head to a requalified branch.
func VerifyNoStaleActiveHeads(result Result, activeHeadStepIDs []string) error {
	all, err := normalizeUniqueIDs(result.StepIDs)
	if err != nil {
		return err
	}
	known := make(map[string]struct{}, len(all))
	for _, id := range all {
		known[id] = struct{}{}
	}
	impact, err := normalizeUniqueIDs(result.ImpactStepIDs)
	if err != nil {
		return err
	}
	impacted := make(map[string]struct{}, len(impact))
	for _, id := range impact {
		impacted[id] = struct{}{}
	}
	active, err := normalizeUniqueIDs(activeHeadStepIDs)
	if err != nil {
		return err
	}
	for _, id := range active {
		if _, exists := known[id]; !exists {
			return ErrMalformed
		}
		if _, stale := impacted[id]; stale {
			return fmt.Errorf("%w: %s", ErrStaleActiveHead, id)
		}
	}
	return nil
}

func validateExecutionGraphV1(
	context GraphAdmissionContextV1,
	receipts []ReceiptRecord,
	steps []ExecutionStep,
) (normalizedInput, error) {
	if len(receipts) > MaxReceiptInventoryRecords || len(steps) > MaxExecutionSteps {
		return normalizedInput{}, ErrMalformed
	}
	if err := validateGraphAdmissionContextV1(context); err != nil {
		return normalizedInput{}, err
	}
	input := normalizedInput{
		context:          context,
		receipts:         make(map[string]ReceiptRecord, len(receipts)),
		receiptOrder:     make([]string, 0, len(receipts)),
		steps:            make([]ExecutionStep, 0, len(steps)),
	}
	for _, receipt := range receipts {
		if !validDigest(receipt.Digest) {
			return input, ErrDigestMalformed
		}
		if !validReference(receipt.OwnerRef) || receipt.OwnerSequence == 0 {
			return input, ErrMalformed
		}
		ownerBinding, exists := graphOwnerBindingV1(context, receipt.OwnerRef)
		if !exists || receipt.OwnerSequence > ownerBinding.SequenceCut ||
			sequenceIsInGapV1(ownerBinding.Gaps, receipt.OwnerSequence) {
			return input, ErrFrontierNotCovered
		}
		if _, exists := input.receipts[receipt.Digest]; exists {
			return input, ErrDuplicateReference
		}
		input.receipts[receipt.Digest] = receipt
		input.receiptOrder = append(input.receiptOrder, receipt.Digest)
	}
	sort.Strings(input.receiptOrder)

	totalConsumedReferences := 0
	totalFrontierCoordinates := 0
	for _, step := range steps {
		if len(step.ConsumedReceiptDigests) > MaxStepConsumedReceipts ||
			len(step.ParentStepIDs) > MaxStepParents ||
			len(step.ParentStepBindings) > MaxStepParents {
			return input, ErrMalformed
		}
		totalConsumedReferences += len(step.ConsumedReceiptDigests)
		totalFrontierCoordinates += len(step.Frontier.Cuts)
		if totalConsumedReferences > MaxTotalConsumedReceiptReferences ||
			totalFrontierCoordinates > MaxTotalFrontierCoordinates {
			return input, ErrMalformed
		}
		if !validReference(step.StepID) {
			return input, ErrMalformed
		}
		if err := validateFrontier(step.Frontier); err != nil {
			return input, err
		}
		for _, digest := range []string{
			step.InputStateDigest, step.OutputStateDigest,
			step.InputProofDigest, step.OutputProofDigest,
			step.ReceiptPrefixDigest, step.ConsumedReceiptSetDigest,
			step.ProgramDigest, step.PolicyDigest, step.QueryPlanDigest,
		} {
			if !validDigest(digest) {
				return input, ErrDigestMalformed
			}
		}
		consumed, err := normalizeUniqueDigests(step.ConsumedReceiptDigests)
		if err != nil {
			return input, err
		}
		if len(consumed) > MaxStepConsumedReceipts || len(step.ParentStepIDs) > MaxStepParents {
			return input, ErrMalformed
		}
		for _, digest := range consumed {
			receipt, exists := input.receipts[digest]
			if !exists {
				return input, ErrMissingSupersededReceipt
			}
			if !frontierCoversReceipt(step.Frontier, receipt) {
				return input, ErrFrontierNotCovered
			}
		}
		parents, err := normalizeUniqueIDs(step.ParentStepIDs)
		if err != nil {
			return input, err
		}
		bindings := step.ParentStepBindings
		if len(bindings) != len(parents) {
			return input, ErrParentOutputMismatch
		}
		for i, binding := range bindings {
			if binding.ParentStepID == "" ||
				(i > 0 && bindings[i-1].ParentStepID >= binding.ParentStepID) ||
				!validDigest(binding.OutputStateDigest) ||
				!validDigest(binding.OutputProofDigest) ||
				binding.ParentStepID != parents[i] {
				return input, ErrParentOutputMismatch
			}
		}
		step.ConsumedReceiptDigests = consumed
		if step.ConsumedReceiptSetDigest != consumedReceiptSetDigestV1(consumed) {
			return input, ErrConsumedReceiptSetMismatch
		}
		step.ParentStepIDs = parents
		input.steps = append(input.steps, step)
	}

	sort.Slice(input.steps, func(i, j int) bool {
		return input.steps[i].StepID < input.steps[j].StepID
	})
	input.stepIndex = make(map[string]int, len(input.steps))
	for i, step := range input.steps {
		if i > 0 && input.steps[i-1].StepID == step.StepID {
			return input, ErrDuplicateReference
		}
		input.stepIndex[step.StepID] = i
		if !frontiersCompatible(context.AcceptedFrontier, step.Frontier) {
			return input, ErrFrontierIncomparable
		}
		covered, err := frontierDominates(context.AcceptedFrontier, step.Frontier)
		if err != nil || !covered {
			return input, ErrFrontierNotCovered
		}
	}

	stepCount := len(input.steps)
	childCounts := make([]int, stepCount)
	edgeCount := 0
	for _, step := range input.steps {
		for _, parentID := range step.ParentStepIDs {
			parentIndex, exists := input.stepIndex[parentID]
			if !exists {
				return input, ErrStepDependencyMissing
			}
			parent := input.steps[parentIndex]
			dominates, err := frontierDominates(step.Frontier, parent.Frontier)
			if err != nil {
				return input, err
			}
			if !dominates {
				return input, ErrFrontierNotCovered
			}
			bindingIndex := sort.Search(len(step.ParentStepBindings), func(i int) bool {
				return step.ParentStepBindings[i].ParentStepID >= parentID
			})
			if bindingIndex >= len(step.ParentStepBindings) ||
				step.ParentStepBindings[bindingIndex].ParentStepID != parentID ||
				step.ParentStepBindings[bindingIndex].OutputStateDigest != parent.OutputStateDigest ||
				step.ParentStepBindings[bindingIndex].OutputProofDigest != parent.OutputProofDigest {
				return input, ErrParentOutputMismatch
			}
			edgeCount++
			if edgeCount > MaxTotalExecutionEdges {
				return input, ErrMalformed
			}
			childCounts[parentIndex]++
		}
	}

	for _, step := range input.steps {
		if len(step.ParentStepBindings) == 0 {
			continue
		}
		expectedState := parentOutputSetDigestV1("MYCELIX-STEP-PARENT-STATE-SET-V1\x00", step.ParentStepBindings, true)
		expectedProof := parentOutputSetDigestV1("MYCELIX-STEP-PARENT-PROOF-SET-V1\x00", step.ParentStepBindings, false)
		if step.InputStateDigest != expectedState || step.InputProofDigest != expectedProof {
			return input, ErrParentOutputMismatch
		}
	}

	input.childOffsets = make([]int, stepCount+1)
	for i, count := range childCounts {
		input.childOffsets[i+1] = input.childOffsets[i] + count
	}
	input.childIndices = make([]int, edgeCount)
	cursor := append([]int(nil), input.childOffsets[:stepCount]...)
	for childIndex, step := range input.steps {
		for _, parentID := range step.ParentStepIDs {
			parentIndex := input.stepIndex[parentID]
			input.childIndices[cursor[parentIndex]] = childIndex
			cursor[parentIndex]++
		}
	}

	order, err := topologicalOrder(input.steps, input.childOffsets, input.childIndices)
	if err != nil {
		return input, err
	}
	input.order = order

	input.receiptConsumers = make(map[string][]int)
	for stepIndex, step := range input.steps {
		for _, digest := range step.ConsumedReceiptDigests {
			input.receiptConsumers[digest] = append(input.receiptConsumers[digest], stepIndex)
		}
	}
	return input, nil
}

func topologicalOrder(steps []ExecutionStep, childOffsets, childIndices []int) ([]int, error) {
	indegree := make([]int, len(steps))
	ready := make([]int, 0, len(steps))
	for i, step := range steps {
		indegree[i] = len(step.ParentStepIDs)
		if indegree[i] == 0 {
			ready = append(ready, i)
		}
	}
	order := make([]int, 0, len(steps))
	for next := 0; next < len(ready); next++ {
		current := ready[next]
		order = append(order, current)
		for edge := childOffsets[current]; edge < childOffsets[current+1]; edge++ {
			child := childIndices[edge]
			indegree[child]--
			if indegree[child] == 0 {
				ready = append(ready, child)
			}
		}
	}
	if len(order) != len(steps) {
		return nil, ErrStepDependencyCycle
	}
	return order, nil
}

func validateFrontier(frontier Frontier) error {
	if !validReference(frontier.UniverseRef) || !validReference(frontier.RegistryEpochRef) ||
		len(frontier.Cuts) == 0 || len(frontier.Cuts) > MaxFrontierOwners {
		return ErrMalformed
	}
	for i, cut := range frontier.Cuts {
		if !validReference(cut.OwnerRef) {
			return ErrMalformed
		}
		if i > 0 && frontier.Cuts[i-1].OwnerRef >= cut.OwnerRef {
			return ErrMalformed
		}
	}
	return nil
}

func frontiersCompatible(a, b Frontier) bool {
	if validateFrontier(a) != nil || validateFrontier(b) != nil ||
		a.UniverseRef != b.UniverseRef ||
		a.RegistryEpochRef != b.RegistryEpochRef ||
		len(a.Cuts) != len(b.Cuts) {
		return false
	}
	for i := range a.Cuts {
		if a.Cuts[i].OwnerRef != b.Cuts[i].OwnerRef {
			return false
		}
	}
	return true
}

func frontierDominates(later, earlier Frontier) (bool, error) {
	if err := validateFrontier(later); err != nil {
		return false, err
	}
	if err := validateFrontier(earlier); err != nil {
		return false, err
	}
	if later.UniverseRef != earlier.UniverseRef ||
		later.RegistryEpochRef != earlier.RegistryEpochRef ||
		len(later.Cuts) != len(earlier.Cuts) {
		return false, ErrFrontierIncomparable
	}
	for i := range later.Cuts {
		if later.Cuts[i].OwnerRef != earlier.Cuts[i].OwnerRef ||
			later.Cuts[i].Sequence < earlier.Cuts[i].Sequence {
			return false, nil
		}
	}
	return true, nil
}

func frontierStrictlyDominates(later, earlier Frontier) (bool, error) {
	dominates, err := frontierDominates(later, earlier)
	if err != nil || !dominates {
		return false, err
	}
	for i := range later.Cuts {
		if later.Cuts[i].Sequence > earlier.Cuts[i].Sequence {
			return true, nil
		}
	}
	return false, nil
}

func frontierCoversReceipt(frontier Frontier, receipt ReceiptRecord) bool {
	if validateFrontier(frontier) != nil {
		return false
	}
	index := sort.Search(len(frontier.Cuts), func(i int) bool {
		return frontier.Cuts[i].OwnerRef >= receipt.OwnerRef
	})
	return index < len(frontier.Cuts) &&
		frontier.Cuts[index].OwnerRef == receipt.OwnerRef &&
		frontier.Cuts[index].Sequence >= receipt.OwnerSequence
}

func hashCorrection(correction Correction) [32]byte {
	b := sha256.New()
	_, _ = io.WriteString(b, "MYCELIX-TEMPORAL-CORRECTION-CONE-V1\x00")
	writeString(b, correction.ReceiptDigest)
	writeString(b, correction.OwnerRef)
	writeUint64(b, correction.OwnerSequence)
	writeFrontier(b, correction.AcceptedFrontier)
	writeUint32(b, uint32(len(correction.SupersededReceiptDigests)))
	for _, digest := range correction.SupersededReceiptDigests {
		writeString(b, digest)
	}
	writeUint32(b, uint32(len(correction.CausalDependencyDigests)))
	for _, digest := range correction.CausalDependencyDigests {
		writeString(b, digest)
	}
	return hashSum(b)
}

func cloneGraphAdmissionContextV1(context GraphAdmissionContextV1) GraphAdmissionContextV1 {
	context.AcceptedFrontier.Cuts = append([]OwnerCut(nil), context.AcceptedFrontier.Cuts...)
	context.Owners = append([]OwnerHistoryBindingV1(nil), context.Owners...)
	for i := range context.Owners {
		context.Owners[i].Gaps = append([]OwnerGapRangeV1(nil), context.Owners[i].Gaps...)
	}
	return context
}

func validateGraphAdmissionContextV1(context GraphAdmissionContextV1) error {
	if !validReference(context.VerifierRef) ||
		!validReference(context.PolicyEpochRef) ||
		!validDigest(context.FrontierDigest) ||
		validateFrontier(context.AcceptedFrontier) != nil ||
		len(context.Owners) != len(context.AcceptedFrontier.Cuts) {
		return ErrMalformed
	}
	if len(context.Owners) > MaxFrontierOwners {
		return ErrMalformed
	}
	totalGaps := 0
	for i, owner := range context.Owners {
		if !validReference(owner.OwnerRef) ||
			!validReference(owner.OwnerHistoryRef) ||
			!validDigest(owner.OwnerLogRootDigest) ||
			owner.SequenceCut == 0 ||
			owner.TreeSize > owner.SequenceCut ||
			len(owner.Gaps) > MaxStepConsumedReceipts {
			return ErrMalformed
		}
		if context.AcceptedFrontier.Cuts[i].OwnerRef != owner.OwnerRef ||
			context.AcceptedFrontier.Cuts[i].Sequence != owner.SequenceCut ||
			(i > 0 && context.Owners[i-1].OwnerRef >= owner.OwnerRef) {
			return ErrFrontierIncomparable
		}
		var missing uint64
		var previousLast uint64
		for gapIndex, gap := range owner.Gaps {
			if gap.First == 0 || gap.Last < gap.First || gap.Last > owner.SequenceCut ||
				(gapIndex > 0 && (gap.First <= previousLast || gap.First == previousLast+1)) {
				return ErrMalformed
			}
			width := gap.Last - gap.First + 1
			if ^uint64(0)-missing < width {
				return ErrMalformed
			}
			missing += width
			previousLast = gap.Last
		}
		if owner.TreeSize+missing != owner.SequenceCut {
			return ErrMalformed
		}
		totalGaps += len(owner.Gaps)
		if totalGaps > MaxCorrectionDependencyReceipts {
			return ErrMalformed
		}
	}
	return nil
}

func graphOwnerBindingV1(context GraphAdmissionContextV1, ownerRef string) (OwnerHistoryBindingV1, bool) {
	index := sort.Search(len(context.Owners), func(i int) bool {
		return context.Owners[i].OwnerRef >= ownerRef
	})
	if index >= len(context.Owners) || context.Owners[index].OwnerRef != ownerRef {
		return OwnerHistoryBindingV1{}, false
	}
	return context.Owners[index], true
}

func sequenceIsInGapV1(gaps []OwnerGapRangeV1, sequence uint64) bool {
	index := sort.Search(len(gaps), func(i int) bool {
		return gaps[i].Last >= sequence
	})
	return index < len(gaps) && gaps[index].First <= sequence
}

func writeGraphAdmissionContextV1(dst io.Writer, context GraphAdmissionContextV1) {
	writeString(dst, context.VerifierRef)
	writeString(dst, context.PolicyEpochRef)
	writeString(dst, context.FrontierDigest)
	writeFrontier(dst, context.AcceptedFrontier)
	writeUint32(dst, uint32(len(context.Owners)))
	for _, owner := range context.Owners {
		writeString(dst, owner.OwnerRef)
		writeString(dst, owner.OwnerHistoryRef)
		writeUint64(dst, owner.SequenceCut)
		writeUint64(dst, owner.TreeSize)
		writeString(dst, owner.OwnerLogRootDigest)
		writeUint32(dst, uint32(len(owner.Gaps)))
		for _, gap := range owner.Gaps {
			writeUint64(dst, gap.First)
			writeUint64(dst, gap.Last)
		}
	}
}

func hashExecutionGraphV1(
	context GraphAdmissionContextV1,
	steps []ExecutionStep,
	receiptOrder []string,
	receipts map[string]ReceiptRecord,
) [32]byte {
	digest := sha256.New()
	_, _ = io.WriteString(digest, "MYCELIX-VALIDATED-EXECUTION-GRAPH-V1\x00")
	writeGraphAdmissionContextV1(digest, context)
	writeUint32(digest, uint32(len(steps)))
	for _, step := range steps {
		writeExecutionStep(digest, step)
	}
	writeUint32(digest, uint32(len(receiptOrder)))
	for _, receiptDigest := range receiptOrder {
		receipt := receipts[receiptDigest]
		writeString(digest, receipt.Digest)
		writeString(digest, receipt.OwnerRef)
		writeUint64(digest, receipt.OwnerSequence)
	}
	return hashSum(digest)
}

func hashImpactResult(
	correctionDigest [32]byte,
	graphDigest [32]byte,
	frontier Frontier,
	impact []string,
	requalificationOrder []string,
	boundary []string,
) [32]byte {
	digest := sha256.New()
	_, _ = io.WriteString(digest, "MYCELIX-TEMPORAL-IMPACT-RESULT-V2\x00")
	_, _ = digest.Write(correctionDigest[:])
	_, _ = digest.Write(graphDigest[:])
	writeFrontier(digest, frontier)
	writeUint32(digest, uint32(len(impact)))
	for _, id := range impact {
		writeString(digest, id)
	}
	writeUint32(digest, uint32(len(requalificationOrder)))
	for _, id := range requalificationOrder {
		writeString(digest, id)
	}
	writeUint32(digest, uint32(len(boundary)))
	for _, id := range boundary {
		writeString(digest, id)
	}
	return hashSum(digest)
}

const emptyConsumedReceiptSetDigestV1 = "sha256:b8838ff94a30c04128a6184261bf3ad631f251eabcb39e0ed9ed663c9a0ec377"

func consumedReceiptSetDigestV1(digests []string) string {
	if len(digests) == 0 {
		return emptyConsumedReceiptSetDigestV1
	}
	var canonical []string
	if len(digests) == 1 {
		canonical = digests
	} else {
		canonical = append([]string(nil), digests...)
		sort.Strings(canonical)
	}
	digest := sha256.New()
	_, _ = io.WriteString(digest, "MYCELIX-STEP-CONSUMED-RECEIPTS-V1\x00")
	writeUint32(digest, uint32(len(canonical)))
	for _, receiptDigest := range canonical {
		writeString(digest, receiptDigest)
	}
	return formatSHA256DigestV1(hashSum(digest))
}

func parentOutputSetDigestV1(domain string, bindings []ParentStepBinding, state bool) string {
	digest := sha256.New()
	_, _ = io.WriteString(digest, domain)
	writeUint32(digest, uint32(len(bindings)))
	for _, binding := range bindings {
		writeString(digest, binding.ParentStepID)
		if state {
			writeString(digest, binding.OutputStateDigest)
		} else {
			writeString(digest, binding.OutputProofDigest)
		}
	}
	return formatSHA256DigestV1(hashSum(digest))
}

func formatSHA256DigestV1(digest [32]byte) string {
	var encoded [len("sha256:") + 64]byte
	copy(encoded[:], "sha256:")
	const hexDigits = "0123456789abcdef"
	for i, value := range digest {
		encoded[len("sha256:")+2*i] = hexDigits[value>>4]
		encoded[len("sha256:")+2*i+1] = hexDigits[value&0x0f]
	}
	return string(encoded[:])
}

func writeExecutionStep(b io.Writer, step ExecutionStep) {
	writeString(b, step.StepID)
	writeFrontier(b, step.Frontier)
	writeString(b, step.InputStateDigest)
	writeString(b, step.OutputStateDigest)
	writeString(b, step.InputProofDigest)
	writeString(b, step.OutputProofDigest)
	writeString(b, step.ReceiptPrefixDigest)
	writeString(b, step.ConsumedReceiptSetDigest)
	writeString(b, step.ProgramDigest)
	writeString(b, step.PolicyDigest)
	writeString(b, step.QueryPlanDigest)
	writeUint32(b, uint32(len(step.ConsumedReceiptDigests)))
	for _, digest := range step.ConsumedReceiptDigests {
		writeString(b, digest)
	}
	writeUint32(b, uint32(len(step.ParentStepIDs)))
	for _, parentID := range step.ParentStepIDs {
		writeString(b, parentID)
	}
	writeUint32(b, uint32(len(step.ParentStepBindings)))
	for _, binding := range step.ParentStepBindings {
		writeString(b, binding.ParentStepID)
		writeString(b, binding.OutputStateDigest)
		writeString(b, binding.OutputProofDigest)
	}
}

func writeFrontier(b io.Writer, frontier Frontier) {
	writeString(b, frontier.UniverseRef)
	writeString(b, frontier.RegistryEpochRef)
	writeUint32(b, uint32(len(frontier.Cuts)))
	for _, cut := range frontier.Cuts {
		writeString(b, cut.OwnerRef)
		writeUint64(b, cut.Sequence)
	}
}

func writeString(b io.Writer, value string) {
	writeUint32(b, uint32(len(value)))
	_, _ = io.WriteString(b, value)
}

func writeUint32(b io.Writer, value uint32) {
	var out [4]byte
	binary.BigEndian.PutUint32(out[:], value)
	_, _ = b.Write(out[:])
}

func writeUint64(b io.Writer, value uint64) {
	var out [8]byte
	binary.BigEndian.PutUint64(out[:], value)
	_, _ = b.Write(out[:])
}

func validDigest(value string) bool {
	if len(value) != len("sha256:")+64 || value[:7] != "sha256:" {
		return false
	}
	for i := 7; i < len(value); i++ {
		ch := value[i]
		if !((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f')) {
			return false
		}
	}
	return true
}

func validReference(value string) bool {
	return value != "" &&
		len(value) <= MaxReferenceBytes &&
		strings.TrimSpace(value) != "" &&
		utf8.ValidString(value)
}

func hashSum(digest interface{ Sum([]byte) []byte }) [32]byte {
	var result [32]byte
	// The 32-byte result fits in result's backing array; this avoids Sum(nil)'s
	// temporary allocation on the hot per-step commitment path.
	digest.Sum(result[:0])
	return result
}

func normalizeUniqueDigests(values []string) ([]string, error) {
	if len(values) > MaxCorrectionDependencyReceipts {
		return nil, ErrMalformed
	}
	if len(values) <= 1 {
		for _, value := range values {
			if !validDigest(value) {
				return nil, ErrDigestMalformed
			}
		}
		return values, nil
	}
	out := append([]string(nil), values...)
	for _, value := range out {
		if !validDigest(value) {
			return nil, ErrDigestMalformed
		}
	}
	sort.Strings(out)
	for i := 1; i < len(out); i++ {
		if out[i] == out[i-1] {
			return nil, ErrDuplicateReference
		}
	}
	return out, nil
}

func normalizeUniqueIDs(values []string) ([]string, error) {
	if len(values) > MaxExecutionSteps {
		return nil, ErrMalformed
	}
	if len(values) <= 1 {
		for _, value := range values {
			if !validReference(value) {
				return nil, ErrMalformed
			}
		}
		return values, nil
	}
	out := append([]string(nil), values...)
	for _, value := range out {
		if !validReference(value) {
			return nil, ErrMalformed
		}
	}
	sort.Strings(out)
	for i := 1; i < len(out); i++ {
		if out[i] == out[i-1] {
			return nil, ErrDuplicateReference
		}
	}
	return out, nil
}

func containsDigest(values []string, digest string) bool {
	index := sort.SearchStrings(values, digest)
	return index < len(values) && values[index] == digest
}

func sortedKeys(values map[string]struct{}) []string {
	out := make([]string, 0, len(values))
	for key := range values {
		out = append(out, key)
	}
	sort.Strings(out)
	return out
}

func equalStrings(a, b []string) bool {
	if len(a) != len(b) {
		return false
	}
	for i := range a {
		if a[i] != b[i] {
			return false
		}
	}
	return true
}
