package correctioncone

import (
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
	MaxCorrectionSupersededReceipts = 10_000
	MaxCorrectionDependencyReceipts = 100_000
	MaxReceiptInventoryRecords      = 1_000_000
	MaxExecutionSteps                   = 100_000
	MaxStepParents                      = 1_000
	MaxStepConsumedReceipts             = 100_000
	MaxTotalExecutionEdges              = 2_000_000
	MaxTotalConsumedReceiptReferences   = 5_000_000
	MaxFrontierOwners                   = 100_000
	MaxTotalFrontierCoordinates         = 2_000_000
	MaxReferenceBytes               = 1_024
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
	receipts     map[string]ReceiptRecord
	receiptOrder []string
	steps        []ExecutionStep
	stepIndex    map[string]int
	childOffsets []int
	childIndices []int
	order        []int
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
	if len(receipts) > MaxReceiptInventoryRecords || len(steps) > MaxExecutionSteps ||
		len(correction.SupersededReceiptDigests) > MaxCorrectionSupersededReceipts ||
		len(correction.CausalDependencyDigests) > MaxCorrectionDependencyReceipts {
		return Result{}, ErrMalformed
	}
	superseded, err := normalizeUniqueDigests(correction.SupersededReceiptDigests)
	if err != nil || len(superseded) == 0 {
		return Result{}, ErrMalformed
	}
	dependencies, err := normalizeUniqueDigests(correction.CausalDependencyDigests)
	if err != nil {
		return Result{}, err
	}
	correction.SupersededReceiptDigests = superseded
	correction.CausalDependencyDigests = dependencies

	input, err := validateInput(correction, receipts, steps)
	if err != nil {
		return Result{}, err
	}

	stepCount := len(input.steps)
	correctionDigest := hashCorrection(correction)

	// Use flat boolean/adjacency arrays for the hot path. Step IDs are sorted
	// once during validation, so emitted sets and digest order stay canonical.
	direct := make([]bool, stepCount)
	for i, step := range input.steps {
		for _, digest := range step.ConsumedReceiptDigests {
			if containsDigest(correction.SupersededReceiptDigests, digest) {
				direct[i] = true
				break
			}
		}
	}

	impacted := make([]bool, stepCount)
	queue := make([]int, 0, stepCount)
	for i, isDirect := range direct {
		if isDirect {
			impacted[i] = true
			queue = append(queue, i)
		}
	}
	for head := 0; head < len(queue); head++ {
		current := queue[head]
		for edge := input.childOffsets[current]; edge < input.childOffsets[current+1]; edge++ {
			child := input.childIndices[edge]
			if impacted[child] {
				continue
			}
			impacted[child] = true
			queue = append(queue, child)
		}
	}

	allStepIDs := make([]string, 0, stepCount)
	impactIDs := make([]string, 0, stepCount)
	boundary := make([]bool, stepCount)
	for i, step := range input.steps {
		allStepIDs = append(allStepIDs, step.StepID)
		if !impacted[i] {
			continue
		}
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
			if !impacted[parentIndex] {
				boundary[parentIndex] = true
			}
		}
	}

	boundaryIDs := make([]string, 0)
	for i, isBoundary := range boundary {
		if isBoundary {
			boundaryIDs = append(boundaryIDs, input.steps[i].StepID)
		}
	}

	requalificationOrder := make([]string, 0, len(impactIDs))
	for _, stepIndex := range input.order {
		if impacted[stepIndex] {
			requalificationOrder = append(requalificationOrder, input.steps[stepIndex].StepID)
		}
	}

	disposition := ImpactConeComputed
	if len(impactIDs) == 0 {
		disposition = NoDependentSteps
	}
	impactDigest := hashImpactResult(
		correctionDigest, correction.AcceptedFrontier, impactIDs, requalificationOrder,
		boundaryIDs, input.steps, input.receiptOrder, input.receipts,
	)
	return Result{
		Disposition:          disposition,
		CorrectionDigest:     correctionDigest,
		StepIDs:              allStepIDs,
		ImpactStepIDs:        impactIDs,
		RequalificationOrder: requalificationOrder,
		BoundaryStepIDs:      boundaryIDs,
		ImpactDigest:         impactDigest,
	}, nil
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

func validateInput(
	correction Correction,
	receipts []ReceiptRecord,
	steps []ExecutionStep,
) (normalizedInput, error) {
	if len(receipts) > MaxReceiptInventoryRecords || len(steps) > MaxExecutionSteps ||
		len(correction.SupersededReceiptDigests) > MaxCorrectionSupersededReceipts ||
		len(correction.CausalDependencyDigests) > MaxCorrectionDependencyReceipts {
		return normalizedInput{}, ErrMalformed
	}
	input := normalizedInput{
		receipts:     make(map[string]ReceiptRecord, len(receipts)),
		receiptOrder: make([]string, 0, len(receipts)),
		steps:        make([]ExecutionStep, 0, len(steps)),
	}
	if err := validateFrontier(correction.AcceptedFrontier); err != nil {
		return input, err
	}
	if !validDigest(correction.ReceiptDigest) || !validReference(correction.OwnerRef) || correction.OwnerSequence == 0 {
		return input, ErrMalformed
	}
	for _, receipt := range receipts {
		if !validDigest(receipt.Digest) {
			return input, ErrDigestMalformed
		}
		if !validReference(receipt.OwnerRef) || receipt.OwnerSequence == 0 {
			return input, ErrMalformed
		}
		if _, exists := input.receipts[receipt.Digest]; exists {
			return input, ErrDuplicateReference
		}
		input.receipts[receipt.Digest] = receipt
		input.receiptOrder = append(input.receiptOrder, receipt.Digest)
	}
	sort.Strings(input.receiptOrder)

	correctionReceipt, ok := input.receipts[correction.ReceiptDigest]
	if !ok || correctionReceipt.OwnerRef != correction.OwnerRef ||
		correctionReceipt.OwnerSequence != correction.OwnerSequence {
		return input, ErrMalformed
	}
	if !frontierCoversReceipt(correction.AcceptedFrontier, correctionReceipt) {
		return input, ErrFrontierNotCovered
	}

	superseded, err := normalizeUniqueDigests(correction.SupersededReceiptDigests)
	if err != nil || len(superseded) == 0 || len(superseded) > MaxCorrectionSupersededReceipts {
		return input, ErrMalformed
	}
	dependencies, err := normalizeUniqueDigests(correction.CausalDependencyDigests)
	if err != nil || len(dependencies) > MaxCorrectionDependencyReceipts {
		return input, ErrMalformed
	}
	for _, digest := range dependencies {
		record, exists := input.receipts[digest]
		if !exists {
			return input, ErrMissingSupersededReceipt
		}
		if !frontierCoversReceipt(correction.AcceptedFrontier, record) {
			return input, ErrFrontierNotCovered
		}
	}
	for _, digest := range superseded {
		record := input.receipts[digest]
		if !containsDigest(dependencies, digest) {
			return input, ErrCorrectionNotCausal
		}
		if record.OwnerRef == correction.OwnerRef && correction.OwnerSequence <= record.OwnerSequence {
			return input, ErrCorrectionSequence
		}
	}

	totalConsumedReferences := 0
	totalFrontierCoordinates := len(correction.AcceptedFrontier.Cuts)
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

	// Canonicalize once, then use dense integer indices for graph operations.
	sort.Slice(input.steps, func(i, j int) bool {
		return input.steps[i].StepID < input.steps[j].StepID
	})
	input.stepIndex = make(map[string]int, len(input.steps))
	for i, step := range input.steps {
		if i > 0 && input.steps[i-1].StepID == step.StepID {
			return input, ErrDuplicateReference
		}
		input.stepIndex[step.StepID] = i
		if !frontiersCompatible(correction.AcceptedFrontier, step.Frontier) {
			return input, ErrFrontierIncomparable
		}
	}

	stepCount := len(input.steps)
	childCounts := make([]int, stepCount)
	edgeCount := 0
	for childIndex, step := range input.steps {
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

	// CSR (compressed sparse row) adjacency avoids one map entry and one
	// child slice allocation per execution step.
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

	input.order, err = topologicalOrder(input.steps, input.childOffsets, input.childIndices)
	if err != nil {
		return input, err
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

func hashImpactResult(
	correctionDigest [32]byte,
	frontier Frontier,
	impact []string,
	requalificationOrder []string,
	boundary []string,
	steps []ExecutionStep,
	receiptOrder []string,
	receipts map[string]ReceiptRecord,
) [32]byte {
	b := sha256.New()
	_, _ = io.WriteString(b, "MYCELIX-TEMPORAL-IMPACT-RESULT-V1\x00")
	_, _ = b.Write(correctionDigest[:])
	writeFrontier(b, frontier)
	writeUint32(b, uint32(len(steps)))
	for _, step := range steps {
		writeExecutionStep(b, step)
	}
	// Commit the complete supplied receipt inventory, not just the receipts
	// directly referenced by the correction or steps. The upstream log layer
	// must still authenticate that this supplied inventory is complete.
	writeUint32(b, uint32(len(receiptOrder)))
	for _, digest := range receiptOrder {
		receipt := receipts[digest]
		writeString(b, receipt.Digest)
		writeString(b, receipt.OwnerRef)
		writeUint64(b, receipt.OwnerSequence)
	}
	writeUint32(b, uint32(len(impact)))
	for _, id := range impact {
		writeString(b, id)
	}
	writeUint32(b, uint32(len(requalificationOrder)))
	for _, id := range requalificationOrder {
		writeString(b, id)
	}
	writeUint32(b, uint32(len(boundary)))
	for _, id := range boundary {
		writeString(b, id)
	}
	return hashSum(b)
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
