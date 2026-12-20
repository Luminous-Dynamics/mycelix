# Temporal correction impact cone V1

Status: reference protocol implemented in
`tools/economic/temporal-correction-cone/reference/go`. Exact-head
qualification remains the required gate. The inputs are expected to have been
authenticated by upstream receipt-log and checkpoint owners.

## Objective

When a previously accepted receipt is corrected or superseded, determine
which execution/proof steps must be requalified and where recomputation may
safely resume. Preserve historical nodes; do not erase or rewrite history.

The result is the exact transitive descendant closure of all steps that consumed
a superseded receipt, plus the unaffected parent boundary of that closure.

## Coordinates and evidence

- Owner sequence values are local coordinates. A frontier is a vector of
  sorted owner cuts, paired with an exact owner-universe reference and registry
  epoch. A scalar global sequence or wall-clock order is never substituted.
- A correction binds its own receipt digest, owner and sequence, accepted
  frontier, superseded receipt digests, and explicit causal dependency digests.
- Every superseded receipt must exist in the supplied receipt inventory, be
  covered by the correction frontier, and be present in the correction's
  causal-dependency set. Every extra declared dependency must also exist and
  be covered by the frontier.
- A same-owner correction must have a strictly later owner sequence than the
  superseded receipt. Cross-owner ordering depends on the explicit causal
  dependency, never comparison of unrelated owner-local counters.
- Every execution step binds its own accepted frontier, input/output state and
  proof digests, receipt-prefix digest, program digest, policy digest, query
  plan digest, consumed receipt digests, and parent step IDs.
- Every parent edge carries the exact parent's output-state and output-proof
  digests. A child with parents computes its input-state and input-proof
  digests from the canonical sorted parent-output set:
  `MYCELIX-STEP-PARENT-STATE-SET-V1` and
  `MYCELIX-STEP-PARENT-PROOF-SET-V1`.
- A step's frontier must cover every receipt it claims to have consumed and
  must dominate the frontier of each parent. All step frontiers and the
  correction frontier must share the exact owner universe and registry epoch.

## Impact algorithm

1. Validate resource limits, canonical digests/references, unique identities,
   receipt inventory entries, and owner-vector frontier shapes.
2. Validate the correction receipt and all explicit dependency receipts.
3. Validate every execution step and every parent-output binding.
4. Reject missing parents, duplicate edges, frontier regressions and cycles.
5. Mark as direct impact every step that consumed any superseded receipt.
6. Traverse child edges to compute the transitive descendant closure.
7. Require the correction frontier to strictly dominate every impacted step's
   frontier. Otherwise, the correction is not yet accepted after the affected
   computation in the declared partial order.
8. Return the unaffected parent boundary at which a new requalification run may
   start.
9. Independently compare any caller-claimed impact set with the canonical
   computed set; reject omissions, extras, duplicates and unknown IDs.
10. Reject any currently advertised active head that falls inside the impact
    set. The caller must advance to a requalified branch before activation.

No implicit last-writer-wins, timestamp, or highest-sequence resolver exists.

## Canonical commitment

The correction digest is domain-separated. The impact digest commits to:

- the correction receipt, owner sequence, accepted frontier, superseded and
  causal dependency digests;
- the full supplied execution DAG, including every step's exact frontier,
  state/proof inputs and outputs, receipt-prefix, program/policy/query plan,
  consumed receipt references and their separate canonical dependency-set
  digest, parent edges, parent output commitments, and aggregate child-input
  commitments;
- owner and owner-sequence metadata for each referenced receipt;
- the exact sorted impact IDs and unaffected boundary IDs.

The digest is streamed into SHA-256 rather than assembled as one large
intermediate byte buffer. The reference bounds receipt count, step count,
parents per step, consumed receipts per step, frontier owners and reference
string sizes before allocating/normalizing those inputs.

## Dispositions

- `ImpactConeComputed`: at least one direct or transitive execution step is
  affected.
- `NoDependentStepsInSuppliedDAG`: no supplied step consumed any superseded
  receipt and no descendant is therefore invalidated. This is not a claim
  about dependencies omitted from the supplied DAG.

Unknown or missing DAG/receipt inputs return errors. This is not a success
state for an incomplete transcript.

## Benchmarks and assurance

The reference includes:
- fixed deterministic DAG fixtures: direct consumers, chain, fanout, merge,
  unrelated branches and multiple superseded receipts;
- a seeded randomized DAG test compared against a separate simple closure
  oracle;
- adversarial controls for missing receipt dependencies, owner-frontier
  incomparability, uncovered consumed receipts, stale active heads, missing
  parents, cycles, forged parent outputs, child-input substitution, exact
  claimed-set omissions/extras, and oversized input bounds;
- chain, fanout and mixed affected/unaffected scaling benchmarks at 1k / 10k /
  100k steps.

The hosted workflow uses a one-iteration benchmark smoke. It is not a stable
performance qualification. Repeated pinned-runner p50/p95/p99, raw samples,
peak RSS, allocations, graph degree distribution and impact ratio are still
required.

## Trust boundary

The function computes impact relative to the *supplied* receipt inventory and
execution DAG. An authenticated accepted-log root, checkpoint/frontier
signature, signer/key lifecycle, and proof of source-inventory closure must be
established upstream. The package does not verify receipt signatures or
cryptographic inclusion of supersession dependencies; it does not execute or
re-execute invalidated steps, select a replacement active head, or authorize
payments, journal writes, policy mutations or other external effects.

For integration:
- #6784 may reuse only proof material outside this verified cone and only when
  its frontier-delta preconditions hold; otherwise perform full recomputation.
- #6788's paired-execution no-hindsight property remains a separate, stronger
  historical noninterference test.
- #7110 should bind the correction digest, impact digest, exact frontier and
  evaluator profile into a replayable historical decision certificate.
