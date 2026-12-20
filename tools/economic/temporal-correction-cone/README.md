# Temporal correction-impact cone reference

This standalone Go reference implements the first bounded slice of issue #6817.

It treats the active execution/proof history as a DAG:

- nodes are deterministic execution steps with input/output state and proof digests;
- each step binds its exact accepted owner-vector frontier;
- steps record their consumed receipt digests and explicit parent step IDs;
- a correction names superseded receipt digests and must include each as a causal dependency.

Given an accepted correction, the verifier finds all direct consumers of superseded receipts and computes their transitive descendant closure. It also returns the unaffected parent boundary from which recomputation may resume.

## Key rules

1. Frontiers are vectors of owner-local sequence cuts, not a global scalar sequence.
2. Universe and registry epoch must match before vectors are comparable.
3. A correction must be included in its own accepted frontier, and that frontier must cover every superseded receipt.
4. Every superseded receipt must exist in the supplied authenticated inventory and appear in the correction's explicit causal dependencies.
5. The correction's accepted frontier must strictly dominate every impacted step's frontier.
6. The dependency graph must be closed and acyclic.
7. Claimed invalidation sets are compared to the independently computed closure; omissions and unrelated extras fail.
8. An active head inside the impact cone is stale and must not be advertised as qualified.

The implementation preserves historical step nodes; it does not rewrite them or silently delete outputs. It computes what must be requalified.

## Run

```sh
cd tools/economic/temporal-correction-cone/reference/go
gofmt -w .
go test -race -count=1 ./...
go vet ./...
```

## Scope limits

This first slice assumes receipt inventory and frontier inputs have already been authenticated by their upstream owners. It does not verify signed checkpoints, key rotation, receipt-envelope signatures, or a cryptographic supersession proof itself. It verifies that the supplied correction's causal dependency set covers the supplied superseded digests.

The DAG model is a reference contract for the broader Economic OS and IVC execution transcript integration. It does not itself update a decision, proof, payment, journal, or external system.

## Qualification and digest semantics

The impact digest binds:

- the correction receipt, owner sequence, accepted owner-vector frontier,
  superseded receipt digests, and explicit causal dependency digests;
- every execution step in the supplied DAG, including its frontier, input /
  output state and proof digests, receipt-prefix digest, program/policy/query
  plan digests, consumed receipt digests, and parent edges;
- each parent edge's exact output-state and output-proof digest;
- each step's canonical sorted consumed-receipt set commitment and the matching
  input proof/state relationship to its complete parent-output set;
- the complete supplied receipt inventory in canonical digest order, including owner identity and owner-local sequence metadata for receipts not directly referenced by a step;
- the exact sorted impact set and unaffected recomputation boundary.

The graph is validated for missing parents, cycles, frontier regression,
uncovered consumed receipts, parent-output substitution, missing causal
dependencies, and duplicate identities. The result's impact list is compared
to an independently recomputed descendant closure.

Benchmarks cover 1k / 10k / 100k steps with chain and high-fanout DAG shapes.
The CI invocation uses one iteration only as a harness regression check; it is
not a p50/p95/p99 performance qualification.

**Trust boundary:** the function computes the impact cone relative to the
supplied receipt inventory and complete execution DAG. The authenticated root
or inclusion proof that establishes those inputs as the complete accepted
inventory is an upstream obligation. The reference does not verify signatures,
checkpoint trust, receipt cryptographic dependency inclusion, or actual
re-execution of invalidated steps.

The audit digest uses incremental SHA-256 writes rather than a large buffered
preimage. It binds the complete supplied DAG and the owner/sequence metadata of
every receipt referenced by the correction or execution steps. Input limits
bound the number of receipts, steps, direct dependencies, consumed receipts,
parents, and reference string sizes.

Each parent edge has a `ParentStepBinding` that must match the parent's exact
output-state and output-proof digests. This prevents a dependency ID from being
repointed to a different state/proof output without changing the committed DAG.

The Go reference checks are deliberately scoped to the *supplied* execution
graph and receipt records. The upstream authenticated log/checkpoint layer
must prove that those records are the complete accepted inputs; this package
does not manufacture that trust.

The complete supplied receipt inventory is now included in the impact digest,
not only the directly referenced receipt subset. This means an added, omitted
or changed unrelated receipt changes the digest even when the direct/transitive
impact set is unchanged. Upstream log-root and checkpoint verification still
must establish that the supplied inventory is the complete accepted prefix.

The package requires every step's `ConsumedReceiptSetDigest` to match the
canonical sorted list of receipt digests the step claims to consume. The
execution-proof owner must still establish that these claimed dependencies
reflect actual execution; this reference does not replay the program.


## Bounded formal model

The `formal/` directory contains `CorrectionImpactCone.tla` and two small
TLC configurations:

- `CorrectionImpactCone.cfg`: a normal three-step chain with two owner
  frontier coordinates.
- `CorrectionImpactConeStaleHead.cfg`: the same DAG but an advertised active
  head lies inside the impact closure; completion must report the stale head
  as rejected, not accepted.

The model covers direct consumers, transitive descendant closure, monotonic
impact growth, parent-before-child requalification ordering, exact closure at
completion, coordinate-wise frontier advance, and stale active-head exclusion.
The stale-head case is represented as an explicit rejected completion state.

**Formal status:** model/configuration authored but TLC has not been run. A
model-check result must record TLC version, command, state count, invariant
results, and exact Git commit before describing any property as model-checked.
The Go randomized DAG oracle is a separate executable test, not a substitute
for TLC.
