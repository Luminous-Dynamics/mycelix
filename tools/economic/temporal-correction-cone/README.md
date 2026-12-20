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