# LISE provider fencing: formal transition model

**Status:** model draft. The specification and TLC configurations are committed for independent review. No TLC parser, state-space, liveness, or negative-control result is claimed by this increment.

## Purpose

This model is an independent formalization of the provider-generation handoff and effect-idempotency contract used by the H49-H59 reference histories. It is deliberately separate from the Python history checker and its bounded interleaving explorer.

It makes these transitions explicit:

1. Authority requests the next generation.
2. The provider durably applies the generation.
3. The authority acknowledgement may be delayed or lost; the applied-but-unacknowledged state remains reachable.
4. Exact activation retries retain the existing request; a different generation cannot supersede it.
5. New capabilities are issued only after the provider generation is acknowledged.
6. Provider dispatch admits a new effect only for the currently active generation.
7. An exact retry returns a prior idempotent outcome without creating another effect.
8. Reconciliation is a read-only state query that can resolve a lost activation acknowledgement.

Three separate fault transitions are excluded from the safe specification and included only in negative-control specifications:

- provider fencing-register rollback;
- provider idempotency-history rollback;
- direct-route dispatch that bypasses generation enforcement.

## Run with TLC

Use a locally installed, immutable/pinned TLA+ tools JAR. Set `TLA2TOOLS` to its path:

```sh
: "${TLA2TOOLS:?Set TLA2TOOLS to a pinned tla2tools.jar}"
java -jar "$TLA2TOOLS" -config ProviderFencing.cfg ProviderFencing.tla
```

The baseline configuration checks type correctness, provider-generation monotonicity, capability issuance ordering, at-most-one effect per operation, idempotency/effect consistency, generation correctness at effect admission, and the handoff reconciliation temporal property.

The negative-control configurations are expected to produce counterexamples:

```sh
java -jar "$TLA2TOOLS" -config ProviderRollbackCounterexample.cfg ProviderFencing.tla
java -jar "$TLA2TOOLS" -config IdempotencyRollbackCounterexample.cfg ProviderFencing.tla
java -jar "$TLA2TOOLS" -config DirectRouteBypassCounterexample.cfg ProviderFencing.tla
```

A nonzero exit from a negative-control run is not a passing safety result by itself. Review the trace and confirm that it reaches the intended fault and violates the intended invariant. The three configurations are not included in the baseline passing configuration.

## Bounds and assumptions

The finite model uses:

- one protected resource;
- one serialized authority / handoff coordinator;
- actors `agent-a` and `agent-b`;
- generations 1 through 3;
- operation IDs `op-a` and `op-b`;
- fingerprints `fp-a` and `fp-b`;
- at most one unresolved generation handoff;
- at most two modeled effects per operation, sufficient to expose a duplicate after idempotency rollback.

The baseline liveness property assumes weak fairness of provider activation and read-only reconciliation. It does not claim progress while the provider is unavailable forever.

The model does **not** represent multi-replica consensus, Byzantine authority replicas, real network transports, clock uncertainty, cryptographic token verification, provider-specific request signing, full mutation-route inventory, real provider APIs, external financial settlement, independent observation of the resulting world state, or durable implementation details. It does not prove exactly-once external effects.

The provider high-water variable is an abstract trusted monotonic reference. The rollback negative control deliberately violates that assumption. The idempotency rollback negative control deliberately removes a record after an effect; the at-most-one-effect invariant should then find a second effect on retry.

## Qualification boundary

This model is an independent specification candidate, not a refinement proof of the Rust `ResourceOwnerV1` module, the Python checker, or a production provider. A passing TLC run would establish properties only for this finite transition system and its declared fairness assumptions. Next steps are to run and review the baseline and all three negative-control traces, reconcile the transition semantics with the frozen H49-H59 oracle, then build a refinement map from the Rust durable owner implementation once one exists.

Tool versions must be pinned with immutable artifact digests before adding this model to required CI. Do not use a rolling/latest download in a reproducibility claim.
