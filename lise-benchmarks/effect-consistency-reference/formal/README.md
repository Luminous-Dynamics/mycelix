# LISE provider fencing: formal transition model

**Status:** TLA+ model draft, version 0.2. The source and model-checking configurations are committed. TLC execution is performed by the dedicated GitHub Actions workflow; a result must be read from an exact-head run before making a qualification claim.

## Purpose

This model formalizes the provider-generation handoff and effect-idempotency contract used by H49-H59. It is independent of the Python checker, frozen expected-outcome oracle, bounded Python explorer and Rust reference implementation.

Version 0.2 corrects an important abstraction gap: provider state and the authority's knowledge of provider state are separate. A provider can apply an operation while the authority still records its outcome as `UNKNOWN`. New mutation admission and generation handoffs are blocked until acknowledgement or read-only reconciliation resolves that uncertainty.

## Modeled protocol

1. The authority requests exactly the next generation. A second generation cannot supersede an unresolved request.
2. The provider applies the generation and advances its monotonic high-water register.
3. Delivery of the activation acknowledgement and read-only reconciliation are distinct transitions. Either can resolve an acknowledgement gap.
4. Capabilities are issued only while provider and acknowledged generations agree.
5. A submitted operation becomes owner-side `UNKNOWN` before provider application.
6. The provider either applies a new operation, returns the existing result for the same idempotency fingerprint, or rejects a changed fingerprint.
7. Provider application and owner knowledge are separate: provider effect can precede the effect acknowledgement.
8. Read-only reconciliation can resolve an applied-but-unacknowledged operation without creating another effect.
9. While an owner outcome is unknown, new operation admission and generation handoff are blocked.
10. Provider-side generation is checked at the modeled effect transition, not just when a capability is issued.

The model includes two actors, two operation IDs, two fingerprints, generations 1-3, one capability per operation ID per generation, and at most one outstanding handoff. Actor and fingerprint are chosen nondeterministically for each operation-generation capability. This bounds token multiplicity while preserving the stale-generation, cross-generation retry and fingerprint dimensions. The state relation preserves an unresolved request and prevents supersession; it does **not** currently model each API response disposition as a separate action.

The generation domain is intentionally finite (1-3). Once generation 3 has been reached and all operation outcomes and handoffs have resolved, there are no further in-bound transitions. All five TLC configurations therefore set `CHECK_DEADLOCK FALSE` to permit this intentional bounded terminal state. The baseline additionally checks the temporal property `BoundedTerminalIsResolved`: any state with no enabled protocol transition must have no pending generation handoff and no `UNKNOWN` operation. This replaces the generic deadlock detector with a protocol-specific terminal-state obligation; the baseline still checks every safety invariant, both progress liveness properties, and this terminal-state property. The explicit `ALREADY_REQUESTED` and `ACTIVATION_ACK_PENDING` response semantics remain qualified by the frozen Python H49-H59 histories.

## Negative controls

The following transitions are excluded from the safe `Next` relation and enabled only in separate counterexample configurations:

- **Provider register rollback:** moves the provider's active generation below its recorded high-water value. `ProviderRollbackCounterexample.cfg` checks the `ProviderGenerationNeverRegresses` invariant. A second configuration, `ProviderRollbackStaleEffectCounterexample.cfg`, then explicitly models the provider accepting a retained old capability after rollback; it must violate `EffectsUseProviderHighWaterGeneration`.
- **Provider idempotency-history rollback:** after a real effect and a generation advance, the provider's deduplication record is lost. A simulated owner snapshot rollback permits a retry to be issued under the new generation. The expected violation is `AtMostOneProviderEffectPerOperation`.
- **Direct-route bypass:** applies an old-generation capability without the modeled provider admission check. The expected violation is `EffectsUseProviderHighWaterGeneration`.

The idempotency rollback configuration intentionally combines loss of the local operation record with loss of provider idempotency history. Local owner rollback alone is not expected to duplicate an effect when the provider's idempotency record remains intact.

## Reproducible toolchain

The dedicated workflow uses:

- Java 21 (Temurin);
- TLA+ tools 1.8.0, upstream commit `2ef2af8`;
- immutable Microsoft TlaLink mirror asset:
  `https://github.com/microsoft/tlalink/releases/download/tla2tools-2ef2af8/tla2tools.jar`;
- pinned SHA-256:
  `D15655EEAFF4B3F7B3D65C46B838BC0F35D131B2EF4B1E473689B62C98D4726F`.

The mirror reference documents that the upstream v1.8.0 release asset is replaced in place and that its pinned mirror tag preserves the exact artifact bytes: https://github.com/microsoft/tlalink/blob/main/REFERENCE.md. A different TLC build requires an intentional pin update and new reviewed digest.

Run the baseline locally with the same jar:

```sh
echo 'D15655EEAFF4B3F7B3D65C46B838BC0F35D131B2EF4B1E473689B62C98D4726F  tla2tools.jar' | sha256sum -c -
java -cp tla2tools.jar tlc2.TLC -workers 1 -config ProviderFencing.cfg ProviderFencing.tla
```

The workflow also runs each negative configuration. A negative-control run is accepted only when TLC emits the specific expected invariant violation. A generic nonzero exit, parser error or timeout is not a passing negative control.

## Refinement mapping

See [REFINEMENT_MAP_V0_1.md](REFINEMENT_MAP_V0_1.md) for a reviewable correspondence table across this TLA+ model, #7023 provider histories, #6970 Rust `ResourceOwnerV1`, #6972 same-host durable sandbox, and #6971 concurrent real-time history checker. The document explicitly records state mismatches and the obligations before any refinement claim. It is a mapping proposal, not a refinement proof.

## Properties and claim ceiling

The baseline checks:

- type correctness;
- provider generation never regresses;
- capability issuance follows provider activation acknowledgement;
- at most one provider effect per operation;
- provider idempotency state agrees with effect existence;
- effects use the provider high-water generation;
- unresolved owner outcomes retain an in-flight operation identity;
- handoff and unknown-outcome liveness under weak fairness of provider progress and reconciliation;
- no protocol dead-end is accepted while a handoff or operation outcome remains unresolved.

Liveness assumes the provider and read-only reconciliation eventually make progress. This does not claim availability if the provider remains unavailable forever.

This is a finite model of one resource and one serialized authority. It does **not** model multi-replica consensus, Byzantine authorities, arbitrary cross-host partitions, real network delivery, clock uncertainty, signatures, WIMSE token validation, complete OS/API route inventory, provider-specific idempotency retention, real settlement, physical observation, or power-loss behavior. It does not establish exactly-once external effects and is not a refinement proof of the Rust implementation or Python checker.

A passing TLC run qualifies only this bounded transition system and its stated fairness assumptions. The next assurance step is to compare TLC traces against the frozen H49-H59 histories, then build an explicit refinement map to the durable Rust/fake-provider harness in #6972 and later to independently qualified provider adapters.
