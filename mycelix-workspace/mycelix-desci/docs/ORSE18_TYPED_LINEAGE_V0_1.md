# ORSE-18: Typed evidence lineage v0.1

**Status:** draft implementation on `research/orse18-typed-lineage-v0.1`. Rust compilation and CI remain pending. This is the first additive event/projection slice of [ORSE-18](https://github.com/Luminous-Dynamics/mycelix/issues/6917); it does not close the research issue.

## Purpose

Add a versioned, claim-scoped declaration of technical evidence dependencies to the existing Mycelix-DeSci signed event stream. The projection must make shared upstream evidence visible without claiming that a missing graph path proves independence.

This work reuses:
- the canonical DeSci `EvidenceArtifact` records;
- the signed append-only scientific-event stream;
- the existing actor/organization authorization and authority-receipt path;
- deterministic claim and event projections.

It creates no second evidence store, trust root, credential registry, or statistical fusion engine.

## Event contract

Scientific-event schema v4 adds `LineageSnapshotRecorded` with canonical event tag 9. Existing tags 1–8 and schema-v2/v3 event encodings are unchanged. New snapshots are signed as part of the existing canonical event envelope and hash chain.

A snapshot contains:
- a stable profile ID and profile version;
- required failure modes for the claim;
- issuer-declared inventory-completeness modes;
- the observation artifact IDs being compared;
- typed dependency nodes and directed dependent-to-dependency edges;
- optional supporting references to evidence artifacts already attached to the claim.

Every observation artifact and every artifact node must reference evidence attached earlier in the same claim stream. A typed owner reference (kind + owner ref) maps to one node ID per snapshot. Node, edge, observation, failure-mode and artifact-reference lists are canonical sorted/unique arrays.

## Typed vocabulary

Node kinds include observer, instrument, calibration artifact, reference standard, collection session, environment, operator, organization, raw dataset, preprocessing pipeline, software build, configuration, model, checkpoint, training corpus, transformation, evidence artifact, claim, time source, power supply and network gateway.

Relations include measured-by, calibrated-with, collected-by, derived-from, copied-from, transformed-by, trained-on, shares-upstream-source and replayed-from.

Failure modes include measurement bias, calibration bias, collection, environment, timebase, processing, model training, integrity, availability, custody and duplication.

These types are structural provenance labels. They are not numeric correlation coefficients, probability estimates or proof that two sources are statistically independent.

## Projection dispositions

`LineageProjection::compare(snapshot_id, left_artifact, right_artifact)` returns:

1. `same_evidence`: both inputs are the same artifact and that artifact is covered by the selected snapshot.
2. `declared_shared`: both dependency traversals reach the same typed node. The result preserves left-path modes, right-path modes and their exact overlap. If the overlap is empty, a common node is still disclosed but the inconsistent mode annotations require review.
3. `no_declared_common_path`: the traversals share no node, and the issuer declared its inventory complete for every required failure mode. The result explicitly says the basis is issuer-asserted and not independently verified.
4. `unknown`: no snapshot, an uncovered artifact, or incomplete inventory.

There is intentionally no `independent` result in v0.1. An absent path in an issuer-signed graph is not a completeness certificate.

## Authorization and storage parity

The event maps to the distinct `ScientificAction::RecordLineageSnapshot` (code 9). The default DeSci policy permits the claim owner or governed editor/institution to record a snapshot. The authority receipt binds to that action.

The deterministic lineage projection is rebuilt on:
- the in-memory/file-backed event-log append and replay paths;
- the PostgreSQL event-log append and replay paths;
- canonical claim read/append API responses.

The existing identity-level `supportive_independent_replication_count` is unchanged for compatibility. Evidence policy v2.0.0 now emits `DistinctAttestationSources` rather than `IndependentlyReplicated` when distinct actor/organization source keys submit supportive replication attestations. The old enum value remains for historical serialized assessments. The new graph is not yet used to promote maturity.

## Critical boundary: provenance is not covariance

ORSE-18 separates:
- **provenance lineage:** which instruments, datasets, calibration artifacts, transformations, operators, models and systems are declared upstream;
- **statistical residual correlation:** numerical dependence in measurement/model errors;
- **empirical truth:** whether observations or claims correspond to the world.

The first is what this event/projection slice records. It does not infer the second or prove the third.

An OCI or covariance-aware estimator may consume verified structural constraints as part of its admissible correlation model, but it must obtain numeric covariance values/bounds from calibrated data or justified physical assumptions. A shared lineage label does not imply a correlation coefficient of 1; no shared label does not imply a coefficient of 0.

## Known limitations

- Completeness is an issuer assertion, not independently certified.
- Owner references are opaque identifiers; the v0.1 projection does not independently resolve every external DID, sensor, calibration or organization credential.
- Cross-claim and cross-snapshot lineage joins are not implemented.
- Source lineage is not automatically mapped into OCI covariance constraints.
- No statistical independence or scientific maturity promotion is emitted.
- No independent security audit, Rust build, Holochain integration or physical test has been performed for this change.

## Acceptance tests added

- shared sensor is reported as declared-shared;
- no declared common path is never called independence;
- incomplete inventory returns unknown;
- same artifact is detected only when covered by the snapshot;
- every artifact node/support reference must already be attached;
- duplicate typed owner references are rejected;
- a shared node is retained even when left/right failure-mode labels disagree;
- schema v3 rejects lineage payload, schema v4 signs and verifies it, payload tampering breaks verification;
- legacy identity-level replication source count is unchanged;
- governed append permits claim owner and rejects unrelated contributor; authority receipt binds `RecordLineageSnapshot`.

CI and Rust toolchain results are pending.
