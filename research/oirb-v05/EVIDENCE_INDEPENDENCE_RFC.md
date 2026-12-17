# OIRB v0.5 — Evidence Independence Gate for the Mycelix DKG

**Status:** Research RFC with opt-in SDK implementation on branch `research/oirb-v05-evidence-independence-20261217`  
**Date:** 2026-12-17  
**Scope:** `mycelix-workspace/sdk/src/dkg/independence.rs`

## Summary

The DKG currently exposes a weighted heuristic confidence score using attestation count, attester reputation, source-domain quality, age, contradiction weight, epistemic-type adjustment and an optional Phi-derived multiplier. That score is useful as a ranking heuristic, but it does not consume a source-lineage graph and is not a calibrated probability or proof of truth.

OIRB adds an **orthogonal evidence-independence assessment**. It does not replace the existing score. It answers a narrower question:

> Given a policy threshold and an explicit provenance-verification contract, how many distinct source origins are actually established, and what can be concluded when lineage is incomplete?

The SDK implementation deliberately returns three outcomes: `Sufficient`, `Insufficient`, or `Indeterminate`.

## Source audit motivating this change

The inspected SDK implementation in `mycelix-workspace/sdk/src/dkg/confidence.rs` accepts:

- `attestation_count`;
- a slice of attester reputations, reduced to an average;
- the triple's source URIs, reduced to domain-tier scores;
- creation and current timestamps;
- contradiction weight; and
- optional consciousness metrics that can supply a multiplier.

The confidence calculation does not receive source ancestry, syndication relationships, common datasets, derivation paths, or a lower/upper bound on independent origins. Distinct signatures demonstrate who endorsed a claim; they do not alone demonstrate that the endorsements are independent or that the proposition is true.

The existing score is preserved for compatibility in this PR. Its module documentation and Knowledge README are clarified so that users do not mistake heuristic ranking for truth verification.

## Data model

The new module defines:

- `LineageCoverage`: `Complete`, `Partial`, or `Unknown`.
- `OriginAssertion`: stable assertion ID, asserted origin ID, evidence reference and optional lineage-proof reference.
- `OriginVerification`: verifier result (`Verified` with canonical origin and `EvidenceRelation`, `Unverified`, or `Invalid`). `EvidenceRelation` is `Supports`, `Refutes`, `Mixed`, `Contextual` or `Unclear`.
- `OriginVerifier`: adapter boundary that receives the exact target `claim_digest`, authenticates assertion evidence, verifies that evidence is bound to that proposition, and maps aliases, reposts and common-origin copies to canonical origins. It also separately authenticates any proposed upper bound against the same claim digest, cap value, evidence reference and coverage declaration.
- `EvidenceIndependenceInput`: exact claim digest, assertions, coverage, optional evidence-backed maximum possible *supporting* origins, and policy threshold.
- `IndependenceAssessment`: decision, verified supporting-origin lower bound, verifier-approved possible supporting-origin upper bound, upper-bound proof status, separate supporting/refuting/mixed/contextual/unclear origin sets and diagnostic counts.

No raw private payload is required in the assessment record; references should be stable content IDs, hashes or opaque handles.

## Conservative decision rule

Let:

- (L) = number of distinct canonical origins whose evidence is verified as **supporting** the exact proposition by the configured verifier;
- (U) = a verifier-authenticated, evidence-backed upper bound on possible **supporting** origins, or unknown;
- (k) = policy-required minimum.

Then:

- (L \geq k) → `Sufficient`;
- (U) is known and (U < k) → `Insufficient`;
- otherwise → `Indeterminate`.

Unknown lineage does not create a finite upper bound. The number of visible records is not a valid proxy for the number of possible supporting origins. Reposts and aliases only count once if the verifier canonicalizes them to the same origin.

A complete lineage inventory must provide an explicit upper bound with an evidence reference. That reference and the exact cap must be authenticated by `OriginVerifier`; a non-empty reference alone is not proof. An unverified or invalid cap is ignored and cannot produce `Insufficient`. The upper bound is specifically a bound on possible supporting origins—not a generic count of all publications or source records. A verified upper bound lower than the verified supporting-origin lower bound is rejected as inconsistent.

A verified `Refutes`, `Mixed`, `Contextual` or `Unclear` assertion never increases (L). Refuting, mixed, contextual and unclear origins are retained in separate assessment fields. `Sufficient` means only that a support-origin count threshold was met; it is not a verdict that the proposition is true and does not cancel out counterevidence. Applications requiring conflict resolution must inspect both support and refutation sets.

## Trust boundary and non-goals

The module is a policy evaluator, not a cryptographic verifier. The configured `OriginVerifier` is responsible for:

1. authenticating the issuer and evidence reference;
2. binding each evidence assertion to the exact target claim digest supplied to the verifier;
3. classifying its relation to that exact proposition (`Supports`, `Refutes`, `Mixed`, `Contextual` or `Unclear`) with evidence, rather than inferring polarity from publisher or attester reputation;
4. validating any upper-bound proof against the exact claim digest, cap value, evidence reference and lineage coverage;
5. validating lineage-proof integrity and revocation status;
6. canonicalizing aliases, reposts, translations, syndications, and derived summaries when evidence supports that mapping;
7. distinguishing common publication origin from independent collection or measurement origin; and
8. returning `Unverified` rather than guessing when the mapping is unresolved.

The module does **not** establish:

- whether a source's content is accurate;
- whether two genuinely distinct sources used independent measurements;
- whether a claim is true;
- whether the verifier itself is uncompromised; or
- whether the chosen threshold (k) is appropriate for every domain.

“Independent origin” is itself domain-specific. Two papers may be distinct publications but share the same underlying dataset, instrument, lab, funding dependency, or copied analysis. A future verifier may need a typed dependency graph rather than a single root identifier.

## Integration invariant

**Attestation volume and reputation must not be interpreted as evidence independence.**

The independence gate is an additional, explicit requirement for applications that need corroboration. It is not automatically wired into the Knowledge hApp's `get_truth` path in this change. Until the zome path, verifier adapter, revocation semantics and multi-agent tests are integrated, consumers must treat the legacy confidence output as a ranking heuristic.

## Adjacent audit findings for follow-up (not changed in this PR)

A source review also identified two additional issues that should be addressed in a separate, tested migration:

- `time_decay_confidence` currently returns `1.0` when `created_at == 0` or `current_time <= created_at`. Missing or future timestamps are therefore treated as having no decay. A follow-up should represent timestamp validity explicitly (missing, future/clock-skewed, valid) and must not let a future timestamp gain maximum freshness. Freshness itself should remain distinct from proposition truth.
- `calculate_confidence` can apply an optional Phi-derived multiplier to the proposition score. A processing/coherence metric is not empirical evidence for an external proposition. A follow-up should separate claim-evidence support from assessor/process-state diagnostics, deprecate the multiplier on proposition scores through a versioned migration, and calibrate any probability-like output against held-out, domain-specific labels.

These issues are documented for follow-up; this PR deliberately does not silently change existing scoring behavior.

## Tests included

The Rust module contains tests for:

1. two independently verified canonical supporting origins;
2. reposts and aliases collapsing to one origin;
3. unknown lineage retaining an unbounded upper range;
4. evidence-backed upper bound proving insufficiency;
5. invalid and unverified assertions not increasing the lower bound;
6. complete lineage requiring a bound and evidence reference;
7. inconsistent bounds;
8. zero threshold rejection;
9. conflicting duplicate assertion IDs;
10. one hundred repeated attestations from one origin remaining one independent origin;
11. exact claim-digest delivery to the origin verifier;
12. exact claim digest, cap, evidence reference and coverage delivered to the upper-bound verifier;
13. rejection of an empty claim digest;
14. rejection of an upper-bound evidence reference without an upper bound;
15. unverified upper-bound evidence cannot prove insufficiency;
16. invalid upper-bound evidence cannot prove insufficiency; and
17. a complete verified inventory returns its authenticated bound;
18. refuting evidence is preserved but not counted as support;
19. contextual and unclear evidence do not count as support; and
20. mixed evidence is not silently treated as support.

Rust compilation and test execution are still required in the repository's pinned Nix environment before merge.

## Acceptance criteria for a later Knowledge integration

- The DKG coordinator must obtain caller identity from the authenticated Holochain context, not a client-supplied author field.
- Integrity validation must bind update/delete authority to the signed author/action.
- The verifier adapter must have explicit issuer trust, signature verification, revocation and canonicalization tests.
- The zome must return an explicit indeterminate status where provenance is incomplete.
- `get_truth` must not label a claim “verified” solely because the legacy weighted score crosses a threshold.
- Sweettest coverage must include multiple agents, common-origin reposts, collusion, revocation and stale records.
- A benchmark run must record adapter version, policy threshold, lineage-coverage status and exact commit SHA.

## Related standards and research

- [W3C PROV-O](https://www.w3.org/TR/prov-o/) — provenance relationships; useful vocabulary, not a truth oracle.
- [OpenID Foundation Agent Auth Working Group](https://openid.net/wg/agent-auth/) — agent identity, delegation, authorization and lifecycle.
- [NIST AI Agent Standards Initiative](https://www.nist.gov/itl/ai-agent-standards-initiative) — interoperability, agent identity and security.
- [OpenID AuthZEN](https://openid.net/wg/authzen/) — authorization API profiles.
- [PermProbe / permission control evaluation](https://arxiv.org/abs/2612.08592) — granted, authorized, needed and exercised permission sets.
- [MemoryDojo](https://arxiv.org/abs/2611.09721) — 155 multi-session memory-poisoning trajectories across four domains and five memory systems.
- [Agentic AI needs a science of interaction](https://doi.org/10.1038/s41467-026-78879-x) — Nature Communications (6 Nov 2026), making interaction topology a central variable in collective-agent evaluation.

This RFC is a research and implementation record, not a claim of production readiness, independent audit, or superiority to current benchmarks.


## Symthaea v1 wire-profile export

The SDK now exposes a serialization contract named `EvidenceIndependenceProfile` and `EvidenceIndependenceProfile::from_assessment`. Its schema version is `EVIDENCE_INDEPENDENCE_PROFILE_SCHEMA_VERSION = 1`, matching Symthaea's `symthaea-epistemic-types::EvidenceIndependenceProfile`.

The conversion deliberately uses identical field names across repositories:

- `claim_digest`
- `minimum_supporting_origins`
- `verified_independent_origins_lower_bound`
- `possible_supporting_origins_upper_bound`
- `upper_bound_status`, `decision`, `lineage_coverage`
- `canonical_supporting_origin_ids`, `canonical_refuting_origin_ids`, `canonical_mixed_origin_ids`, `canonical_contextual_origin_ids`, `canonical_unclear_origin_ids`
- verifier/policy profile references and diagnostic counts.

The converter rejects an empty claim digest, threshold mismatch, integer overflow, a lower-bound count inconsistent with the canonical-support list, and an upper-bound number/status mismatch. It copies the verifier-approved result; it does **not** authenticate the verifier's key, sign the profile, or replace the receiver's envelope verification. The receiving Symthaea adapter must authenticate the receipt and verifier/policy references before using the data.


## Per-assertion audit receipts

The exported assessment now retains one metadata-only `EvidenceAssertionReceipt` per unique assertion ID. Each receipt carries the assertion ID, asserted origin ID, opaque evidence reference, optional lineage-proof reference, verification status, canonical origin (when verified), and evidence relation (when verified). Invalid and unresolved assertions remain visible with no canonical origin/relation.

The receipt never embeds raw private source payloads. This provides the references needed for provenance review and future selective revalidation without losing the distinction between unverified evidence and verified evidence. Symthaea's schema-v1 consumer validates that verified receipts have both origin and relation, that origins occur in the matching polarity set, that unverified/invalid receipts carry neither, and that per-status diagnostic counts reconcile.
