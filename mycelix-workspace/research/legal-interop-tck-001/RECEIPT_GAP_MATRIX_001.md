# Legal interoperability TCK — owner receipt gap matrix v0.1

**Tracking:** #7085 / PR #7086  
**Review date:** 2026-12-18

This document distinguishes three levels:
- **Represented:** v0.1 fixture tests the owner concept and a minimal binding.
- **Partial:** some fields are represented, but the full owner contract is not.
- **Not integrated:** no exact owner-native receipt API/schema is consumed.

The v0.1 fixture deliberately uses synthetic references and example digests. No owner production receipt is fabricated.

## #5215 — operation-scoped source permission and custody

| Owner requirement | TCK v0.1 | Gap |
|---|---|---|
| Canonical publisher/source/content component identity and version | Partial: source ID, content version and content SHA | Publisher identity and component granularity are not separately modeled |
| Retrieval method and time | Not integrated | No acquisition/custody event record |
| Exact-byte SHA-256 where legally retained | Represented | Synthetic digest only |
| Terms/license reference, version and digest | Partial | Version/digest exist; terms document/reference is not modeled as a separate owner artifact |
| Permission evidence reference and reviewer/status | Partial | ALLOWED/DENIED/UNKNOWN and terms_current exist, but no exact reviewer/permission evidence receipt |
| Exact admitted operations and intended purpose | Represented | Operation and grant scope are tested |
| User/deployment class and territory | Represented | Present in synthetic scope |
| Retention/deletion obligation | Not integrated | No retention horizon, deletion signal or takedown lineage |
| Transform/index/model/dataset versions | Partial | Transform mapping is separate; downstream index/model/dataset consumption chain is not represented |
| Exact benchmark/downstream artifact consuming source | Not integrated | No consumer-artifact receipt relation |
| Limitations and explicit nonclaims | Partial | Profile-level claim ceiling exists; no per-source custody limitation object |

**Result:** TCK v0.1 tests operation-scope non-escalation and exact source/terms digest binding. It does not qualify the complete #5215 custody/retention lifecycle or imply that a source-specific permission review has occurred.

## #1112 — semantic translation fidelity and loss accounting

| Owner requirement | TCK v0.1 | Gap |
|---|---|---|
| Source and target profile/version | Represented | Synthetic only |
| Exact source evidence commitment | Represented | Source digest bound to the permission content digest |
| Mapping implementation/version/digest | Partial | Version and digest exist; concrete implementation identity and immutable ruleset URI are not separately represented |
| Exact field/claim mapping table | Partial | Per-field outcome buckets exist; no source-field → target-field mapping relation |
| Preserved, normalized, narrowed, widened, unmapped fields | Represented | Field accounting is tested |
| Synthesized fields and conflicts | Represented | Synthetic boolean/array representation |
| Assumptions and defaults | Not integrated | Must be explicit in a later adapter |
| Confidence cannot replace deterministic semantics | Partial | No confidence-based promotion exists; no explicit confidence/non-substitution record |
| Explicit loss class | Represented | Eight owner loss classes are tested |
| Whether target use permits a recorded loss | Partial | Loss classes are tested, but operation-/consumer-specific admissibility is not yet fully modeled |
| Independent reconstruction/oracle result | Not integrated | TCK evaluator itself is not an independent mapping implementation |

**Result:** TCK v0.1 tests a field-partition and no-promotion profile. It does not yet qualify arbitrary external transformation implementations or full per-claim semantic mappings.

## #1069 — authoritative instrument status and applicability evidence

| Owner requirement | TCK v0.1 | Gap |
|---|---|---|
| Exact instrument identifier/title/version and class | Partial | ID and class exist; title/version is limited |
| Exact authoritative status-source profile and record identity | Partial | Profile and source digest exist; status record URI and verifier provenance are absent |
| State/jurisdiction/territorial unit | Partial | Jurisdiction code exists; fine-grained territory model is absent |
| Signature/ratification/accession/approval/adoption/enactment status | Partial | In-force and local enactment axes exist; lifecycle-specific status transitions are simplified |
| Entry-into-force/effective interval | Partial | Verification/currentness interval exists, not complete instrument lifecycle interval |
| Territorial extensions/exclusions | Partial | Required/recorded flags; exact territories and exclusions are not modeled |
| Reservations/declarations/notifications/deviations | Partial | Required/recorded flags; exact reservation/declaration details are absent |
| Verified-at/currentness horizon | Represented | Synthetic fixture only |
| Source-evidence commitment and verifier provenance | Partial | Status-source/instrument digests exist; verifier reference is absent |
| Matter-specific applicability/conflict of laws | Explicitly not claimed | Deliberately kept out of this TCK |

**Result:** TCK v0.1 tests the non-promotion boundary around status metadata. It does not qualify a live treaty-status or domestic-enactment registry and must not be treated as legal applicability analysis.

## #6140 — evidence kind, source relationship and coverage

The TCK has only a partial cross-reference to observation provenance. The legal-impact package #7090 adds a synthetic independent-observation receipt but also does not yet implement the complete #6140 evidence relation.

Missing before full integration:
- evidence kind: provider acknowledgement, status query, independent observation, owner reconciliation, telemetry/log, absent;
- source relationship: qualified independent, known shared dependency, unknown/not assessed;
- dependency-closure state and exact observer/failure-domain lineage;
- expected action IDs and observed action IDs;
- complete/partial/missing/duplicate/out-of-plan coverage denominator;
- owner-supplied qualified independence disposition.

The reference work mentioned in #6140 is not treated as a production API. PR #6139 was closed unmerged and the related finality reference was superseded/rebased elsewhere; no legal-impact integration claims are inferred from its existence.

## #6069 / #6219 — temporal reconstruction and invalidation

These issues currently specify bounded benchmark/qualification semantics. TCK/LEGAL-TEMPORAL v0.1 receipts using their owner references are synthetic placeholders only. They are not owner-issued temporal or invalidation certificates and must not be passed to production consumers as such.

Before live integration, require:
1. versioned owner-native schemas and exact example receipts;
2. owner/revision/digest and claim-ceiling checks;
3. independent verification implementation;
4. owner-reviewed semantic crosswalk and explicit UNKNOWN/NOT_RUN/CONFLICT behavior;
5. exact-head validation of adapters and held-out negative controls.

## Overall claim ceiling

TCK v0.1 establishes a synthetic, profile-level conformance smoke test for three independent dimensions. It does **not** establish that any real legal source has permission for any actual operation, that an external transform is semantically equivalent, or that a treaty/statute applies to a matter. Full production interoperability remains a future adapter qualification task.

## #5215 / PR #5219 — exact Rust source-permission evaluator now pinned

A live cross-repository owner implementation exists as the draft Rust crate in [PR #5219](https://github.com/Luminous-Dynamics/mycelix/pull/5219), pinned by this TCK to commit `c5ba03094215b2a6837d6a14e38b778db090085e`.

The TCK now checks out that exact commit in a separate workflow job, validates its Draft 2020-12 source-use profile/request/receipt schemas, runs its exact Rust evaluator against its fictional profile and five owner fixtures, and verifies the evaluator's emitted receipt hashes against the exact profile/request bytes.

This closes several previously noted #5215 integration gaps for the tested source-permission slice:
- publisher/source component/version identity;
- source-content and terms byte digests;
- reviewer approval and terms verification time;
- operation, purpose, actor class, territory, validity and retention ceiling;
- explicit ALLOWED/DENIED/UNKNOWN and admission receipt reason codes;
- exact profile/request byte hashes in the owner-generated receipt.

Still outside this slice: retrieval-method/custody event, deletion/takedown lineage, downstream consumer/index/model/dataset provenance, and the general trust authenticity of the receipt itself.

**Important authentication limit:** #5219's emitted JSON admission receipt contains profile/request SHA-256 commitments but no cryptographic signature. This TCK proves deterministic evaluation and exact byte binding against a pinned evaluator revision; it does not prove that an arbitrary party presenting a copied JSON receipt is the actual owner/evaluator. [#5220](https://github.com/Luminous-Dynamics/mycelix/issues/5220) tracks receipt authentication and trust-anchor concerns. Until that is implemented and independently verified, the TCK must label these receipts UNSIGNED / AUTHENTICITY_NOT_ESTABLISHED.

