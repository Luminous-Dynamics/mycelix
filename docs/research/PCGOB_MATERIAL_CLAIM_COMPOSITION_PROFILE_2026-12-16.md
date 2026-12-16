# PCGOB-017 — Cross-owner Material Claim Composition Profile v0.1

**Snapshot:** 2026-12-16  
**Status:** Research / synthetic conformance profile; not production software or standards certification.  
**Inspected base:** Luminous-Dynamics/mycelix main at 85e00d2a225169e878032b14357f43b723dd4657.

## Purpose

This profile defines one effects-disabled, end-to-end test boundary for a material claim crossing organizations and standards. It composes existing Mycelix owners. It does not create another material ledger, supply-chain event store, identity system, credential system, standards validator, unit system, privacy engine, or lifecycle database.

Research question:

> Can an exact material claim be traced from source assertions and measurements through custody, transformation, accounting, attribute calculation, credential verification, standards projection, selective disclosure, correction and downstream use without silently changing its meaning or overstating what is known?

Keep these propositions separate:

- A record exists ≠ an event occurred.
- A signature is valid ≠ the signed claim is true.
- A credential is valid ≠ the issuer's assertion is accurate.
- A SCITT transparency receipt ≠ proof of the underlying fact.
- A mass ledger balances ≠ physical measurements are accurate.
- A lineage link is valid ≠ title or ownership is established.
- An attribute is calculated ≠ a product claim is certified.
- A standard schema is valid ≠ authenticity or compliance is established.

## Existing owner boundaries — mandatory reuse

| Concern | Canonical owner / work | Composition rule |
|---|---|---|
| Product / manufactured-unit identity and qualification | #3084, #4685 | Consume exact product, design/BOM, unit and qualification references. A work order or machine completion is not qualification. |
| Manufacturing process and routing semantics | #3085; Symthaea process owners | Mycelix owns distributed references and production provenance; Symthaea owns engineering/process meaning. |
| Lifecycle, material lineage and circularity | #3095 | Reuse the Economic Reality Graph and lifecycle events; no second lifecycle ledger. |
| Exact material-flow accounting | #3103 / draft PR #3104 | Reuse the MassMg exact-accounting kernel and full closure roles. PR #3104 is open/draft and not merged into inspected main; its exact head/base must be replayed against current main before integration. |
| Closed-loop recovery binding | #3105 / draft PR #3107 | Reuse exact account → circularity profile → ERG event → post-event binding → characterization → secondary-feedstock chain. PR #3107 is open/draft and stacked on #3104. |
| EPCIS / VC / SCITT / NIST interoperability | #6105, #6098, #6107 | Reuse standards profiles and mappings. PR #6107 is open/draft and its branch is diverged from inspected main; do not base new work on it. |
| Official GS1 artifact validation and independent EPCIS comparison | #5395 | This owner alone qualifies pinned JSON Schema, JSON-LD, SHACL and server comparison. Do not create a competing validator. |
| Loss-aware standard translation | #437 and #1112 | Reuse mapping receipts and explicit loss classes. No silent semantic coercion or authority promotion. |
| Logistics event / custody offline twin | #4900 / #4901 | Reuse deterministic logistics and custody semantics; no second logistics simulator. |
| Attestation / verifier integrity | #6952 / #6953, with #5710 / #3133 / #337 | Consume only immutable, exact-verdict, admitted-verifier receipts after owner qualification. A bare verified boolean is not a qualified verifier result. |
| Product circularity disclosure | ISO 59040 mapping under #3095 / #6105 | Produce audience-specific projections without disclosing confidential business information. |

### Source-status cautions from the 2026-12-16 audit

- The root README calls Mycelix a pre-alpha research project and warns that most clusters have fewer real multi-agent tests than unit tests; no external threat model or audit is claimed.
- The maintained TypeScript SDK supply-chain file at mycelix-workspace/sdk-ts/src/integrations/supplychain/index.ts contains an in-memory SupplyChainProvenanceService whose examples accept caller-supplied evidence.verified booleans. This path is a local/demo assertion path, not cryptographic or physical verification. Issue #6099 already owns this capability-truth audit. The Holochain client wrapper is a distinct path and needs separate qualification.
- PR #6952 hardens UsageAttestation update validation and reports a format / 133-test crate workflow pass, but its description explicitly leaves signature verification, verdict binding, admitted verifier keys and DHT Sweettest unresolved. Issue #6953 owns these requirements.
- PRs #3104 and #3107 remain open drafts based on September 2026 commits; their files are not present at the inspected main paths. Do not represent them as integrated, merged or currently qualified.
- PR #6107 remains an open draft on a branch 27 commits ahead and 88 behind inspected main; use current main as the base for new work.

## Canonical composition sequence

1. **Source assertion:** issuer or operator declares a lot, material, quantity, grade, origin or process observation. Preserve source profile, source bytes or commitment, event identity, asserted time, recorded time and issuer identity. Do not elevate the declaration.
2. **Measurement:** bind quantity/property measurements to instrument, method, calibration, uncertainty, unit and time context. Missing calibration or unknown uncertainty remains unresolved.
3. **Custody and genealogy:** record custody and parent/child lot transformations using #3095 and the selected EPCIS profile. Physical identity must not be invented after mixing.
4. **Material account:** close the exact mass equation under one named mass basis and custody/accounting profile using #3103. Missing mass is UnresolvedResidual, never silently zero. A balanced account is structural accounting evidence, not proof of physical movement.
5. **Lifecycle binding:** bind the exact account to the exact lifecycle event using #3105's post-event binding pattern. Recovered material stays unqualified until a separate characterization/qualification event.
6. **Attribute calculation:** compute only attributes whose semantics the selected method supports. The local PCGOB-015 reference oracle currently covers only an exact, quantity-weighted conserved recycled-content mass fraction; it does not implement LCA, carbon intensity, book-and-claim or universal multi-stage attribute logic.
7. **Credential and verifier result:** verify exact issuer/key, canonical payload, subject, profile, signature, status, validity and verdict under #6953. A caller-supplied boolean, a valid signature over a negative verdict, or a self-supplied public key cannot qualify the claim.
8. **Transparency:** a SCITT/RFC 9943 receipt supports transparency of a signed statement. It does not prove the signed assertion is factually true.
9. **Standards projection:** map to a pinned EPCIS/CBV profile and, where appropriate, W3C VC 2.0 / ISO 59040 PCDS. Keep schema, JSON-LD, SHACL, credential proof, verifier admission and semantic-mapping receipts separate.
10. **Selective disclosure:** disclose only requested predicates and evidence scope to the receiving organization. Preserve Unknown, Unsupported, Indeterminate and Conflict rather than coercing them to false or zero.
11. **Correction / withdrawal:** append correction, revocation, supersession and requalification events. Preserve historical as-known-at views and exact prior claim/receipt commitments.

## Chain-of-custody and attribute semantics

Use the owner-native custody strategy and name it on every relevant claim: IdentityPreserved, Segregated, ControlledBlending, MassBalance, or BookAndClaim.

These methods are not interchangeable. A mass-balance or book-and-claim allocation must not be described as proving that a particular physical atom or unit is present in a particular output lot. An identity-preserved or segregated claim must bind to the exact physical lineage required by its profile.

ISO 22095-2:2026 is the current published mass-balance chain-of-custody part. It covers system boundaries (including geography and time), conversion factors, rolling-average and credit methods, transparency and claims. The benchmark must test method-specific allocation semantics rather than treating every mass-fraction calculation as a general mass-balance certificate.

The local PCGOB-015 reference oracle handles only conserved mass-fraction attributes using integer mg / ppm and explicit partition evidence. Its outputs are synthetic calculations, not measured claims, ISO conformance, recycled-content certification or environmental claims.

## Standards and industry baselines

| Baseline | What it owns / demonstrates | How this profile compares |
|---|---|---|
| GS1 EPCIS / CBV 2.0.1 (CBV 2.0.0) | Standard event vocabulary, capture/query interfaces and normative validation artifacts | Use #5395 and an independent EPCIS implementation; measure semantic round-trip and loss, not a custom imitation of GS1 validation. |
| NIST IR 8536 (final, 2026-09-09) | Industry-neutral meta-framework for encapsulating, linking, querying and selectively disclosing traceability data | Map to its principles; do not claim NIST certification or replace existing sector standards. |
| W3C VC Data Model 2.0 (Recommendation) | Interoperable claims and issuer/holder/verifier model with securing mechanisms | Verify credentials with exact proof suites and trust policy; verifiability is not truth. Treat VC 2.1 Working Draft material as non-final unless its status changes. |
| IETF RFC 9943 (June 2026, Proposed Standard) | Architecture for single-issuer signed-statement transparency via verifiable data structures | Bind transparency receipts to exact statement bytes and issuer; do not treat a receipt as factual validation. |
| ISO 22095-2:2026 | Requirements/guidance for mass-balance chain-of-custody | Test geography/time system boundary, conversion factors, method-specific attribution and claim wording. |
| ISO 59040:2025 | Product Circularity Data Sheet information exchange without disclosing confidential business information | Compare disclosure utility and leakage under PCDS-style exchange; keep the underlying evidence graph owner-native. |
| NIST IR 8536 reference implementation | Described in the final report as an early-stage research/lab reference | Pin exact source, revision, license and dependencies before treating it as a runnable comparator; not production-grade by default. |

## Golden-vector benchmark

The accompanying 20-scenario corpus is a development blueprint. It has not been adjudicated as a standards gold set, and its expected outcomes are design expectations, not test results.

Report these metric families independently:

- exact source artifact / digest / schema-version preservation;
- event identity, time semantics and partial-order reconstruction;
- product / batch / lot / child-lot lineage integrity;
- material-account arithmetic closure and unresolved residual handling;
- mass-basis and conversion-factor correctness;
- attribute quantity conservation and allocation-method correctness;
- zero duplicate source/output allocation;
- issuer signature, key admission, verdict and credential-status correctness;
- transparency statement/receipt binding;
- semantic mapping loss and unsupported-field preservation;
- selective-disclosure utility and seeded-field leakage;
- cross-query differencing and composition leakage;
- correction/revocation historical reconstruction;
- throughput, p50/p95 latency, peak RSS, storage, bytes transferred and operator cost at matched workload.

There is no single aggregate score. A critical wrong-subject, invalid-signature, false-verdict, double-count, silent-loss, privacy-leakage or claim-promotion failure is a hard-gate failure and cannot be compensated by throughput.

### Proposed qualification targets — not achieved results

- 100% semantic accounting for fields in the declared supported profile;
- zero silent field loss or unsupported-field coercion;
- zero accepted invalid signature, wrong subject, wrong issuer/profile, replay, duplicate event or invalid transparency receipt in the frozen negative corpus;
- zero over-allocation of source quantity or attribute capacity;
- 100% preservation of explicit unresolved residuals and unknown measurements;
- zero promotion from schema-valid event → physical truth, signed statement → fact, balanced ledger → measured mass, or credential → legal title;
- zero seeded protected-field disclosures in the deterministic selective-disclosure corpus;
- 100% deterministic replay for fixed bytes, artifacts, versions and configuration;
- Rust/Python parity on frozen integer fixtures once Rust implementation is owner-approved.

Performance superiority must be tested only after a real independent EPCIS baseline is pinned and both sides run the same data, validator scope, hardware, cache conditions and resource budget. Report at 1k / 10k / 50k / 100k events with at least 30 trials per condition, p50/p95, throughput, RSS, CPU, errors and full environment digests.

## Local PCGOB research evidence and claim ceiling

The PCGOB v0.8 local pack was replayed from a clean extraction and reported 225 Python tests passed. That validates only the included research reference oracles and fixtures. It does not establish that those Python modules are integrated with current Mycelix main, that #3104/#3107 are merged, that EPCIS/VC/SCITT validators pass, that signatures are admitted, or that a physical supply-chain event occurred.

The aggregate disclosure oracle only detects exact linear differencing within its fixed population/metric domain. Its HMAC cohort linkage is not differential privacy or a zero-knowledge proof. The attribute engine only handles the stated conserved recycled-content mass-fraction profile. No physical measurements, supplier data, customer data or external certification were used.

## Runner-independent execution order

1. Reconcile #3104/#3107 with current main; do not consume old-base draft APIs until exact-head replay and owner review.
2. Resolve #6953's immutable exact-verdict receipt and verifier-admission design before any supply-chain path consumes a verified attestation.
3. Complete #5395 pinned raw artifact intake and official JSON Schema / JSON-LD / SHACL receipts.
4. Freeze the first 12–20 common golden vectors across #3095, #3103, #3105, #6105 and #5395; maintain a separate hidden holdout.
5. Implement a read-only composition evaluator that calls owner-native semantics; do not create a second ledger or authority runtime.
6. Add independent second-implementation round-trip tests and matched performance measurements.
7. Only after synthetic qualification, consider a consented, low-risk physical pilot with calibrated instruments and independent observers.

## Non-goals / claim ceiling

This profile is not an implementation, production deployment, NIST/GS1/W3C/IETF/ISO certification, legal opinion, product passport, physical-authenticity proof, sustainability certification, recycled-content certification, carbon-footprint calculation, or claim that Mycelix beats state of the art. It creates a precise, reviewable composition and benchmark contract over existing owners.