# DJCC Research Addendum — 29 November 2026

**Status:** Research design and proposed qualification targets; not an implementation or production qualification claim.  
**Parent:** PR #6822.  
**Related work:** #6875, #6876, #6881, #6882, #6884, #6887, #6848.  
**Primary rule:** correctness and claim scope precede performance; queued, skipped, synthetic or structurally complete records are not qualification passes.

## 1. Strategic position

DJCC is an executable decision-assurance composition layer. It does not replace source systems, authenticated query engines, transparency services, temporal databases, policy engines, authorization enforcement, execution services, physical observation systems or human adjudication.

The differentiator to demonstrate is:

> Individually valid evidence artifacts can fail to jointly justify a consequential decision. DJCC compiles the required claims into typed proof obligations, verifies their exact cross-component joins at an accepted frontier, preserves claim ceilings and exposes the minimum unresolved obligations.

Avoid claiming novelty for structured assurance cases, decision provenance, signed receipts, authenticated queries or evidence lineage by themselves. Reuse their formats and local guarantees; establish the contribution through executable composition semantics, independent oracles, counterfactual analysis and measured assurance cost.

## 2. Architectural paradigm shifts

### 2.1 Decision compilation

The primary input becomes a typed decision request, not a preassembled certificate. The compiler resolves a versioned assurance profile and creates the required typed AND/OR proof-obligation expression.

A payment, software release, procurement decision and infrastructure intervention may compile to different obligations while sharing the same verifier semantics.

The compiler must preserve:
- subject and subject version;
- requested proposition and action;
- scope and immutable action/resource denominator;
- accepted verifier frontier;
- assurance profile and trust/policy/identity/evaluator epochs;
- required claim dimensions;
- exact producer, evidence and dependency references;
- required failure-domain disclosure and warrant types.

### 2.2 Proof-obligation hypergraphs

A simple dependency graph cannot express alternative evidence paths without implicit conventions. Use a canonical typed AND/OR obligation representation.

Example:

`source_coverage AND (authority_record_A OR formal_authority_derivation_B) AND exact_action_join AND independent_outcome`

Every alternative path must retain exact subject, scope, frontier, epoch and profile bindings. A selected alternative is valid only when the complete verifier accepts it.

### 2.3 Proof-carrying warrants

Every claim marked EstablishedWithinProfile carries a typed warrant. The current six claim dimensions remain unchanged: authentication, authority, completeness, effect, independence and truth.

Warrant evidence bases are not a rank or a confidence score:
- issuer assertion;
- authenticated record;
- formal derivation;
- independent corroboration;
- direct observation;
- human adjudication.

Each warrant binds its exact claim/predicate, subject/version, scope, profile, frontier, evidence digests, provenance, assumptions, exclusions, defeaters, uncertainty bounds where applicable, and what it does not establish.

Authentication alone never warrants truth; a policy permit alone never warrants legal authority; a provider acknowledgement alone never warrants a physical effect.

### 2.4 Counterfactual assurance resilience

Consume the existing canonical failure-domain graph. Remove declared domains and channels, then recompute which claims remain established, indeterminate or unsupported.

A survivor count does not establish independence. Structural fault scenarios are not failure probabilities. Independence depends on authenticated lineage disclosure and the selected profile.

### 2.5 Recovery and minimal defeaters

#6887 defines the recovery-side problem: find the least-cost admissible replacement evidence set that restores the exact original proof obligations after a declared source/domain failure.

The dual analysis computes inclusion-minimal evidence or failure-domain cut sets that defeat an originally established claim under the declared finite model.

Keep these distinct:
- minimum evidence package for the original decision (#6882);
- minimal failure cut set that defeats the claim (#6887);
- minimum independent recovery package after failure (#6887).

Do not assume recovery sets and cut sets are mathematical complements under arbitrary resource, scope, lineage or admissibility constraints. Exact exhaustive enumeration is the oracle for small cases; SAT/SMT, BDD, branch-and-bound or MaxSAT are comparator implementations.

### 2.6 Historical and current assurance

Historical assessment bytes remain immutable at their accepted frontier. Corrections and current state changes create new assessments and explicitly invalidate affected descendants. Incremental requalification must exactly match full recomputation.

Unknown execution outcome blocks a same-scope mutation until exact reconciliation. DJCC evaluates and explains this state; the actual effect-boundary control remains owned by #6189.

## 3. Flagship experiment: locally valid, globally unjustified

Create a paired positive and adversarial package in the frozen corpus. Every local component verifier must pass in both packages.

### Positive package

- SCITT statement/receipt valid at verifier-pinned frontier.
- Decision provenance and approval signature valid.
- Cedar returns Permit for the exact requested operation.
- Query proof valid over an independently authenticated, complete source universe.
- Immutable authorized action denominator matches the executed operation digest.
- Execution acknowledgement and independently observed outcome bind to the same target, amount/units and occurrence.
- Evidence lineage satisfies the required independence profile.

Expected: the declared root claims are established within the named profile at the accepted frontier.

### Adversarial package

Keep each component-local result valid:
- receipt is valid for the statement registered;
- approval record/signature is valid;
- Cedar permits the approved request;
- query proof is sound for the committed data universe;
- execution acknowledgement is valid for the operation it actually records;
- schemas and cryptographic digests are well formed.

Introduce cross-boundary defects:
1. the committed query universe omits an eligible owner/activity, so proof soundness within that universe cannot establish the requested source-population completeness;
2. approved and executed operation identities differ in an authenticated field (target, amount/unit, action membership or occurrence);
3. purportedly independent evidence channels share a material upstream/operator/KMS/administrative failure domain.

Expected DJCC output:
- no completeness promotion;
- exact action-join mismatch and affected claim;
- independence remains Indeterminate or fails the profile;
- root claim remains not established, preserving the difference between Indeterminate and Rejected;
- all local verifier dispositions are reported separately and remain successful.

Add single-fault and two-fault ablations as well as the compound fault. Independently author the expected stage/root dispositions, six claim ceilings, reasons and unresolved-obligation set. Do not label the query proof itself unsound merely because its committed universe is incomplete.

## 4. Standards and interoperability map — checked 29 November 2026

| Work | Current status | DJCC treatment |
|---|---|---|
| ISO/IEC/IEEE 15026-2:2022 | Published International Standard | Reuse assurance-case structure; add executable obligations, exact scope/frontier and claim warrants |
| OMG SACM 2.3 | Formal, October 2023 | Read-only claim/argument/evidence crosswalk |
| OMG SACM 2.4 beta | Adopted September 2026; beta | Track changes; do not pin production conformance to beta without explicit profile |
| OMG PPMN 1.0 | Formal, September 2026; XSD/XMI artifacts published | Typed provenance/party/activity/entity crosswalk |
| RFC 9942 / RFC 9943 | Published RFCs | Reuse COSE receipt and SCITT statement/registration mechanisms |
| SCITT MMR profile -00 | Active WG Internet-Draft, 21 November 2026 | Version-pinned MMR adapter; retain empty-path/peak, index, tree-size and preimage caveats |
| SCITT decision-provenance -03 | Individual Informational Internet-Draft, 17 November 2026 | Decision/approval/action binding adapter; no claim that approval proves truth or authority |
| SCITT disclosure-evidence -08 | Individual Informational Internet-Draft, 19 November 2026 | Transformation and coverage reconciliation; retain operator-declared mappings and population limitations |
| SCITT state-comparison-binding -00 | Individual Informational Internet-Draft, 26 November 2026 | Bind production state separately from comparison state; stale comparison is not silently refreshed |
| SCITT agent-session-receipt -00 | Individual Informational Internet-Draft, 27 October 2026 | Session-chain/head-commitment adapter; require off-store anchor; signature is not computation correctness or real-world authority |

### Adapter findings

**State comparison.** The state-comparison draft places `compared_state` inside the digest-covered payload. Missing field is structural invalidity; stale comparison becomes explicitly NotEvaluated; a later comparison is a sealed revision rather than an in-place edit. `asserted_by` is self-declared and does not prove independence. Test omission, payload-external substitution, stale coercion, movement verdicts and sealed revision ancestry.

**Agent session receipts.** A hash-chained session bundle with a `chain_head` can detect truncation/rollback only when compared to an anchor outside mutable local storage. Records after the most recent anchor retain a truncation window. Map to #6816; do not duplicate the execution transcript store. Keep session provenance separate from actual authorization, policy semantics, computation integrity and independently observed effect.

**PPMN/SACM.** Use standard assurance/provenance vocabularies as interchange views. Preserve unknown/unmapped fields and identifiers. A successful structural round trip does not qualify the mapped claims.

### Primary references

- ISO/IEC/IEEE 15026-2:2022: https://www.iso.org/standard/80625.html
- OMG SACM: https://www.omg.org/spec/SACM/
- OMG PPMN 1.0: https://www.omg.org/spec/PPMN/1.0
- RFC 9942: https://datatracker.ietf.org/doc/rfc9942/
- RFC 9943: https://datatracker.ietf.org/doc/rfc9943/
- SCITT WG document status: https://datatracker.ietf.org/group/scitt/documents/
- SCITT MMR profile -00: https://datatracker.ietf.org/doc/draft-ietf-scitt-receipts-mmr-profile/00/
- SCITT state-comparison-binding -00: https://datatracker.ietf.org/doc/draft-zhao-scitt-state-comparison-binding/00/
- SCITT agent-session-receipt -00: https://datatracker.ietf.org/doc/draft-bailey-scitt-agent-session-receipt/00/

Internet-Drafts are work in progress and can change. Track exact revision, retrieval date and digest in every fixture.

## 5. Benchmark programme

Correctness gates precede performance:
- 100% positive-control acceptance;
- 100% hard-negative rejection or appropriate abstention;
- 100% kill rate for frozen safety-critical mutations;
- zero false-safe, false-absence, false-completeness, false-authority, false-effect, false-independence, action substitution, historical frontier leakage, claim-ceiling widening or same-scope retry after OutcomeUnknown;
- 100% correction-impact recall;
- exact full/incremental canonical output equality;
- 100% Go/Rust known-answer and fixture-result parity.

Measure separately:
- primitive proof generation/verification (against native specialist baselines);
- end-to-end composition assurance (same specialist outputs with and without DJCC checks);
- recovery/cut-set optimality and complexity;
- reviewer performance and interpretation;
- lifecycle acquisition and maintenance cost.

Performance targets remain hypotheses:
- at 1% sparse input changes, investigate at least 5x lower p95 requalification CPU/wall time versus full recomputation, only with exact output equality;
- workload envelope: 10,000 owners, 10 million events, up to one million dependency edges and 1,024 failure domains;
- report p50/p95/p99, confidence intervals, CPU, memory, allocations, IO/network, proof/certificate bytes, human review effort and acquisition cost.

No aggregate score can compensate for a high-consequence false-safe. Report the full assurance-cost Pareto frontier per profile and decision family.

### Matched SOTA baselines

- Cedar: same policy corpus; compare semantics/differential correctness and policy evaluation separately from decision composition.
- VeriTS/VTRQ and RFC 9162 / SCITT profiles: same authenticated query task and threat model; do not compare a primitive proof to an end-to-end decision certificate.
- DBSP / Differential Dataflow and full recomputation: same graphs and delta streams; exact correction cone and output parity first.
- Temporal databases/event logs: same valid-time/system-time/history query; do not infer authenticated causality from ordinary history.
- Conventional assurance cases and SACM/GSN representations: same source packet and claim rubric.
- AuthorizationBench/SABench-compatible subsets and #6170/#6189: distinguish task completion, policy decision, actual enforcement and collateral effect.
- Blinded expert review: same decision packets, time allowance, codebook and held-out cases.

## 6. Human assurance experiment

Use #6198 as the existing reviewer-method owner. Compare:
1. raw evidence packet;
2. conventional assurance case;
3. DJCC certificate with proof-carrying warrants, claim ceilings, defeaters and recovery obligations.

Measure exact claim-ceiling accuracy, false promotion, correct distinction between unsupported/indeterminate/rejected, missing-evidence identification, reviewer time, requests for clarification, inter-rater agreement and uncertainty intervals. Preserve disagreements. A faster review that misses a false-safe is not a win.

## 7. Current repository execution boundary

A Rust lineage-attestation encoder defect (duplicate issuer/key fields and references to an undefined context) was repaired to match the seven-reference Go encoder and shared known-answer vector.

The follow-on CI inspection found:
- Go benchmark validator compile failure from an unused local binding;
- Rust composition-test failures where fixture expectations left downstream verified stages active despite unmet completeness/authentication prerequisites;
- an independent-corroboration profile fixture removing execution/outcome dependency declarations while the verifier required fixed edges even for explicitly NotApplicable stages;
- strict Clippy failures (unused helper, needless lifetime/type complexity and collapsible conditionals).

The source repair pass addresses these items without relaxing the benchmark gates. This document does not claim the follow-on exact-head workflows passed. Only completed exact-head checks and reproducible artifacts can establish qualification.

## 8. Execution order

1. Resolve exact-head Go/Rust formatting, tests, race, vet and Clippy failures without weakening gates.
2. Freeze the 60+ byte corpus and independent oracle (#6875).
3. Run the paired flagship compositional experiment with fault ablations.
4. Implement the finite typed AND/OR proof-obligation compiler and exact small-instance optimizer (#6882).
5. Add warrants and bounded cross-language canonicalization (#6884).
6. Add minimal defeater/cut-set enumeration and independent recovery planning (#6887).
7. Add read-only SCITT/SACM/PPMN adapters and version-pinned conformance fixtures (#6881).
8. Publish matched component and composition baselines plus blinded human review results (#6848/#6198).

Labels in every release report must distinguish: implemented, structurally tested, locally tested, exact-head CI-qualified, cryptographically verified, independently corroborated, and field-validated. These are not interchangeable states.
