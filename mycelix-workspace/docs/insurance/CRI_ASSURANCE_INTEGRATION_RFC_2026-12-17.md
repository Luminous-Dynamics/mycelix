# CRI / Mycelix Insurance Assurance Integration RFC
**Date:** 2026-12-17  
**Status:** Research proposal; no production behavior changes  
**Target:** Mycelix Health insurance integration, with reusable CRI assurance contracts

## Executive summary

This RFC proposes integrating Common Risk Infrastructure (CRI) as an assurance layer around Mycelix's existing insurance-related interfaces. It does **not** propose a second insurance ledger, identity system, consent system, or governance system.

The first repository audit found an important implementation boundary:

- The TypeScript Health SDK exposes `register_insurance_plan`, `get_patient_insurance`, and `submit_claim` calls against an `insurance` zome.
- Repository-wide code search for `register_insurance_plan` found the SDK client and its tests, but did not find a matching Rust `#[hdk_extern]` implementation in the indexed results.
- The repository's `ECOSYSTEM_STATUS.md` explicitly warns that its status table is stale (last verified 2026-03-18) and should not be treated as current implementation proof.

This is an **integration-contract verification gap**, not proof that the zome is absent. Before changing SDK behavior, locate the actual DNA/zome manifest, integrity types, coordinator handlers, and any submodule or generated source not covered by code search.

## Repository evidence inspected

Repository: `Luminous-Dynamics/mycelix`  
Default branch observed: `main`  
Inspected source paths:

- `mycelix-workspace/sdk-ts/src/integrations/health/client.ts`
- `mycelix-workspace/sdk-ts/src/integrations/health/index.ts`
- `mycelix-workspace/ECOSYSTEM_STATUS.md`

The SDK currently sends these calls:

| SDK operation | Zome function |
|---|---|
| `registerInsurancePlan` | `insurance.register_insurance_plan` |
| `getPatientInsurance` | `insurance.get_patient_insurance` |
| `submitClaim` | `insurance.submit_claim` |

The SDK payloads currently use broad structural types and permit arbitrary additional fields. The plan payload includes `matl_trust_score`. This RFC treats that field as a design-review item, not evidence that MATL currently controls underwriting.

## Critical semantic separation: trust is not insurability

MATL / reputation / governance trust must not silently become an underwriting variable, coverage eligibility criterion, premium factor, fraud conclusion, or claim-payment gate.

These are distinct questions:

1. **Identity and authority:** who is acting, and are they authorized?
2. **Epistemic confidence:** how well-supported is a piece of evidence?
3. **Actuarial risk:** what is the estimated distribution of insured loss under a declared model?
4. **Contractual entitlement:** what does the authoritative policy promise for this event?
5. **Governance legitimacy:** was a collective decision made through the authorized process?

A high trust score does not prove low expected loss. A low trust score does not prove fraud or invalidate a policyholder's contractual rights. Any use of reputation in insurance must be explicitly justified, legally reviewed, independently validated for discrimination, and prohibited from replacing evidence or contract terms.

## Proposed architecture

CRI should provide deterministic, vendor-neutral assurance contracts. Mycelix remains the authority for identity, consent, provenance, governance, and rights; CRI supplies insurance-domain state and evaluation semantics.

### 1. Contract snapshot

An immutable, content-addressed policy snapshot should identify:

- policy and product identifiers;
- jurisdiction and line of business;
- version and endorsement chain;
- effective-time interval and record-time;
- covered interests, limits, deductibles, exclusions, waiting periods, sublimits;
- authoritative source artifact digests;
- issuer signature and verification status.

Temporal resolution must be bitemporal. An unverified endorsement that could apply to the loss must block a definitive coverage conclusion; it must not silently fall back to a prior version.

### 2. Claim components, not one opaque claim status

Represent each material loss component independently, with links to the parent claim:

- asserted loss and requested amount;
- coverage clause and policy snapshot;
- evidence references and provenance;
- evidence state: supported, contradicted, missing, stale, or unresolved;
- decision state and reasons;
- authorized reviewer and review route;
- payable amount, reserve, payment status and reconciliation receipt.

An independently established component may become eligible for partial settlement only when policy terms, law, aggregate limits, authority, and operational controls permit it. A component's dispute must not be silently propagated to unrelated components.

### 3. Non-compensatory rights gates

Do not collapse correctness, rights, and process into one weighted score. The following are hard gates:

- no unauthorized policy mutation or payment;
- no adverse decision based only on a model score;
- no claim closure while a required appeal/review process is open;
- no definitive coverage conclusion while a potentially applicable policy version is unverified;
- no use of reputation as a proxy for truth, fraud, or actuarial risk;
- every adverse decision must carry a reasoned notice artifact and a valid review route;
- every payment must bind to a verified decision, policy snapshot, amount, currency, payee authorization, and idempotency key.

### 4. Evidence privacy and portability

Use selective disclosure and purpose-bound access. Do not place raw medical records, bank details, or identity documents in broadly replicated records. Store encrypted artifacts under an appropriate data controller and access regime; replicate only minimum necessary commitments, references, consent proofs, and audit events. Revocation must prevent future access where technically and legally possible without pretending it erases already disclosed data.

### 5. Independent decision receipt

A receipt should allow a separate verifier to reconstruct:

- policy snapshot digest;
- rule-set and evaluator version;
- evidence references and digest verification results;
- component-level findings;
- decision and amount calculation trace;
- human authority/review attestations;
- notice and appeal status;
- payment authorization and reconciliation.

A hash chain alone does not establish truth, source authenticity, time accuracy, or completeness. Receipts need source authentication, trusted time where required, key lifecycle/revocation, and independent audit.

## Paradigm shift: from claims processing to obligation assurance

The core object should be an **obligation state machine**, not merely a claim status field.

A claim creates assertions about loss. The policy and law determine potential obligations. Evidence changes what is known about those assertions; it does not rewrite the contract. Authorized adjudication resolves the covered amount; payment execution discharges an obligation; appeals and later evidence may reopen only the legally permitted parts of the state.

Keep three layers separate:

- **Epistemic:** what is known, unknown, contradicted, and by whom?
- **Normative:** what is owed under the policy and applicable law?
- **Operational:** what has been reserved, authorized, paid, recovered, or reconciled?

This separation prevents an uncertain fact from being treated as a discretionary reduction of a contractual right.

## Benchmark programme

Every comparison must use the same frozen cases, policy versions, evidence, adjudication rubric, and baseline implementations. Report confidence intervals and subgroup results; publish all failures and abstentions.

| Track | Metrics | Initial qualification target |
|---|---|---|
| Policy reconstruction | Exact snapshot and endorsement resolution | 100% on deterministic fixtures; abstain on unresolved applicable versions |
| Claim composition | Exact rule vector; decision + amount accuracy | Beat matched baselines; no unsupported extra rules |
| Evidence integrity | Source authenticity, digest, lineage, contradiction handling | 100% traceability for material evidence |
| Due process | Notice completeness, appeal access, time-to-review | 100% required artifacts; zero silent closure |
| Partial settlement | Unrelated-component blocking, limit aggregation, duplicate payment | Zero unauthorized or duplicate payments in adversarial tests |
| Fairness | Calibration, error, premium burden, access and appeal outcomes by subgroup | No single fairness scalar; publish Pareto frontier and sample sufficiency |
| Causal prevention | Randomized/credible quasi-experimental effect, overlap, sensitivity, spillovers | No causal claim without design/assumption disclosure |
| Network prevention | Direct, within-network, cross-network effects | Design-based inference where assignment permits; sensitivity to exposure-map misspecification |
| Parametric cover | Weighted basis risk, tail underpayment, payout cost, affordability | Compare at matched expected payout/premium budget |
| Reinsurance/liquidity | Chronological exhaustion, reinstatement, recovery lag, counterparty dependence | Reproduce treaty cash flows and stress tests with independent actuarial review |
| Portability | Semantic field fidelity, consent scope, replayability | 100% critical-field fidelity; no excess disclosure |

Targets above are proposed qualification gates, not achieved results or external SOTA scores.

## Research priorities for CRI v1.3

1. **Network interference under uncertain graphs:** compare exposure mappings, local network causal models, partial identification, and design-based estimators. Stress hidden edges, interference radius misspecification, noncompliance, network churn, and cross-jurisdiction dependencies.
2. **Fair prevention-dividend allocation:** distinguish intervention costs, direct benefits, spillover benefits, ability to pay, structural vulnerability, and free-riding. Compare equal-share, contribution-based, benefit-based, and constrained Shapley-style allocations; report who gains/loses and sensitivity to graph assumptions.
3. **Obligation-state verification:** property-based and model-based tests for policy-version conflicts, component-level adjudication, partial settlement, appeal, reopening, subrogation, and payment idempotency.
4. **Reinsurance cash-flow network:** model treaty attachment/exhaustion, reinstatements, aggregate limits, hours clauses, collateral, disputes, recovery haircuts, counterparty default, and timing. Keep ultimate net loss separate from liquidity.
5. **Cross-vendor replay:** define an adapter contract for core claims systems. CRI should verify exported decision receipts without becoming the system of record.

## Research references

- Lu, Shi & Ding (2026), “Estimating within-cluster and between-cluster spillover effects in randomized saturation designs,” *Social Networks* 87, 24–34. DOI: https://doi.org/10.1016/j.socnet.2026.04.015
- “The local approach to causal inference under network interference” (2026), *Quantitative Economics* 17(1), 173–199. DOI: https://doi.org/10.3982/QE2484
- “Fairness-aware insurance pricing: A multi-objective optimization approach” (2026), *Journal of Risk and Insurance* 93(4), 1106–1151. DOI: https://doi.org/10.1111/jori.70078
- Albrecher & Loisel (2026), “The insurance of climate-related physical risks: challenges and opportunities for actuaries,” *European Actuarial Journal* 16, 687–716. https://doi.org/10.1007/s13385-026-00462-x
- Gao, Yang & Liu (2026), “Managing basis risks in weather parametric insurance: a quantitative study of diversification and key influencing factors,” *The Geneva Papers on Risk and Insurance*. https://doi.org/10.1057/s41288-025-00360-5

## Acceptance criteria before implementation

- [ ] Locate and inspect the authoritative Health DNA manifest and insurance integrity/coordinator zome source.
- [ ] Confirm each SDK function maps to an exported coordinator function and matching payload type.
- [ ] Determine whether `matl_trust_score` is persisted, consumed, ignored, or merely passed through; remove or quarantine it from any underwriting/claims decision path unless explicitly justified and separately authorized.
- [ ] Add negative tests for unauthorized access, stale/retroactive endorsements, missing/contradictory evidence, policy limit aggregation, duplicate submissions/payments, appeal-open closure, and trust-score misuse.
- [ ] Verify consent and privacy boundaries for all insurance/health-data crossings.
- [ ] Run targeted Rust/TypeScript tests and exact-head CI; queued/skipped checks are not passes.
- [ ] Obtain independent actuarial, privacy, legal, and consumer-protection review before any pilot.

## Non-goals

- No new parallel identity, consent, governance, evidence, or mutual-pool ledger.
- No automatic denial, fraud accusation, repricing, or policy amendment by Symthaea or a statistical model.
- No claim that synthetic benchmark performance establishes real-world superiority.
- No production insurance, payment, solvency, or regulatory certification from this RFC.



## Follow-up repository and literature audit (2026-12-17)

### Health DNA manifest boundary

The unified hApp manifest at `mycelix-workspace/happs/happ.yaml` declares the Health role and points its DNA path to `./health/dna/health.dna`. The manifest is a packaged DNA reference; it does not itself expose the source zome manifest. Guessed source paths under `mycelix-workspace/happs/health/` and `mycelix-workspace/mycelix-health/` did not resolve through the GitHub contents API. The authoritative source path therefore remains to be located (potentially a differently named workspace crate, generated artifact, or submodule). This strengthens the need to verify the complete SDK → coordinator → integrity DNA contract before treating the TypeScript methods as implemented end-to-end.

### New research implications

1. **Do not hard-code one network exposure map.** The 2026 local approach to causal inference under network interference uses local network configurations and explicitly addresses sensitivity to misspecified reference groups/exposure mappings. CRI v1.3 should compare the current four-neighbour exposure map with local-configuration estimators, alternative radii, hidden-edge stress, and partial-identification bounds. A single correctly specified toroidal fixture is only a unit test.
2. **Fairness is a Pareto problem, not a scalar.** The 2026 multi-objective insurance pricing paper jointly studies predictive accuracy, group fairness, individual fairness and model-based counterfactual sensitivity. It cautions that formal counterfactual fairness requires strong causal assumptions and unobserved counterfactuals. CRI should publish Pareto frontiers, subgroup calibration, premium burden, access and error metrics separately; it must not collapse them into a single "fairness score".
3. **Parametric climate cover must be peril-specific.** The 2026 climate physical-risk actuarial survey warns against off-the-shelf aggregate climate indices for specific peril pricing because aggregation can blur peril signals and relationships can change over time. CRI's parametric benchmark should use peril-specific hazard variables, exposure geometry, local validation and explicit basis-risk distributions, not generic climate scores.

### Competitive positioning update

Generic agentic claims workflows, AI summaries, grounded citations, fraud analytics and audit traces are now ordinary vendor capabilities, not sufficient differentiation. Duck Creek's 2026 claims release, for example, advertises AI summaries, claims intelligence integrations and straight-through processing. Industry analysis also reports that agentic execution remains constrained by data fragmentation, legacy systems, and the need for controlled access and human oversight.

CRI's defensible hypothesis is narrower and testable: **independent, cross-vendor verification of policy-version integrity, rights, evidence, obligations, appeals, payments and outcomes**, with portable receipts that do not depend on the incumbent platform's own audit database.

Additional references:

- "The local approach to causal inference under network interference" (2026), *Quantitative Economics* 17(1), 173–199. https://doi.org/10.3982/QE2484
- "Fairness-aware insurance pricing: A multi-objective optimization approach" (2026), *Journal of Risk and Insurance* 93(4), 1106–1151. https://doi.org/10.1111/jori.70078
- Albrecher & Loisel (2026), "The insurance of climate-related physical risks: challenges and opportunities for actuaries", *European Actuarial Journal* 16, 687–716. https://doi.org/10.1007/s13385-026-00462-x
- Duck Creek, 2026 Claims Systems vendor recognition and product capability summary: https://www.duckcreek.com/resource/press-releases/duck-creek-wins-third-consecutive-xcelent-award-in-celents-claims-systems-vendors-report/
- PwC / ISG, Guidewire Services Ecosystems Quadrant Report (October 2026): https://www.pwc.com/gx/en/about/analyst-relations/pwc-guidewire-services-2026.pdf

