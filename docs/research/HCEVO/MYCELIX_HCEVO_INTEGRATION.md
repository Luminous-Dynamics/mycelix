# HCEVO ↔ Mycelix integration contract

**Status:** research/design contract; proposed v1.0 integration boundary
**Version:** 0.1-draft · 16 December 2026
**Scope:** main Luminous-Dynamics/mycelix repository; no production zome changes in this proposal.

## Decision

HCEVO is a cross-cutting evidence and accounting layer. It is not a new talent marketplace, credential authority, process-mining engine, worker-ranking system or universal social-value score. Connect existing Mycelix domain systems through versioned evidence contracts and explicit authority boundaries; do not duplicate them.

## Current repository facts inspected on main (16 December 2026)

- Craft README describes opt-in user-authored profiles, living credentials, peer attestations, job postings, apprenticeship stakes, work history and application lifecycle.
- Craft job-postings integrity defines SalaryRange { min, max, currency } and a public JobPosting. validate_job_posting currently rejects an empty title but does not validate compensation bounds or disclosure semantics.
- Craft job-postings coordinator maps supplied salary bounds to SAP; if either bound is absent, it stores 0..0 SAP. This conflates undisclosed compensation with a numeric zero-range representation.
- Craft client matching computes a score from required-skill overlap, preferred-skill overlap and education match, then sorts and filters jobs. A vitality minimum can exclude a job when candidate vitality is absent.
- Craft applications integrity has a lifecycle state machine and stores an application against a posting hash. The current JobApplication does not bind acceptance to a versioned opportunity-terms digest.
- Open draft PR #6899 proposes evidence-backed capability assurance for Praxis. HCEVO must reuse its capability-claim boundary if accepted; it must not duplicate Praxis assessment or credential issuance.

These are source observations, not claims that Craft is production-ready or legally non-compliant.

## Domain ownership

| Component | Owns | HCEVO interaction |
|---|---|---|
| Craft | Participant-authored profiles, guild pathways, opportunities, applications | Consumes versioned OpportunityTerms sidecar; may publish participant-authorized aggregate outcomes |
| Praxis | Learning, assessment contracts, observed demonstrations, capability claims | Supplies scoped evidence references; HCEVO does not grade or issue credentials |
| Identity | Identity, authorization, issuer/assessor authority | Supplies purpose-limited authority references; raw identity evidence remains private |
| Attribution | Dependency usage and contribution/reciprocity receipts | May supply scoped provenance receipts; not a worker-value score |
| Finance | Currency, settlement, treasury, time exchange, accounting | Supplies settlement observations; tokens/time credits are not silently treated as legal wages |
| Governance | Consent, authorization, disputes, appeals and policy | Governs collection, use, challenge and disclosure |
| Symthaea | Discovery, hypothesis generation and planning | May propose explanations; cannot authorize evaluation, employment decisions or mutation |
| Symtropy | Deterministic simulation and engineering evidence | May model counterfactuals; simulation is not observed outcome evidence |
| HCEVO | Task transformation, constraints, externalized burdens, productivity incidence and evidence quality | Produces bounded aggregate claims with uncertainty, provenance and challenge paths |

## Data flow and custody

    participant-authorized Craft opportunity terms
      + private, purpose-limited operational/time-use evidence
      + worker and beneficiary testimony under independent governance
      + Praxis-scoped capability references when authorized
      + Finance settlement observations with unit/legal character preserved
        -> local data-controller environment
        -> privacy/provenance review and aggregation
        -> small-cell suppression and boundary reconciliation
        -> HCEVO TTG + WTDL + OCCL + PDIL + decision record
        -> independent review and contestability
        -> optional signed, minimal claim receipt in Mycelix

Raw surveys, time diaries, applications, private credentials, process-event resource IDs, screenshots, keystrokes, audio/video and private communications must not be placed in public DHT entries or exported by default. Raw process logs remain inside the authorized controller environment. HCEVO receives only minimum authorized aggregates and provenance references.

## Separation from candidate scoring

HCEVO output must not be passed into score_job, rank_jobs, candidate eligibility, credential vitality thresholds, hiring decisions or individual compensation decisions. Prohibited candidate features include worker-reported meaningfulness/usefulness, inferred social contribution, productivity estimates, worker-voice participation, community contribution, and HCEVO confidence/risk/evidence grades.

Craft matching is an independent subsystem and should receive its own transparency, missing-data, disparate-impact, user-control and appeal audit. HCEVO does not justify expanding that ranking model.

## Versioned terms and evidence

Do not modify existing public JobPosting layout in place. Add OpportunityTermsV1 linked to posting action hash. Preserve undisclosed, explicitly unpaid, paid, mixed and not-applicable compensation states; separate ISO cash currency and pay basis from SAP, MYCEL, time and mutual-credit instruments; disclose bounded hours, schedule control, data use, algorithmic management, safety, accommodations, grievance and exit routes.

Terms are immutable by version. Application acceptance binds posting hash, terms version and digest. Changed digest requires renewed acceptance. Existing applications without sidecar remain legacy_terms_unverified; do not backfill invented terms.

Each HCEVO claim carries boundary/period, unit and numerator/denominator, source references/hashes, observed/reported/estimated/simulated/adjudicated status, counterfactual/attribution assumptions, uncertainty/missingness, stakeholder coverage, suppression, reviewer/challenge status and expiry/supersession rules.

Unknown remains unknown. Worker testimony is evidence of experience, not causal proof. Simulation is not observation. A signed receipt proves provenance/attestation, not claim truth.

## Production release gates

Approve schema/migration; resolve salary sentinel ambiguity; review matching bias/missing data; establish consent, retention, appeal and independent governance; test immutable terms acceptance/supersession; run exact-head Rust formatting/unit tests/Holochain multi-agent tests; complete independent privacy/security review and independent benchmark/field feasibility before claiming impact.

This document does not modify a zome, change entry schemas, publish worker data or claim CI qualification.
