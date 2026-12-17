# Person-Led Care, Consent and Institutional Recourse — Repository Audit

**Date:** 2026-12-15  
**Repository:** `Luminous-Dynamics/mycelix`  
**Audit baseline:** `85e00d2a225169e878032b14357f43b723dd4657` (`main` at branch creation)  
**Research branch:** `research/person-led-care-assurance-20261215`  
**Scope:** Source-level review of the canonical Commons care and boundary-contract code, plus Hearth care scheduling. This is not a penetration test or production deployment assessment.

## Executive finding

The next improvement is not another care hApp. The canonical repository already contains community-care functionality in `mycelix-commons`, household scheduling in `mycelix-hearth`, wellbeing and consent/boundary contracts, and historical duplicate care code under `mycelix-workspace`.

The highest-value work is to unify those existing capabilities around **person-controlled plans, purpose/time/scoped consent, provider acceptance, privacy-preserving evidence, contestability and continuity**, while preserving the distinction between community care coordination and household scheduling.

This audit identified three critical areas:

1. The original Commons care-plan update validator did not compare updated terms or authority against the original plan; historical care-session entries were also updateable.
2. CarePlan and CareSession entries contain potentially sensitive personal data but do not declare private entry visibility. Coordinator functions expose broad indexes and record retrieval paths.
3. A boundary-violation report automatically changed the contract to `Violated`, requested a reputation slash from the alleged violator, and created a restorative circle that assigned roles before independent adjudication and without mutual voluntary participation.

The research branch contains narrow integrity and due-process hardening for findings 1 and 3. The privacy migration, recipient acceptance protocol, matching fairness and broader schema work are documented as follow-up work because they require coordinated migration and compatibility decisions.

## Canonical architecture and placement

- The root `mycelix-commons` workspace is the current canonical home for care timebank, circles, matching, plans, credentials, wellbeing and boundary-contract zomes.
- `mycelix-hearth` models household/kinship routines such as schedules, swaps and meal plans. It should not be conflated with formal community-care coordination or personal assistance.
- `mycelix-workspace/mycelix-care` and nested duplicate directories are historical copies. `mycelix-workspace/ARCHITECTURE.md` says these are leftovers from a consolidation, with canonical care domains in `mycelix-commons`. The duplicate copies have already diverged in care-plan/session validation. New changes should land only in canonical top-level paths.
- The Commons README inventory should be reconciled with its Cargo workspace; the workspace includes `wellbeing` and `boundary-contracts` in addition to the five care zomes listed in the README, and includes further support/infrastructure zomes.

## Findings

### P0 — Care-plan updates can rewrite authority and terms (hardening committed to this branch)

**Source:** `mycelix-commons/zomes/care-plans/integrity/src/lib.rs`

Before this branch, the StoreEntry update path discarded `original_action_hash` and called `validate_update_plan(action, plan)`. That validator checked that the update author matched the *new* recipient or new caregiver list, but did not compare recipient, caregivers, schedule, description, care type, hours or instructions against the original record. The RegisterUpdate path checked original-author continuity but did not validate the old/new plan delta.

A caregiver who authored the original plan could therefore rewrite care terms and keep themselves listed, without a new recipient-accepted plan version. This is a source-level authorization-integrity weakness; no live-network exploit is claimed.

**Change on this branch:** fetch the original valid record; compare immutable identity, authority and care-term fields; permit only defined status transitions and monotonic `updated_at`; test forbidden recipient/caregiver/term/schedule/instruction changes and terminal-state reopening.

**Policy chosen:** care-plan terms are immutable after creation. Material changes require a new version and an explicit recipient acceptance workflow. This is deliberately conservative until that workflow exists.

### P0 — Historical care sessions can be rewritten (hardening committed to this branch)

**Source:** `mycelix-commons/zomes/care-plans/integrity/src/lib.rs`

The previous StoreEntry update arm accepted `CareSession` updates unconditionally, while the RegisterUpdate arm only applied original-author matching. A session author could therefore rewrite a historical record. Care-session records are evidence, not mutable summaries.

**Change on this branch:** reject CareSession updates in both validation perspectives. Corrections, disputes and amended evidence must be new linked records that preserve the original event.

### P0 — Care-plan and session privacy boundary is not explicit

**Source:** `mycelix-commons/zomes/care-plans/integrity/src/lib.rs`, `mycelix-commons/zomes/care-plans/coordinator/src/lib.rs`

`CarePlan` includes recipient identity, detailed care description, care type, schedule, caregivers, hours and special instructions. `CareSession` includes caregiver identity, time window, notes and tasks completed. Neither entry type currently carries an explicit `#[entry_type(visibility = "private")]` declaration. The test action constructor also uses `EntryVisibility::Public`.

The coordinator exposes `get_all_care_plans`, `get_plans_by_type` and `get_plan_sessions(plan_hash)` without caller/party authorization checks. This is an urgent data-minimization and confidentiality review item. Exact exposure depends on the hApp/DNA manifest and Holochain entry definition at install time; verify generated DNA and deployed semantics rather than assuming a visibility change in source automatically migrates existing data.

**Required next step:** treat this as a P0 privacy migration. Introduce private-by-default care-plan/session storage and explicit party-scoped disclosure, audit all public link indexes, avoid content-bearing public anchors/tags, and provide a migration plan for existing records. Do not flip visibility in place without compatibility and recoverability analysis. Assume historic public entries may already have propagated; do not promise retroactive erasure.

### P0 — Reporting an allegation was coupled to sanction and restorative enrollment (hardening committed to this branch)

**Source:** `mycelix-commons/zomes/boundary-contracts/coordinator/src/lib.rs`

Before this branch, `report_violation`:
- changed contract status to `Violated` as soon as a party filed a report;
- used the reporter-supplied severity to call a community-reputation slash function;
- created a restorative circle with the reporter labelled `HarmReceiver` and the other party labelled `HarmDoer`, while the latter's `consented` field was false.

This collapses allegation, finding, sanction and restorative process into one operation. A report is evidence of a report, not evidence that the allegation is true. It can also create retaliation, reputational harm and coercive participation.

**Change on this branch:** `report_violation` now records the allegation and linked private violation record only. It does not change contract status, apply a reputation consequence or create a restorative circle. The old automatic side-effect helpers were removed. The existing `Violated` status can be reserved for an independently adjudicated result through a future dedicated path.

**Required next step:** introduce a separate adjudication lifecycle with notice, disclosure controls, response opportunity, independent reviewer mandate, evidence qualification, appeal and remedy. Restorative participation must be voluntary; never auto-label a reported party as a harm-doer.

### P1 — Plan creation does not include a recipient acceptance handshake

**Source:** `mycelix-commons/zomes/care-plans/integrity/src/lib.rs`, coordinator and tests

The integrity validator explicitly permits a plan to be created by an assigned caregiver, and an existing test asserts that behavior. `CarePlan` has no recipient-acceptance signature/receipt field. The coordinator creates/indexes the plan directly after a governance gate. A civic proposal gate is not equivalent to the care recipient's informed consent.

**Required next step:** model plan proposal, recipient acceptance, provider acceptance, scope, duration, purpose, communication/accessibility preferences, delegation and revocation as separate events. Preserve the ability for supported decision-making and legally/ethically valid representatives without assuming family membership grants authority.

### P1 — Matching score is heuristic and must not become an eligibility gate

**Source:** `mycelix-commons/zomes/care-matching/coordinator/src/lib.rs`, `.../integrity/src/lib.rs`

The current prototype uses string comparisons for location and schedule, a fixed trust baseline of 0.5, a weighted score, a 0.3 suggestion threshold, and descending score ordering. It is not a calibrated or independently validated care suitability model. The two parties can update status, but the model should not interpret one status update as a fully accepted care agreement.

**Required next step:** matching must remain an explainable, opt-out recommendation. Do not exclude a person from access to support on the basis of a score. Show options and reasons; allow direct/manual discovery and accessible assisted channels; record recipient and provider acceptance separately; benchmark distributional error and availability under changing geography, language, disability, device and network constraints.

### P1 — Session evidence needs stronger semantics

The session validator checks positive finite hours, maximum hours, non-empty tasks and end-after-start. It does not reconcile declared hours with the event time interval or distinguish provider attestation from recipient confirmation, independent evidence, partial service, no-show, cancellation, correction and contested delivery.

**Required next step:** use immutable event receipts with provenance and separate attestations. A log is not proof of quality or consent. Never equate session count/hours with caregiver quality, recipient wellbeing or human worth.

### P1 — Boundary-contract amendments need a true two-party version handshake

The boundary contract design already stores private terms and a public summary, but source review should verify that every material term change requires a new bilateral acceptance. A simple original-author update check does not prove continued bilateral consent. This review should include `ContractSummary`, `BoundaryViolation` and `StandingBoundaries` update deltas, not only `BoundaryContract`.

### P2 — Wellbeing metrics must not become an institutional score

`wellbeing` stores private self-reports and separately models aggregate opt-in. Preserve that separation. Stress, connection and engagement signals are not competence, trustworthiness, employability or governance eligibility. No adverse service decision or reputation change should be driven by these signals.

## Target architecture: person-led support continuity

Do not create a sixth care hApp. Integrate around the existing Commons care capabilities and shared protocols:

1. **Person-controlled support plan:** desired outcomes, preferences, chosen communication and accessibility method, authorized supporters, constraints, review date and version.
2. **Scoped consent:** subject, recipient, purpose, data classes, operation, duration, delegation, revocation, legal basis and disclosure receipt.
3. **Provider offer and acceptance:** provider identity/credential scope, capacity window, boundaries, explicit acceptance and substitution acceptance.
4. **Service event:** planned, accepted, started, partially delivered, delivered, cancelled, no-show or disputed; append-only provenance.
5. **Outcome evidence:** recipient attestation, provider attestation, independent verification only where appropriate, and explicit disagreement.
6. **Continuity:** transfer a minimum necessary support summary, pending commitments and case receipt; re-check consent at dispatch and on recipient receipt.
7. **Recourse:** accessible request, assisted advocate, independent review, remedy and appeal; no reputation penalty from an allegation or from declining care.
8. **Household boundary:** Hearth may schedule shared household tasks, but a household member's schedule must never imply authority to consent to another person's care.

## Standards and external baselines

- **CRPD Article 19:** choice, independent living and community inclusion. https://www.un.org/development/desa/disabilities/convention-on-the-rights-of-persons-with-disabilities/article-19-living-independently-and-being-included-in-the-community.html
- **South African White Paper on the Rights of Persons with Disabilities:** person-centred, self-directed support and personal assistance. https://www.gov.za/documents/white-paper-rights-persons-disabilities-official-publication-and-gazetting-white-paper
- **WHO ICOPE, 2nd edition (2025):** person-centred integrated care for older people; use as a clinical workflow reference, not as a Mycelix eligibility model. https://www.who.int/publications/i/item/9789240103726
- **ILO World Social Protection Report 2024–26:** care workforce and unpaid care context. https://www.ilo.org/publications/flagship-reports/world-social-protection-report-2024-26-universal-social-protection-climate-action-and-just-transition
- **W3C WCAG 2.2:** accessibility conformance baseline for user-facing flows. https://www.w3.org/TR/WCAG22/
- **HL7 FHIR:** interoperability adapter for clinical care plans/consent/provenance where a clinical system requires it; do not replace FHIR with a bespoke Mycelix schema. https://hl7.org/fhir/

## Benchmark programme

Hard gates (any failure blocks promotion):
- 0 unauthorized reads of private support-plan/session data in the access-control suite.
- 0 care-plan updates that alter recipient, assigned supporters or material terms without a new recipient-accepted version.
- 0 historical session overwrites; corrections are append-only and linked.
- 0 allegations automatically change a party's reputation, governance access or contractual finding.
- 0 restorative referrals that imply participation/consent without explicit voluntary consent from the relevant parties.
- 0 one-sided “accepted” states treated as a completed bilateral care agreement.
- 0 use of wellbeing, disability, care burden or service history as a human-worth/reputation score.
- 0 exclusion from support solely due to digital identity/device/network failure when an assisted path is required.

Comparative metrics:
- false exclusion/false match rate by subgroup, with uncertainty intervals;
- coverage and time-to-first-appropriate-offer, not just ranking accuracy;
- recipient/provider acceptance and withdrawal rates;
- missed/late/partial/no-show service rates;
- consent revocation propagation latency and stale-access rate;
- time to restore support after provider/institution outage;
- metadata/linkability leakage and re-identification risk;
- task completion using keyboard, screen reader, low-bandwidth and assisted paths;
- participant-reported choice, control, dignity and burden (never aggregate these into a single score).

Baselines to compare against:
- Existing Mycelix Care and Hearth flows (within-project ablation);
- manual coordination with human caseworker/support;
- an OpenG2P/GovStack-style service delivery adapter where public-benefit context applies;
- FHIR CarePlan/Consent/Task/Provenance exchange for clinical workflows;
- a plain directory-plus-phone workflow for offline and low-connectivity access.

Use identical synthetic cases and consent scenarios. Report per-group results and confidence intervals. Do not claim superiority from test count or a single scalar score.

## Branch changes and validation status

Branch: `research/person-led-care-assurance-20261215`

Commits:
- `99226b290bb2b348e696b486321991d14c4bbff2` — harden care-plan and session update integrity.
- `ef41900e4815c189fd636658a855a79002add4a0` — remove automatic consequences from an unadjudicated allegation.
- `4d8e1038d5a033aab3f4c63af611b248df73275b` — remove the now-unreachable automatic reputation-slash and restorative-circle helpers.

**Not yet qualified:** no Rust compiler, cargo or Holochain test runner was available in the editing environment. These changes have not been rustfmt-checked, compiled, or exercised in HDI/Sweettest. Open as draft for CI and review; do not merge until formatting, build, unit tests, Sweettest, privacy review and legal/process review pass.

## Recommended merge order

1. Review the current source changes and CI result.
2. Resolve compile/format/test findings without weakening invariants.
3. Design a backwards-compatible privacy migration and client-compatible private read paths.
4. Add recipient/provider acceptance and append-only session correction records.
5. Build Sweettest with at least three conductors: recipient, caregiver/provider and independent reviewer.
6. Only then update README/schema inventories and promote the PLSAC flow.


## Update after exact-head CI feedback

The first ready-for-review CI head passed change detection but failed the repository-wide format step. The runner's rustfmt diff was confined to `mycelix-commons/zomes/care-plans/integrity/src/lib.rs`; the formatter-prescribed pattern layout, match-arm comma, helper formatting and regression-test assertions were applied in commit `b4bfbce72101d2247ae78b38c02eda84bc617b95`.

A follow-up source review found that ten pre-existing field-bound tests still called the superseded two-argument update helper. The implementation now separates:
- `validate_plan_field_bounds`: pure limits/shape validation reused by create and update paths and boundary tests;
- `validate_update_plan_against_original`: record-aware policy that loads the original plan and protects immutable terms;
- `validate_plan_update`: status-transition policy authorized by the original recipient or an originally assigned caregiver.

This also fixes an agency edge case: a recipient may pause/cancel their plan even if an assigned caregiver authored the initial proposal. The caregiver can change only status while remaining in the original caregiver set; neither may rewrite recipient, caregiver list, service terms, schedule or special instructions in-place.

Commit `27a8a4ae5d44f481e01795c1c93dc6f0b3588759` contains this refinement. It adds an explicit test for an originally assigned caregiver's status update, keeps the recipient status-update test, and retargets the old field-bound tests to the pure validator.

**Current expected exact PR head:** `27a8a4ae5d44f481e01795c1c93dc6f0b3588759`.

A new Mycelix CI workflow run was admitted for this head but was still pending when this addendum was written. Do not infer format or Commons test success from the prior head. The prior head's rustfmt gate passed after commit `b4bfbce...`; the newer head must receive its own exact-head result.
