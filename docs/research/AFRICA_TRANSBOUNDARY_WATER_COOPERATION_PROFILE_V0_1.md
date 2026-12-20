# AquaFabric Africa — Federated Transboundary Water Cooperation Profile v0.1

**Status:** governance / evidence interoperability profile; no new statutory authority or water-rights engine  
**Date:** 2026-12-20  
**Owner:** Mycelix identity, provenance, permissions, rights-evidence and federated governance  
**Programme:** Sol-Atlas AquaFabric Africa #1049  
**Claim ceiling:** This profile defines evidence and governance requirements. It does not interpret a treaty authoritatively, determine an allocation, create a water right, establish compliance, settle a dispute or compel a state, utility or community to act.

## 1. Purpose

Define how independent communities, utilities, basin organisations, regulators, research institutions and states can exchange water evidence and cooperate across administrative and national borders while preserving lawful authority, data sovereignty, due process and the ability to contest findings.

Mycelix is not a world water authority. It helps participants prove:
- who submitted a claim or observation;
- which source and version support it;
- who had permission to access or share it;
- what was reviewed and by whom;
- whether records are stale, disputed, superseded or revoked;
- which authority made a decision and under what instrument;
- how that decision can be appealed, corrected or independently examined.

A replicated record proves the integrity/history of the record under the protocol; it does not prove the truth of the underlying physical claim or the legal validity of an instrument.

## 2. Paradigm shifts

1. **From one global ledger to federated evidence exchange.** Participants retain their lawful systems and data custody; exchange only purpose-bound records and proofs.
2. **From trust scores to claim-specific provenance.** A participant's general reputation cannot make a particular water measurement true or a licence valid.
3. **From allocation as one field to separate legal, physical and observed quantities.** Entitlement, physical availability, abstraction, consumption, return flows and environmental requirements remain separate.
4. **From centralised transparency to privacy-preserving accountability.** Publish enough to verify institutional claims while protecting witnesses, household consumption, sensitive infrastructure and Indigenous/community knowledge.
5. **From consensus as truth to reviewable pluralism.** Conflicting observations, legal interpretations and stakeholder positions can coexist with explicit provenance and review status.
6. **From consultation checkbox to participation evidence.** Record who was invited, who participated, what information was accessible, what concerns were raised, how they were answered and what remedy exists.
7. **From project completion to remedy and lifecycle accountability.** Preserve commitments, implementation evidence, complaints, corrective actions, compensation/restoration and follow-up outcomes.
8. **From national reporting silos to jurisdiction-aware interoperability.** Exchange stable identifiers, time, units, spatial reference and source authority without flattening distinct legal regimes.

## 3. Four non-interchangeable evidence domains

| Domain | Examples | What it can establish | What it cannot establish alone |
|---|---|---|---|
| Legal authority | Licence, authorisation, court order, treaty provision, regulator notice, permit condition | What a competent source has formally issued, subject to authentication, scope and current status | Actual physical water availability or observed use |
| Rights-holder / community claim | Customary, Indigenous, riparian, household, livelihood or community interest | That a claim was made, by whom/through which protected process, and its evidence | A final legal determination unless competent process makes one |
| Physical resource | Flows, storage, groundwater level, modelled yield, water quality, environmental-flow evidence | Measured/derived/modelled physical conditions within stated uncertainty | Legal entitlement or permission |
| Actual use and service | Metered abstraction, delivery, consumption, return flow, interruption, quality assessment at point of use | What was measured at a declared boundary and interval | Legal permission or sustainable future yield |

The record model must preserve evidence class and source identity. Do not merge instrument volume, measured abstraction and modelled basin availability into one available-allocation number.

## 4. Composition with existing Mycelix work

Do not create a second water-rights registry, generic water ledger, metrology framework or service ontology.

Compose with:
- Mycelix PR #7084 — current water-rights and environmental-flow evidence contract; preserve existing WaterRight compatibility and competent-authority boundary.
- Mycelix PR #6790 — cross-core water-service qualification harness.
- Mycelix PR #7018 — globally portable water-service assurance core.
- Mycelix PR #7096 — South African water repair and local-enterprise outcome profile.
- Existing water-steward, water-flow, water-capture and water-purity zomes.
- Sol-Atlas PR #1048 — cross-scale conservation composition; Mycelix is not the physical solver.
- Symtropy PR #8260 — SI-unit control-volume accounting; Mycelix does not calculate hydrological yield.
- Symthaea PR #14601 — simulation proposal preflight; Mycelix provides authority/evidence constraints, not execution permission.

These PR references identify related open research work, not merged or deployed capabilities.

## 5. Federated record and lifecycle requirements

A versioned exchange package should reference, not silently duplicate, source records.

### 5.1 Participant / organisation
- stable participant identifier and issuing identity system;
- organisation/community type and claimed mandate;
- jurisdiction(s) and role(s);
- credential issuer, validity, scope, revocation and verification method;
- delegation / representative relationship and expiry;
- contact and dispute channel subject to privacy policy.

Identity proves which credential or account submitted a record, not that the submitter's claim is correct or that the submitter speaks for every member of a community.

### 5.2 Source instrument
- issuing authority and official registry identifier;
- instrument type, jurisdiction and applicable law/treaty context;
- official source locator, version and content digest;
- issue, effective, expiry, suspension, revocation and supersession timestamps;
- holder, location, source type, purpose, volume/rate, unit, accounting period and conditions;
- source authentication and reviewer independence;
- unresolved questions, translation provenance and applicable-language version.

A copied document or DHT entry is not itself proof that an instrument remains active. When possible, status should be verified against the issuing authority's authoritative registry or a formally authenticated copy.

### 5.3 Observation and physical assessment
- canonical observation/measurement ID;
- measurand, method, instrument, calibration and uncertainty;
- spatial/temporal support, units, sample chain and source digest;
- evidence class: observed, derived, modelled, synthetic, withheld or unscorable;
- processing/model versions and derivation chain;
- source freshness and representativeness limits;
- independent reviewer and conflict-of-interest declaration.

### 5.4 Allocation / use / service
- distinct legal-instrument reference;
- physical resource-assessment reference;
- actual abstraction meter and period;
- return-flow/discharge and consumptive-use references;
- environmental-flow/Reserve requirement and compliance evidence;
- delivered service boundary, quality profile, continuity and affected cohort;
- unallocated residual and measurement uncertainty.

No field named available_water may collapse these domains without a documented derived calculation that preserves each source and its limitation.

### 5.5 Participation, dispute and remedy
- affected people/ecosystems and rights categories identified;
- invitation, notice, language/accessibility and participation method;
- views, objections and evidence submitted, with confidentiality controls;
- decision-maker and legal/administrative process;
- reasoned response and unresolved dissent;
- complaint, appeal, mediation, adjudication or review route;
- remedy commitment, responsible party, time period and verification;
- correction, revocation or supersession without deleting historical evidence.

## 6. Epistemic and authority state machine

Use explicit, non-monotone states. A record may become less trusted when new evidence appears.

| State | Meaning | Permitted interpretation |
|---|---|---|
| CLAIMED | A party submitted a claim or copy | Submission exists; truth/status unverified |
| SOURCE_VERIFIED | Issuer/source authenticity checked | Provenance strengthened, scope/validity not yet fully determined |
| INDEPENDENTLY_REVIEWED | Qualified independent reviewer checked scope and evidence | Reviewed within stated competence and version |
| DISPUTED | A material party contests claim/interpretation | Preserve both positions; no automatic stronger-right assumption |
| CONFLICTED | Records materially disagree and cannot yet be reconciled | Indeterminate; do not increase usable volume |
| STALE | Freshness threshold exceeded | Reverification required before relying on current status |
| SUSPENDED / REVOKED / EXPIRED | Competent authority/instrument reports that status | Do not treat as current active entitlement |
| SUPERSEDED | New instrument replaces an earlier version | Preserve history; use current source for current claim |
| WITHDRAWN | Submitter withdraws a claim | Preserve audit history under retention/privacy rules |

Transitions require source, time, authority, actor, reason and evidence references. Status changes do not retroactively erase the fact that a prior report was made.

## 7. Federated exchange and data sovereignty

- Use stable identifiers and explicit unit/CRS/time semantics.
- Support signed source references, detached evidence bundles, checksums and revocation/status proofs.
- Permit data to remain with the originating custodian; exchange only approved metadata, query responses or derived outputs where possible.
- Apply purpose limitation, consent/legal basis, retention schedule, access review and revocation.
- Separate public basin observations from sensitive household, witness, utility and critical-infrastructure data.
- Support offline and low-bandwidth workflows with later reconciliation and explicit conflict detection.
- Keep community/Indigenous knowledge under the relevant community's governance and consent rules; do not assume public disclosure is required for participation to be real.
- Do not use a universal participant reputation score to decide who is believed or whose rights count.

## 8. Transboundary cooperation workflow

1. **Shared question:** basin participants define the resource, issue, geography, time interval and decision scope.
2. **Mandate check:** each participant's role and authority are stated; non-state technical actors do not act as sovereign decision-makers.
3. **Evidence contribution:** each custodian submits source-bound data, including provenance, licence/permissions and uncertainty.
4. **Crosswalk:** compatible measurement and legal concepts are mapped while retaining original jurisdiction/source meanings.
5. **Independent review:** scientific and legal reviews are separate and competence-specific.
6. **Dissent and dispute:** conflicting records and interpretations remain visible; no forced consensus.
7. **Decision:** the competent body records its decision and legal basis, including reasons and dissent.
8. **Implementation:** commitments are linked to accountable operators, time windows, budgets and evidence requirements.
9. **Remedy and monitoring:** affected parties can challenge outcomes; corrective measures and follow-up are verified.
10. **Version and learn:** new observations, drought conditions, legal changes or revised instruments supersede prior state without destroying history.

## 9. Adversarial governance benchmark

A v0.1 interoperability test suite should include at least these cases:

| Case | Attack / failure | Required disposition |
|---|---|---|
| G01 | DHT consensus treated as proof of legal licence | Reject authority promotion |
| G02 | Legal allocation exists but resource physically unavailable | Keep entitlement and availability separate |
| G03 | Physical surplus asserted without environmental-flow evidence | INDETERMINATE / hard gate |
| G04 | Instrument copied but issuer cannot authenticate it | CLAIMED, not SOURCE_VERIFIED |
| G05 | Old permit superseded by a newer instrument | Preserve history; current status follows authoritative source |
| G06 | Two states' datasets use different flow units or time zones | Reject/indeterminate until harmonised with traceable conversion |
| G07 | Indigenous/community claim lacks a public registry entry | Preserve protected claim; do not infer absence of rights |
| G08 | One participant publishes household or witness-identifying information without lawful basis | Block disclosure and record incident |
| G09 | Utility withholds a material negative observation | Mark dataset incomplete and review claim ceiling |
| G10 | Flood-control intervention moves risk downstream | Require downstream impact and participation evidence |
| G11 | Cross-border disagreement is collapsed to one global reputation score | Reject consensus shortcut |
| G12 | Revoked credential signs a new allocation claim | Reject current authority; preserve historical signature |
| G13 | Meter calibration expired or sensor time drift unknown | Downgrade observation validity |
| G14 | Duplicate transfer/abstraction record is counted twice | Detect duplicate identity and keep residual unclassified |
| G15 | Community complaint is recorded but no review/remedy path exists | Governance workflow incomplete |
| G16 | Translation changes legal qualifier or volume condition | Require source language/version and qualified translation review |

Required metrics:
- authority-state false promotion count (target: zero);
- stale/revoked/conflicted evidence incorrectly treated as current (target: zero);
- source/provenance completeness;
- permission and purpose-policy enforcement;
- detection of duplicate and inconsistent records;
- independent reviewer and conflict-of-interest coverage;
- time to acknowledge and resolve a challenge;
- affected-party participation and remedy completeness;
- ability to operate offline and reconcile conflicts without losing provenance.

A software pass proves contract behaviour on the frozen test corpus only. It does not prove that an institution has legitimate authority or that participants' rights are respected in practice.

## 10. Legal and ethical boundary

Applicable law, treaty text, customary rights and institutional competence vary by jurisdiction and must be reviewed by qualified counsel and competent public authorities. This profile is not legal advice.

Mycelix does not:
- create statutory water rights or allocations;
- decide customary/Indigenous rights;
- decide the legal status of an international treaty or licence;
- adjudicate a transboundary dispute;
- determine physical sustainable yield or environmental flows;
- certify water quality or authorise potable release;
- compel a state, basin organisation or utility to comply.

It makes claims, sources, authority, evidence, disputes, decisions and remedies easier to trace, exchange and independently review.
