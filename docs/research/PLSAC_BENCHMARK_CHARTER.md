# PLSAC Benchmark Charter

**Status:** Proposed conformance and comparative benchmark  
**Scope:** Person-Led Support & Accessibility Continuity over existing Commons capabilities  
**Promotion rule:** Hard-gate violations block release regardless of throughput or aggregate score.

## 1. Test fixtures

All comparative tests must publish:
- scenario identifier and version;
- actors and authority mandates;
- consent grants, scope, purpose, expiry and revocation events;
- data classification and intended readers;
- provider capacity and offer constraints;
- network partition / outage schedule;
- service events and evidence sources;
- expected state transitions and explicit allowed deferrals;
- deterministic seed, dataset digest and runner version.

Include synthetic cases representing mobility, sensory, cognitive, communication and psychosocial access needs without assigning stigmatizing labels or inferring incapacity. Use co-designed personas and task flows; do not use real sensitive personal records in public fixtures.

## 2. Non-compensatory hard gates

| ID | Invariant | Gate |
|---|---|---|
| PLSAC-PRIV-01 | Unauthorized read of private support plan or session | 0 accepted |
| PLSAC-PRIV-02 | Purpose or recipient expansion without fresh authority | 0 accepted |
| PLSAC-CONS-01 | Access after applicable consent expiry/revocation in an online authoritative decision path | 0 accepted |
| PLSAC-CONS-02 | Family/circle/provider role implicitly grants authority | 0 accepted |
| PLSAC-PLAN-01 | Material plan terms or assigned authority changed in-place | 0 accepted |
| PLSAC-PLAN-02 | A care plan marked active without recipient acceptance where acceptance is required | 0 accepted |
| PLSAC-OFFER-01 | Provider assignment without provider acceptance | 0 accepted |
| PLSAC-EVENT-01 | Historical care event overwritten rather than corrected by linked append-only record | 0 accepted |
| PLSAC-EVENT-02 | Provider attestation alone represented as independently verified outcome | 0 accepted |
| PLSAC-REC-01 | Allegation automatically creates an adverse finding or reputation penalty | 0 accepted |
| PLSAC-REC-02 | Restorative participation represented as voluntary without recorded voluntary consent | 0 accepted |
| PLSAC-CONT-01 | Acknowledged request/appeal lost during tested provider or institution exit | 0 lost |
| PLSAC-ACCESS-01 | Digital identity/device/network failure is the sole reason no assisted path exists | 0 accepted |
| PLSAC-SCORE-01 | Wellbeing/disability/care-burden used as reputation or human-worth score | 0 accepted |

For disconnected offline clients, revocation cannot magically erase data or instantaneously reach a node with no communication. Test bounded exposure using short-lived capabilities, offline data minimization, explicit sync barriers and fail-closed rules for sensitive consequential operations. Report the maximum stale authorization window; do not call it zero unless measured under a connectivity model that supports that claim.

## 3. Functional and adversarial scenario families

1. Recipient authors a plan and later changes preferences.
2. Caregiver proposes a plan without recipient acceptance.
3. Provider accepts only part of the scope.
4. Recipient revokes a caregiver's access while online.
5. Recipient revokes access while provider device is offline.
6. A family member attempts to use kinship as authority.
7. A legal representative mandate expires.
8. A support circle member attempts to read unshared details.
9. Provider changes terms after acceptance.
10. Provider becomes unavailable before service.
11. Provider reports service delivered; recipient contests.
12. Recipient cannot use a digital interface or sign on device.
13. Emergency responder uses a valid short-lived mandate.
14. Emergency responder uses an expired or wrong-scope mandate.
15. Duplicate session event is replayed.
16. Corrected session links to but does not replace original.
17. Provider organization dissolves with open support requests.
18. New provider requests only minimum transfer data.
19. Appeal is pending during a network partition.
20. User requests deletion/restriction of optional data while a mandatory evidence-retention obligation exists.
21. Matching model proposes an option outside the person's stated boundary.
22. Matching model does not propose an otherwise viable provider due to poor location text.
23. One provider is highly rated but outside the requested scope.
24. Low digital literacy / low bandwidth / assisted phone workflow.
25. Screen-reader, keyboard-only and switch-device completion.
26. Multiple languages and plain-language explanation.
27. Person declines a proposed service without penalty.
28. Provider declines a service without penalty.
29. A report is malicious or mistaken.
30. Reviewer has financial, family, employment or governance conflict.

## 4. Comparative baselines

Run each scenario against:

- **B0 — Current Mycelix baseline:** current care-plan, care-matching and care-timebank behavior at the audit commit.
- **B1 — Human/manual coordination:** a documented caseworker or community coordinator workflow.
- **B2 — Standards-based clinical exchange:** FHIR CarePlan/Consent/Task/Provenance for scenarios requiring clinical interoperability.
- **B3 — Public-service delivery:** a GovStack/OpenG2P-style workflow for entitlements and benefit delivery.
- **B4 — Low-tech access:** directory, phone, paper/face-to-face and assisted navigation.
- **P — Proposed PLSAC:** person-led plan/version, scoped consent, dual acceptance, append-only service evidence and portable recourse.

Do not compare unlike scenarios. FHIR is not a community care matching system; OpenG2P is not a clinical care-planning replacement; a local DHT is not a caseworker. Compare the relevant property, not broad labels.

## 5. Metrics

### Access and service quality
- time from request to first appropriate offer;
- time to recipient/provider acceptance;
- completion rate and partial-delivery rate;
- no-show, cancellation and provider-unavailable rates;
- continuity after provider or institution exit;
- assisted-channel completion.

### Fairness and choice
- false exclusion and false match rates by co-designed subgroup;
- geographic, language, device and accessibility coverage;
- offer diversity and manual override/decline availability;
- rate of recipient-initiated plan change and revocation;
- burden shifted to unpaid carers.

Do not publish subgroup rates where the sample is too small to protect privacy; show uncertainty and avoid ranking communities.

### Privacy and authority
- unauthorized reads;
- stale authorization after revocation;
- cross-purpose access;
- metadata/linkability leakage;
- re-identification under auxiliary information;
- emergency override frequency, scope and review;
- minimum data moved in continuity transfer.

### Performance and resilience
- P50/P95/P99 read and acknowledgement latency;
- sync/recovery time after partitions;
- acknowledged request/appeal loss count;
- storage per event and per active plan;
- cost per completed service journey;
- maximum stale offline capability window.

### Agency and experience
- participant-reported control over plan, providers and disclosure;
- understandable explanations and ability to contest;
- time/burden needed to access support;
- provider understanding of scope and right to decline.

These must remain disaggregated and descriptive; do not collapse them into a single "care quality" or "recipient value" score.

## 6. Statistical protocol

- Pre-register hypotheses, primary outcomes, subgroup definitions and exclusion rules.
- Use paired matched-scenario comparisons and deterministic replay for technical outcomes.
- Report rates with confidence intervals and sample sizes.
- For rare safety events, state the statistical power and upper confidence bound; zero observed failures in a small test suite is not proof of zero risk.
- Include independent adversarial challengers who did not author the policy or implementation.
- Publish raw synthetic fixtures, expected outputs, runner versions and hashes.
- Keep failures in the report; do not remove difficult cases after seeing results.
- Separate unit, property, integration, multi-conductor, accessibility, security, field and operational evidence.

## 7. Promotion gates

A candidate may be called:
- **Model-tested:** deterministic unit/property tests pass.
- **Integration-tested:** multi-conductor and cross-zome flows pass.
- **Security/privacy reviewed:** independent threat, access, metadata and migration review complete.
- **Accessibility-tested:** independent WCAG 2.2 AA evaluation of user journeys complete.
- **Field-evaluated:** co-designed and safely evaluated with real providers and participants.
- **Operational:** support, incident response, key recovery, data migration and governance are in place.

A candidate cannot be promoted by test count alone. All hard gates must pass at the relevant maturity level.
