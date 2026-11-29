# PRAXIS-PRACTICAL-CAPABILITY-BENCH-001
## Benchmarking access, supervised practice and independent capability

**Status:** Proposed benchmark protocol; targets are hypotheses until measured  
**Date:** 2026-11-29  
**Parent:** [PRAXIS-PRACTICAL-CAPABILITY-NETWORK-001](PRAXIS-PRACTICAL-CAPABILITY-NETWORK-001.md)  
**Related:** [Living Capability Curriculum PR #5446](https://github.com/Luminous-Dynamics/mycelix/pull/5446), [planner and learning-outcomes issue #5286](https://github.com/Luminous-Dynamics/mycelix/issues/5286).

## 1. Benchmark thesis

Praxis should not claim to beat the state of the art because it has more courses, a larger taxonomy, an AI tutor, a provider directory, more badges, or a faster planner.

The testable thesis is narrower:

> Given the same learner goal, local constraints and resources, Praxis can help more people reach safe, affordable, independently demonstrated capability—with less coordination burden and clearer evidence—than a credible content-only, directory-only or manually coordinated baseline.

The benchmark separates five different questions:

1. Does Praxis find suitable practice opportunities?
2. Does it represent provider and assessor authority correctly?
3. Does the learner actually reach supervised practice?
4. Does the learner demonstrate the intended capability independently and safely?
5. Does the journey improve access and outcomes without unacceptable privacy, cost, exclusion or safety trade-offs?

No single weighted score may hide a serious regression in safety, privacy, fairness or learning outcomes.

## 2. Positioning against the industry

Compare by job-to-be-done. Do not imply that unlike products are direct substitutes.

| Category / representative | What it already does well | Praxis comparison to test |
|---|---|---|
| Mastery-learning products, e.g. Khan Academy | Granular skill states, practice and feedback within supported subjects | Does Praxis connect cognitive mastery to a real-world task and independent performance beyond the platform? |
| Interactive authoring/LMS tools, e.g. H5P and LMS ecosystems | Content creation, interactive activities, course delivery and teacher workflows | Can Praxis add local practice, provider authority, learner-owned evidence and interoperable export without rebuilding every content engine? |
| MOOCs and professional learning platforms | Large course catalogues, remote learning and course/industry certificates | Can Praxis reduce the gap between course participation and supervised/independent task performance? |
| Provider directories/booking marketplaces | Local discovery, availability, prices, ratings and transactions | Can Praxis distinguish discoverability from current authority, match an actual learning goal, and preserve learner-controlled practice evidence? |
| Formal qualification and apprenticeship systems | Regulated standards, recognised qualifications, assessment and learner protections | Can Praxis help people reach and navigate these pathways while deferring all statutory authority to the authorised bodies? |
| Digital credential ecosystems: W3C VC 2.0 / Open Badges 3.0 / Europass | Portable claims, issuer identity, evidence metadata and interoperable presentation | Can Praxis preserve context and evidence provenance while preventing format validity from being mistaken for genuine competence? |

Reference anchors:
- Khan Academy mastery states: https://support.khanacademy.org/hc/en-us/articles/115002552631-What-are-Course-and-Unit-Mastery
- H5P creator/import work: https://help.h5p.com/hc/en-us/articles/8229514747805-Smart-Import-Introduction
- Open Badges 3.0: https://standards.1edtech.org/open-badges/specifications/standards/v3p0
- W3C Verifiable Credentials 2.0: https://www.w3.org/TR/vc-data-model/
- Europass digital credentials: https://europass.europa.eu/en/european-digital-credentials-learning
- QCTO assessment centres: https://www.qcto.org.za/phone/for-assessment-centres.html
- ILO Quality Apprenticeships Recommendation: https://www.ilo.org/resource/other/r208-quality-apprenticeships-recommendation-2023

Praxis should interoperate with these systems where appropriate. It should not replace QCTO, SAQA, statutory driving authorities, or recognised issuing institutions.

## 3. Benchmark suite

### 3.1 NetworkBench — access to practice

Measure:
- proportion of learner goals with at least one feasible local opportunity;
- proportion with at least two feasible choices;
- days from goal selection to a real first practice opportunity;
- discovery-to-contact, contact-to-booking, and booking-to-attendance conversion;
- cancellation, no-show and provider-response rates;
- total learner cost, including lesson, equipment, materials, travel, childcare and time away from paid work where measurable;
- number and type of barriers resolved through alternative routes;
- regions/languages/modalities with no suitable supply.

A search result is not an opportunity. An opportunity is not a confirmed booking. A booking is not attendance. Attendance is not competence. Keep each transition distinct.

### 3.2 ProviderTrustBench — integrity of provider claims

Create a frozen, versioned corpus with known positive and negative cases:
- valid authority, correct scope and current validity;
- expired certificate;
- revoked or suspended certificate;
- correct person but wrong vehicle/equipment category;
- correct category but wrong jurisdiction;
- school-level claim confused with individual instructor authority;
- authority claimed without a source;
- stale cached source during a source outage;
- duplicate, replayed or altered evidence;
- disputed or corrected provider record;
- legitimate small/new provider with limited public web presence (positive control against unfair rejection).

Report separately:
- precision and recall by authority type;
- false-accept and false-reject counts;
- stale-status detection and time-to-refresh;
- source availability and manual-review burden;
- scope-confusion and entity-resolution error rates;
- correction/dispute turnaround;
- replay and tamper rejection.

**Hard gate:** 100% of the frozen invalid/expired/revoked/wrong-scope/unknown negative controls must be prevented from reaching an `AuthorityConfirmed` state. This is a test-corpus requirement, not proof of zero real-world risk. Unknown is not a pass.

### 3.3 PracticeEvidenceBench — does the record mean what it says?

Test that:
- each observation is bound to a specific task, context, date, rubric version and assessor/instructor role;
- assistance and supervision are represented rather than hidden;
- learner corrections and disputes are preserved;
- evidence is not counted twice;
- a session log cannot be promoted to independent assessment;
- a provider review cannot become a professional credential;
- missing, conflicting and stale evidence remain visible;
- export/import preserves provenance and known limitations.

Use positive controls as well as tamper, scope, authority and replay negatives. A verifier that rejects every case is not useful.

### 3.4 TransferBench — does the person retain and transfer the skill?

Reuse #5286's separate learning-efficacy protocol rather than creating a competing study design. For each practical domain, define:
- independently assessed, unpractised task(s);
- task and rubric versions frozen before enrolment;
- delayed assessment (candidate 30- and 90-day points where appropriate);
- assessor blinding to intervention arm where feasible;
- assistance/supervision disclosure;
- safety-critical fail conditions;
- scoring reliability and adjudication policy;
- missing-data and attrition plan;
- a domain-specific minimal practically important difference.

Driving-specific outcomes must be defined with qualified driving instructors/road-safety experts and must not be reduced to pass rate alone. Exposure, prior experience, vehicle type, instructor, route/test-centre differences, and official assessment changes are important confounders. Praxis cannot run an unsafe or unauthorised driving experiment to obtain a benchmark result.

### 3.5 AffordabilityEquityBench — who can actually participate?

Report distributions for:
- total out-of-pocket cost;
- travel time/cost and opportunity cost;
- device and connectivity needs;
- language and accessibility;
- availability by geography and schedule;
- gender and other demographic groupings only where lawful, consented, sufficiently sampled and responsibly governed;
- learners who cannot find any accessible option;
- scholarship/subsidy completion and renewal;
- exclusion caused by prerequisites that are not genuinely necessary.

Do not infer ability from income, neighbourhood, education history, disability or provider reputation. Do not publish identifiable small-cell cohort outcomes.

## 4. Fair experimental arms

For one named capability and a bounded cohort, compare as feasible:

- **B0 — Content-only:** existing open/free resources or a conventional self-study course, with no Praxis provider network.
- **B1 — Directory-only:** current local search/directories plus a documented manual verification and contact process.
- **B2 — Institution-led baseline:** an existing driving school, training provider, community workshop or recognised programme's normal enrolment/instruction process.
- **B3 — Praxis proposed:** learner-selected capability plan, transparent provider evidence, constraints-aware opportunity discovery, consented practice record, and independently assessed endpoint.
- **B4 — Human coordination baseline:** a community worker/mentor manually assembles equivalent learning and practice resources, when such a baseline is realistic and ethically available.

Keep participant eligibility, source information, instruction time, resource budgets, outcome rubrics and assessment conditions comparable. Document differences that cannot be equalised. Do not use a deliberately weak directory or obsolete learning product as a straw-man competitor.

Use randomisation when feasible and ethical; otherwise use a justified matched/stepped-wedge or prospective observational design and report residual confounding. Analyse at the correct participant/site/provider cluster level. Pre-register endpoints, practical effect, exclusions, sample size/power, missingness, stopping rules and subgroup analysis before looking at confirmatory outcomes.

## 5. Initial target hypotheses

These are ambitious pilot targets, not standards, measured results or promises:

| Dimension | Candidate target | Qualification boundary |
|---|---|---|
| Authority negatives | 100% of frozen critical negative controls blocked | Exact corpus and verifier SHA must be reported; no inference of zero field risk |
| Evidence provenance | 100% of displayed `AuthorityConfirmed` claims expose issuer/source, scope, check time and validity | If no authoritative source exists, display `Unable to verify` |
| Provider discovery | At least 80% of eligible pilot learners can identify one feasible option, and at least 60% can identify two | Only for a predeclared, adequately supplied catchment and a frozen provider census |
| Time to practice | At least 25% lower median goal-to-first-supervised-session time than directory + manual-contact baseline | Report p50/p90, availability and learner-side waiting time |
| Coordination cost | At least 15% lower fully loaded coordination cost per attended first session | Include human review, integration, travel and failure/recovery costs |
| Cost per capability | No increase in fully loaded cost per independently demonstrated capability; stretch goal ≥10% reduction | Must use the same independently assessed endpoint and include learner/provider costs |
| Learning outcome | Meet the domain-specific pre-registered transfer/retention threshold | Reuse #5286; a candidate ≥0.20 SD difference is a hypothesis only where the scale and power support it |
| Safety | No critical unsafe instruction/authority promotion in frozen conformance and scenario tests | Zero observed failures is not proof of zero risk; report uncertainty and adverse events |
| User agency | Learners can inspect, correct, export and withdraw their own private records | Verify with user testing, not a checkbox in a design document |
| Accessibility | No critical blocker in the declared WCAG/manual task suite | Automated checks alone do not prove accessibility |

If the pilot region lacks adequate provider supply, report coverage as a constraint and do not relax authority or safety gates to reach the target.

## 6. Data and reproducibility contract

Each benchmark run must bind:
- protocol version and preregistration digest;
- exact source commit and dependency/toolchain identity;
- capability graph, provider census and source snapshots;
- task, rubric and evaluator versions;
- cohort inclusion/exclusion logic and consent state;
- opportunity matching policy and constraints;
- assessor qualification/scope evidence;
- raw aggregate counts, failed/missing cases and exclusions;
- cost model and included/excluded cost items;
- analysis code, uncertainty method and result digest.

Separate synthetic, replay, shadow, prospective pilot and replicated field evidence. Never pool them into one headline. Store identifiable learner data outside public benchmark artifacts; publish only consented, minimized and privacy-reviewed results.

Every run must report all scheduled cases, including provider-source outages, cancellations, abandoned journeys, invalid claims, incomplete assessments, adverse events and unfavourable outcomes. No silent deletion of failures.

## 7. Evidence ladder and claim ceiling

1. **Contract:** schemas and deterministic negative controls pass.
2. **Synthetic:** frozen toy data and independent oracle pass.
3. **Source replay:** provider claims can be re-checked from permissioned, dated authoritative sources.
4. **Operational shadow:** discovery/recommendations are compared with manual outcomes but do not book or dispatch real activity.
5. **Prospective pilot:** learners opt in; provider, safety and assessment roles are qualified; endpoints are preregistered.
6. **Independent replication:** a different operator, region or independently sourced cohort reproduces material outcomes.

A stage only qualifies itself. Schema validity is not authority. Authority is not competence. Competence evidence is not a statutory licence. A successful pilot in one region is not national coverage or universal effectiveness.

## 8. Research and benchmark sources

- OECD, [Survey of Adult Skills 2023](https://www.oecd.org/en/publications/do-adults-have-the-skills-they-need-to-thrive-in-a-changing-world_b263dc5d-en.html) and [adaptive problem-solving definition](https://www.oecd.org/en/topics/adult-problem-solving-skills.html). These provide a useful broad cognitive baseline, not a substitute for practical-task assessment.
- ILO, [Quality Apprenticeships Recommendation No. 208](https://www.ilo.org/resource/other/r208-quality-apprenticeships-recommendation-2023) and [Africa apprenticeship guidance (27 May 2026)](https://www.ilo.org/resource/training-material/designing-apprenticeships-guidance-note-practitioners-and-policy-makers-in-africa).
- QCTO, [assessment-centre policy overview](https://www.qcto.org.za/phone/for-assessment-centres.html) and [Occupational Qualifications Sub-Framework Policy](https://www.dhet.gov.za/NQF%20Directorate%20Documents/OQSF%20Policy%202021.pdf).
- W3C, [Verifiable Credentials Data Model 2.0](https://www.w3.org/TR/vc-data-model/); 1EdTech, [Open Badges 3.0](https://standards.1edtech.org/open-badges/specifications/standards/v3p0); Europass, [European Digital Credentials for Learning](https://europass.europa.eu/en/european-digital-credentials-learning).
- South African Government: [Learner's licence](https://www.gov.za/services/driving-licence/apply-learners-licence), [driving instructor registration](https://www.gov.za/services/services-organisations/driving-and-transport/register-driving-instructor), and [National Road Traffic Amendment Act 8 of 2024](https://www.gov.za/documents/acts/national-road-traffic-amendment-act-8-2024-english-afrikaans-10-dec-2024).


## 9. Current industry snapshot — 29 November 2026

This snapshot pins the comparison to vendor/public documentation available on the date above. Vendor feature descriptions are not independent evidence of quality or efficacy; every comparator feature must be tested on the same task before making a performance comparison.

### H5P — interactive authoring and AI-assisted import

H5P's 17 November 2026 release added PowerPoint (.pptx) source support to Smart Import as an Open Beta. Its current documentation says the import generates activities from extracted slide text and speaker notes; it does not recreate the presentation one-to-one and skips slide visuals, graphics and layout. The same release added visible AI disclosure and machine-readable `ai-generated` changelog metadata for Smart Import-created packages.

**Implication for Praxis:** "AI-generated lessons" is not a differentiator. CreatorBench should compare task-specific source fidelity, preservation of diagrams/visual reasoning, attribution/rights, accessibility, time-to-valid-preview, export/import preservation, review effort, and downstream learner outcomes. Praxis should interoperate with H5P where it is the better interaction renderer and differentiate only where the full capability journey adds measurable value.

Source: https://help.h5p.com/hc/en-us/articles/40729221289757-Release-Note-November-2026

### Khan Academy — skill mastery and practice

Khan Academy's 25 August 2026 help documentation describes five learner-facing states—Not started, Attempted, Familiar, Proficient and Mastered. Skills can move up or down as learners complete exercises, quizzes, unit tests and course challenges. Course/unit mastery percentages count skills at Proficient or Mastered.

**Implication for Praxis:** do not claim that an adaptive knowledge graph or mastery states are novel. Benchmark whether a Praxis capability claim adds *context, independent practical performance, assistance history, assessor scope, evidence provenance, uncertainty, and transfer beyond the platform*. Khan's documented skill mastery is a strong comparator for online course practice; it is not a substitute for a road test, workshop assessment, or statutory qualification.

Source: https://support.khanacademy.org/hc/en-us/articles/115002552631-What-are-Course-and-Unit-Mastery

### Formal occupational assessment — QCTO

QCTO states that External Integrated Summative Assessments (EISA) for specified occupational qualifications, part-qualifications and trades are conducted by QCTO-accredited assessment centres, and successful assessment leads to Occupational Certificates.

**Implication for Praxis:** the product should help learners discover, prepare for, access and carry evidence into legitimate pathways. It must not describe a Praxis assessment, provider review, portfolio, or attendance record as an EISA or Occupational Certificate. Map to the formal framework and hand off to the correct authorised centre.

Source: https://www.qcto.org.za/for-assessment-centres.html

### Apprenticeships — structured work-based learning

ILO Recommendation No. 208 frames quality apprenticeships as structured learning that includes workplace and off-the-job learning, adequate protection, qualified instruction/assessment and pathways to recognised qualifications. It also highlights recognition of prior learning and bridging for skills gained outside formal settings.

**Implication for Praxis:** connect learning to paid, protected and assessed apprenticeship opportunities through Craft and qualified partners. A "practice opportunity" must disclose whether it is unpaid observation, supervised practice, productive work, paid apprenticeship, or formal assessment. Never disguise productive labour as a lesson or use learner status to bypass employment protections.

Source: https://www.ilo.org/resource/other/r208-quality-apprenticeships-recommendation-2023

### Portable credentials — W3C VC 2.0 and Open Badges 3.0

W3C's Verifiable Credentials Data Model 2.0 is a Recommendation that standardizes a claim exchange model with issuer, holder and verifier roles. Open Badges 3.0 is designed to express issuer-backed achievements and supporting criteria/evidence in a portable credential ecosystem.

**Implication for Praxis:** use standards for portability, but keep the claims themselves honest. A valid signature can show who issued a claim and that it has not been tampered with; it does not independently establish that the assessment was valid, the assessor was qualified for the scope, the learner performed without disallowed assistance, or the qualification is legally recognised. Credential format conformance and competence truth are separate benchmarks.

Sources:
- https://www.w3.org/TR/vc-data-model/
- https://www.1edtech.org/standards/open-badges

## 10. Competitive operating rule

Every comparison should declare:

1. **The job:** authoring, teaching, practice access, assessment, qualification, credential exchange or learner navigation.
2. **The product/version/plan:** current vendor release, relevant subscription restrictions and actual enabled feature.
3. **The same task and budget:** comparable learners, time, source material, support, devices, reviewer time and costs.
4. **The endpoint:** creator effort, content quality, independent learning, practice access, safe performance, credential portability or administrative cost.
5. **The authority boundary:** what the comparator is legally or institutionally permitted to decide, and what Praxis is not.
6. **Evidence maturity:** vendor documentation, synthetic test, source replay, prospective pilot or independent replication.

Publish separate tables for product capability, standards conformance, practical performance, learning efficacy, safety, privacy, accessibility, affordability and field outcomes. A feature checklist or standards logo is not a quality result. No single aggregate leaderboard should compensate for a safety or rights failure.

---

**Claim ceiling:** These are proposed measures and candidate targets. No benchmark has been run and no Praxis-vs-industry superiority claim is made by this document.
