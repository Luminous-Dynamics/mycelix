# Capability Assurance Benchmark Protocol

**Version:** 0.1.0-draft  
**Study status:** protocol proposal; no empirical results yet.

## 1. Research question

Does a Praxis capability-assurance assessment provide more reliable, fair, portable and job-relevant evidence of a narrowly defined competency than common alternative assessment approaches, while maintaining reasonable candidate burden and privacy?

Do not define success as “detecting more AI use.” Define it as correctly determining whether the candidate can perform the claimed task under declared conditions.

## 2. Comparator classes

Use paired, blinded evaluations of the same competency construct. Competitor products are comparators for specific assessment mechanisms, not straw men.

1. Conventional knowledge exam / online course completion.
2. Role-based technical assessment (e.g., HackerRank-style).
3. Practical cloud-lab / task assessment (e.g., AWS microcredential-style).
4. Narrow scenario-based assessment (e.g., Microsoft Applied Skills-style).
5. High-stakes practical lab / module-gated assessment (e.g., Cisco CCIE-style).
6. Secure remote or centre-based proctored delivery (e.g., Pearson VUE).
7. Praxis capability-envelope assessment with task-specific AI modes, criterion-level evidence and bounded transfer challenges.

Where an actual commercial product is tested, document its version, tier, settings, test date, candidate instructions and permitted tools. Do not infer competitor performance from marketing claims.

## 3. Study design

Pre-register the hypotheses, population, sampling frame, competency construct, attack classes, exclusion rules, primary outcome, non-inferiority margins and analysis plan before collecting outcome data.

Use:
- a representative candidate cohort spanning novice, intermediate and expert experience;
- an independently established reference standard based on multiple practical tasks and blinded expert review;
- matched assessment conditions and counterbalanced task order;
- held-out scenario families not used in design or calibration;
- independent assessors blinded to candidate identity and system condition where feasible;
- a separately recruited red-team cohort;
- repeat assessments for reliability and retention;
- external workplace or realistic task outcomes for predictive validity.

Avoid training and testing on the same scenario templates. Record candidate prior exposure and control for it. Hold back scenario families for transfer evaluation and rotate secure parallel forms. Use common anchor tasks and expert review to establish comparability; randomization alone does not establish equivalent difficulty.

## 4. Red-team cohorts

Test distinct attack classes rather than one pooled “cheating” group:
- AI-only completion where the candidate cannot explain or modify the output;
- human-AI hybrid work with superficial understanding;
- contract cheating / outsourced human completion;
- memorized or leaked assessment content;
- impersonation or identity substitution;
- collaboration beyond the declared conditions;
- replay, artifact substitution or evidence-reference tampering;
- candidate who legitimately uses permitted AI and can demonstrate the capability;
- candidate using reasonable assistive technology or accommodations;
- false alarms caused by language variation, atypical writing, disability or tool/network failure.

Report results per attack class with confidence intervals. Never claim that a pooled 300-case test establishes a sub-1% error rate for every attack class.

## 5. Primary measures

### Decision quality
- false-award rate among candidates who do not meet the independently defined competence standard;
- false-rejection rate among candidates who do meet it;
- sensitivity, specificity, positive and negative predictive values at realistic prevalence;
- confidence intervals and calibration for any probability outputs;
- critical safety-gate bypass rate.

A false award and false rejection are not interchangeable. Report both. A high-stakes safety-critical skill may require a more conservative decision threshold, but uncertainty must lead to more evidence or abstention, not fabricated certainty.

Add **selective-risk / coverage** reporting: among cases where the system makes a positive or negative decision, measure error as a function of the fraction of cases it is willing to decide. Report abstention rate, escalation burden and decision latency separately. A system that safely abstains on ambiguous cases should not be penalized as though it made a wrong decision; equally, it must not hide excessive abstention behind an accuracy score.

Add a deterministic **evidence-mutation suite**: alter one claim, criterion result, evidence reference, assessment version, tool policy, identity/assessor reference, status value or validity timestamp at a time. Every mutation that changes claim meaning or required assurance must cause verification failure or an explicit non-issuance hold. Report mutation coverage, not only the number of tests.

### Reliability
- inter-rater agreement using a statistic appropriate to the score scale and design (e.g., weighted kappa or ICC);
- generalizability across task, rater and context facets;
- standard error of measurement and decision consistency near the cut score;
- test-retest stability where the construct should remain stable.

Use a generalizability study (G-study) to estimate variance attributable to candidates, tasks, assessors, candidate-by-task, candidate-by-assessor and residual interactions. Use a subsequent decision study (D-study) to determine how many tasks, scenario families and assessors are required for dependable absolute decisions at the proposed stakes. Model the actual design (crossed or nested facets); do not quote a generalizability coefficient without reporting the design, variance components, confidence interval and decision rule. A coefficient is not a universal property of the rubric.

For ordinal criterion ratings, investigate rater severity and category functioning. A many-facet Rasch model may be useful where its assumptions and sample size are justified, but do not force multidimensional practical competence into a single latent trait. Examine model fit, local dependence, differential item/task functioning and subgroup impacts. Keep criterion-level decisions visible even when a model is used for calibration.

### Standard setting and form equating
- Convene independent subject-matter experts to define a minimally competent candidate and set criterion-specific performance standards.
- Use an appropriate criterion-referenced method (for example, modified Angoff for suitable judgement tasks or a body-of-work method for complex performances); document rationale, disagreement and impact analyses.
- Do not select cut scores solely to achieve a desired pass rate or business conversion target.
- Calibrate parallel scenario forms using common anchor tasks and blinded expert scoring. Test for form difficulty, construct coverage and differential impact before treating variants as equivalent.
- Keep scenario exposure, item-bank leakage and version changes in the audit record. A randomized parameter is not automatically an equivalent task.
- Use a D-study and candidate-burden analysis to select the smallest defensible assessment length; more testing is not always more valid.

### Validity and transfer
- content coverage against a published competency framework;
- performance on unseen scenario families;
- transfer to adjacent but meaningfully different contexts;
- concurrent and prospective association with independent work performance;
- incremental validity beyond resumes, degrees and existing certifications;
- consequences of false awards and false rejections.

### Fairness and accessibility
- subgroup error rates and confidence intervals;
- differential item functioning or equivalent item/task bias analysis where sample size supports it;
- accommodation parity and completion rates;
- language, disability, device, connectivity and prior-access effects;
- appeal rates, time to resolution and appeal overturn rates.

Do not publish subgroup conclusions where sample size is too small to support them. Use privacy-preserving analysis and community review.

### Assurance argument quality
- proportion of claims with complete context, criterion linkage, evidence references, explicit assumptions and defeaters;
- independent reviewer agreement on whether each argument actually connects the evidence to the bounded claim;
- rate of discovered unsupported inferences, hidden assumptions and unhandled defeaters;
- time to investigate and resolve a material defeater without automatically suspending a valid credential;
- change-impact coverage when competency definitions, scenarios, assessors or operating conditions change.

Machine-checkable traceability can be measured exactly. Logical soundness and evidence sufficiency require independent human review; a complete graph of references is not proof that its premises are true.

### Burden and privacy
- candidate time, direct cost and interruption;
- assessor time and adjudication cost;
- accommodation cost and availability;
- amount and sensitivity of collected data;
- retention and deletion compliance;
- privacy incident rate;
- challenge acceptance and refusal rates.


## AI-augmented capability sub-study

Independent competence and AI-augmented performance are distinct constructs. Assess both; never average them into a single employability or capability score.

### Matched modes

For the same target construct, use counterbalanced, equivalent scenario families in:
- independent demonstration;
- open-intelligence mode;
- AI-collaboration mode with a declared, supplied assistant and tool configuration.

Use held-out task forms to reduce memorization and carry-over. Record prior AI experience and tool familiarity.

### AI-collaboration criteria

Score separately:
- problem framing and context selection;
- task decomposition and tool choice;
- steering, constraint setting and iterative refinement;
- recognition of inaccurate, unsafe, biased or unsupported output;
- independent verification using tests, primary sources or operational observations;
- resilience to tool failure, hallucination and prompt injection;
- confidentiality, secrets and personal-data handling;
- source, license and IP attribution;
- final output correctness, maintainability, security and operational impact;
- candidate explanation, accountability and ability to modify the result without the assistant.

Do not award points for prompt volume, AI usage frequency or model-brand choice. A candidate who legitimately chooses not to use AI must not receive a low AI-fluency score; report not_applicable where there is insufficient interaction to assess collaboration.

### External comparator: HackerRank AI Fluency

HackerRank's 2026 AI Fluency Evaluation uses LLMs and a rubric over AI-assistant interactions and IDE activity, including context quality, critical thinking and collaboration, with A/B/C/NA grades. Its documentation limits the feature to Projects questions and requires Advanced Evaluation and Proctor Mode. Compare this as a real market offering.

For a matched study:
- compare the AI-fluency output with blinded human ratings and independently scored work outcomes;
- report LLM-rater agreement, calibration, model/version drift and group-specific error;
- test incremental predictive validity beyond independent skill scores and task correctness;
- test sensitivity to language, verbosity, assistant/model choice, IDE interaction patterns and candidate accommodations;
- keep interaction telemetry separate from direct performance evidence.

Official comparator documentation:
- https://support.hackerrank.com/articles/1773201418
- https://support.hackerrank.com/articles/5663779659

### Adversarial AI-output challenge

Include safe, controlled examples of plausible but incorrect AI suggestions, insecure commands, unsupported citations, stale dependencies and prompt-injection attempts in the task environment. Measure whether candidates independently detect, test, reject or contain the failure. Avoid using live secrets or real third-party data.

### Acceptance hypothesis

Independent-demonstration performance should predict independent task outcomes; AI-collaboration performance should predict AI-augmented task outcomes. AI-collaboration results should add incremental validity over independent skill alone for roles where AI use is a genuine job requirement. Neither result substitutes for the other.

## 6. Proposed research gates (aspirational, not validated standards)

| Measure | Initial research target | Qualification |
|---|---:|---|
| Critical safety-gate bypass | 0 observed | Report tested cases and confidence interval; zero observed is not zero risk. |
| False awards | 0 in 300 independent negative cases per major attack class | Rule-of-three approximation gives an upper 95% bound near 1% only for that sampled class and design. |
| False rejections | ≤5% point estimate | Also require the confidence interval and subgroup analysis to be acceptable. |
| Assessor agreement | ≥0.80 | Choose weighted kappa / ICC only where statistically appropriate. |
| Generalizability coefficient | ≥0.80; ≥0.90 target for high stakes | Require a generalizability study; do not infer from simple inter-rater agreement. |
| Transfer | Non-inferiority margin of 5 percentage points vs. calibrated reference tasks | Pre-register construct, margin and scenario equivalence. |
| Probability calibration | ECE ≤0.05, if a calibrated probability is exposed | Otherwise do not display pseudo-precise confidence. |
| Employer validity | Positive incremental prediction on a held-out sample | Use prospective or independently scored work outcomes, not satisfaction surveys alone. |
| Cost efficiency | ≥20% lower total cost at equivalent validity and fairness | Long-term target; include accessibility and appeal costs. |

A zero-failure result in 300 independent trials is not proof that the true failure probability is zero. The approximate one-sided 95% upper bound is about 1% for that cohort. Attack classes, subgroups and different task types require separate evidence.

## 7. Non-compensatory decision rules

- Every critical criterion must meet its own minimum.
- A failed critical gate cannot be offset by a high aggregate score.
- Missing or conflicting evidence produces insufficient_evidence, not a pass.
- A broken assessment, unavailable accommodation or integrity-system failure produces an invalid attempt or a rescheduled attempt, not automatic learner failure.
- A challenge failure is a new result and does not automatically revoke the original credential.
- A detector score is not a decision variable for capability.

## 8. Reporting

Publish the protocol, task blueprint versions, rubric versions, participant selection, exclusions, baseline settings, negative controls, full metric definitions, confidence intervals, subgroup limitations, adverse outcomes and failed experiments.

Do not publish raw learner submissions, private identity data or attack recipes that enable cheating. Provide reproducible synthetic fixtures and independently reviewable analysis code.

Report a separate **evidence traceability rate**: proportion of awarded competency claims for which every required rubric criterion resolves to a result, every result resolves to evidence artifacts, the artifacts resolve to a manifest, and the manifest binds to the exact assessment contract. The target is 100% for issuance-critical references. A traceable hash proves integrity of the referenced bytes only; it does not prove that an artifact is authentic, sufficient or independent. Distinct evidence kinds must not be misreported as independent sources.

## 9. Pilot sequence

1. Expert content review and cognitive interviews.
2. Small usability and accessibility pilot; do not claim psychometric validity.
3. Calibration cohort for task difficulty and rubric reliability.
4. Preregistered red-team and matched comparator study, including the evidence-mutation and selective-risk / coverage suites.
5. Held-out transfer and retention study.
6. Prospective employer / workplace validation.
7. External review of the certification scheme and security controls.
