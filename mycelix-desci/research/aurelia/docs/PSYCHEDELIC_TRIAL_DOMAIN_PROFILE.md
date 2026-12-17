# Psychedelic-trial domain profile for AURELIA

**Status:** proposed domain profile for research annotation; not a clinical protocol or regulatory checklist.  
**Version:** 0.1  
**Review date:** 2026-12-17

## Purpose

AURELIA's core assertion model is mechanism-agnostic. This profile adds domain-specific fields needed to reconcile psychedelic clinical studies without assuming that all psychoactive compounds, subjective states, or treatment packages are equivalent.

The profile is designed for evidence extraction, protocol-to-publication reconciliation, and benchmark annotation. It does not prescribe a drug, dose, administration method, or unsupervised experiment.

## 1. Mechanism-aware intervention identity

Every intervention assertion should preserve:

- named compound or defined intervention;
- chemical identity and source as reported by the study;
- claimed primary pharmacological mechanism and supporting source;
- whether the study concerns an isolated compound, complex botanical material, or non-pharmacological intervention;
- co-interventions and treatment package;
- comparator identity and masking characteristics.

Do not use "psychedelic" as a sufficient mechanism label.

At minimum, separate:
- classical serotonergic psychedelic research (for example, psilocybin/psilocin and LSD);
- kappa-opioid-mediated salvinorin A / Salvia research;
- dissociative and other non-classical psychoactive mechanisms;
- non-hallucinogenic psychoplastogen hypotheses or candidates;
- non-pharmacological altered-state research.

Mechanistic categories are descriptive and provisional. A category does not establish that all agents within it produce equivalent experiences or outcomes.

## 2. Subjective-state measurement

For each instrument and administration timepoint, record:

- exact instrument name, version, language, and source;
- construct and subscale;
- administration mode and recall period;
- respondent (participant, clinician, observer, or other);
- planned versus exploratory status;
- baseline, acute, post-acute, and follow-up timepoint;
- validation population and mechanism studied;
- missing items, scoring rules, and deviations from the instrument manual.

### Existing instrument boundaries

The 3D-ASCr revalidation identified Positive, Distressing, and Perceptual higher-order dimensions using questionnaires from healthy participants in studies involving LSD, psilocybin, mescaline, and DMT. Anxiety was treated separately in that analysis because it did not integrate reliably into the higher-order structure in that sample.

AURELIA must not infer that these dimensions or their measurement properties are already validated for salvinorin A, all clinical populations, all languages, or all cultural settings. A measurement crosswalk indicates conceptual relationships; it does not establish measurement invariance.

### Minimum reporting dimensions

Where available, retain separate observations for:
- positive and rewarding experience;
- distress, fear, anxiety, and perceived loss of control;
- perceptual changes;
- self-boundaries and sense of agency;
- time perception;
- insight, meaning, and autobiographical material;
- memory continuity and recall quality;
- adverse subjective effects and functional consequences.

Do not collapse these into a single "mystical experience" or intensity score. An instrument score is not a clinical outcome.

## 3. Context and setting

Use ReSPCT's consensus variables as a reporting crosswalk, while retaining the distinction between expert consensus and empirical causal evidence.

Record, when available:
- physical environment;
- facilitator roles and qualifications as reported;
- preparation and expectation-setting;
- therapeutic framework and session procedures;
- integration and follow-up support;
- presence and nature of co-interventions;
- participant cultural and social context at the level lawfully reported;
- deviations from the planned setting or support package.

Do not interpret a reported setting variable or facilitator relationship as a causal treatment component without a design capable of identifying that effect.

## 4. Masking, expectancy, and treatment awareness

For each trial, extract by role and timepoint:

- participant allocation guess;
- investigator / therapist / facilitator guess;
- outcome-assessor guess;
- confidence in each guess;
- reason for the guess, if collected;
- time when the guess was elicited;
- expectation or expectancy before randomization;
- expectation measured after treatment;
- masking procedure and control intervention;
- whether the analysis accounts for the limitations of masking.

"Double-blind" is a protocol label, not an empirical measurement of successful masking. If guesses or confidence were not assessed, record not_reported; do not infer that masking succeeded.

Do not equate post-randomization expectancy with a baseline confounder. Causal analyses must specify the estimand and assumptions before adjusting for post-treatment variables.

## 5. Estimands and outcome hierarchy

For every primary and key secondary outcome, record the applicable ICH E9(R1) estimand attributes:

1. treatment condition(s);
2. target population;
3. variable (outcome);
4. handling of intercurrent events;
5. population-level summary.

Also record:
- primary / key secondary / exploratory hierarchy;
- analysis set (for example, randomized, ITT, modified ITT, safety, per-protocol, or named FAS);
- timepoint and window;
- baseline definition;
- missing-data assumptions and sensitivity analyses;
- protocol/SAP/publication agreement and documented changes.

Never compare outcome values across analysis sets or timepoints merely because their outcome measure has the same name.

## 6. Safety and longitudinal follow-up

For each safety observation, retain:
- event term and source vocabulary;
- seriousness and severity as separately defined;
- relatedness/attribution as reported;
- expectedness classification where available;
- onset, duration, resolution, and recurrence;
- collection window and informant;
- numerator, denominator, analysis population, and exposure context;
- withdrawal, discontinuation, and missing follow-up;
- whether outcomes were actively solicited or spontaneously reported.

Separate acute session-related effects, post-acute effects, delayed effects, persistent effects, and events after study treatment. Do not assume that absence of a report means absence of an event.

Record suicidal ideation, self-harm, psychosis/mania, persistent perceptual effects, destabilization, and functional impairment only as the study reports them; do not infer diagnoses from isolated event terms.

The FDA's July 2026 final guidance on psychedelic clinical investigations is a relevant US sponsor-facing regulatory reference. Its guidance status and jurisdiction must be displayed; do not treat it as universal law or substitute it for local regulatory and ethics requirements.

## 7. Function, wellbeing, autonomy, and access

Do not equate symptom change with comprehensive benefit. Extract separately, where reported:
- symptom outcomes;
- functioning and disability;
- quality of life and wellbeing;
- social and occupational participation;
- autonomy and patient-reported goals;
- durability, relapse, and subsequent treatment;
- costs, staff time, treatment setting, preparation, integration, and follow-up burden;
- access, exclusion criteria, and population representativeness.

A positive result on one dimension cannot numerically compensate for serious harm or missing safety follow-up on another.

## 8. Domain-specific benchmark dimensions

AURELIA should report these separately rather than using one composite score:

| Dimension | Benchmark question |
|---|---|
| Mechanism identity | Are intervention and mechanism labels precise and source-backed? |
| Instrument lineage | Are instrument version, language, construct, population, and timepoint traceable? |
| Construct boundaries | Does the system avoid unsupported cross-mechanism equivalence? |
| Context coverage | Are relevant setting and treatment-package variables captured? |
| Masking integrity | Are guesses, confidence, roles, and timing measured rather than assumed? |
| Estimand fidelity | Can primary outcomes be reconciled across protocol, SAP, registry, and publication? |
| Safety completeness | Are event definitions, denominators, windows, and missingness explicit? |
| Longitudinal adequacy | Are acute and long-term outcomes distinguished? |
| Functional benefit | Are functioning, wellbeing, and autonomy assessed separately from symptoms? |
| Transportability | Are excluded and underrepresented populations visible? |
| Implementation burden | Are staffing, space, time, and delivery costs reported? |

Provisional goals for a future human-annotated benchmark:
- no false equivalence across prespecified different-mechanism negative controls;
- 100% source and version traceability for claims marked fully qualified;
- explicit abstention when instrument validation or population scope is insufficient;
- separate sensitivity/PPV and confidence intervals for safety, estimand, masking, and context discrepancies;
- blinded dual annotation and adjudication before reporting any accuracy or superiority claim.

These are proposed programme targets, not achieved metrics.

## 9. References

- FDA, *Psychedelic Drugs: Considerations for Clinical Investigations*, final guidance, July 2026: https://www.fda.gov/regulatory-information/search-fda-guidance-documents/psychedelic-drugs-considerations-clinical-investigations
- 3D-ASCr revalidation, 2025: https://doi.org/10.1038/s41386-025-02177-3
- ReSPCT international consensus, 2025: https://doi.org/10.1016/j.jpsychires.2025.03.050
- ICH E9(R1) estimands guidance: https://www.ich.org/page/efficacy-guidelines
- SPIRIT 2025: https://doi.org/10.1016/S0140-6736(25)00119-7
- CONSORT 2025: https://doi.org/10.1136/bmj-2024-081123

## Limitations

This profile is a research annotation proposal, not an independently validated clinical instrument, consensus standard, or regulatory checklist. Exact references and DOI metadata must be checked against their source publications before formal adoption.
