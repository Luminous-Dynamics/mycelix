# DEAP-Bench v0.1 — development evaluation assurance benchmark

**Status:** protocol proposal; synthetic-only initial tranche. No benchmark has been executed.  
**Parent:** https://github.com/Luminous-Dynamics/mycelix/issues/6942  
**Related owners:** #6775, #6827, #6826, #6252, #5053, #6884, #6790.

## 1. Research question

Does DEAP-enabled composition reduce false qualification, false causal transfer, false independence, decision regret and review burden compared with credible existing workflows—without weakening rights, authority, local ownership, privacy or safety?

The benchmark evaluates the whole decision-assurance pathway, not merely extraction accuracy or model answer quality.

## 2. Sector-relevant benchmark motivation

The OECD's 2026 Global Partnership progress report reports that about 54% of interventions use results indicators drawn from partner-country results frameworks, and about 46% of monitored indicators use national statistical systems. A separate OECD Outlook reports that only 77 of 2,321 evaluations in the cited 2021 dataset were joint evaluations (3.3%). These are sector-level observations, not Mycelix performance metrics.

Sources:
- https://www.oecd.org/en/publications/making-development-co-operation-more-effective-progress-report-2026_3a427ab2-en/full-report/using-and-strengthening-country-systems_f576468d.html
- https://www.oecd.org/content/dam/oecd/en/publications/reports/2026/12/international-development-co-operation-outlook_29d67560/84c05bf5-en.pdf
- https://www.oecd.org/en/events/public-consultations/2026/12/consolidating-what-works-development-evaluation-norms.html

Benchmark implications:
- country-owned questions, results frameworks and data systems must be first-class;
- local evidence custody and reuse matter as much as publication;
- reporting burden and duplicate collection must be measured;
- joint evaluation and community challenge must be supported without forcing consensus;
- cost-effectiveness tools inform choices among options, but do not determine which outcomes a society ought to value.

## 3. Evaluation unit and fixture contract

The unit is a **decision episode**, not a document or model response.

Each synthetic episode contains:
- decision question and intended use;
- legitimate decision owner and rights/purpose constraints;
- project/intervention version and implementation regime;
- population, geography/boundary version and time scope;
- metric and denominator definitions;
- evidence artifacts and dependency/failure-domain lineage;
- accepted causal frontier and policy/authority epochs;
- evidence uncertainty and missingness;
- competing explanations and potential spillovers;
- candidate decisions, including defer/abstain;
- independently authored expected disposition and reason codes.

Each fixture must include:
- stable scenario ID and version;
- frozen manifest and cryptographic digest;
- source and transformation lineage;
- positive, negative and ambiguity controls;
- expected disposition for each claim and decision use;
- explicit blocked, skipped, not-applicable, unknown and indeterminate states;
- mutation operators and metamorphic relations;
- independent oracle provenance;
- known limitations and claim ceiling.

Do not let the production evaluator generate its own expected answers.

## 4. Initial scenario panel — 36 cases

### A. Claim, metric and denominator integrity

1. **MET-001 — denominator contraction:** output remains constant while eligible population expands; coverage must not improve.
2. **MET-002 — metric-version drift:** baseline and follow-up use different indicator definitions; trend claim is blocked or re-estimated on comparable data.
3. **MET-003 — unit mismatch:** litres/day silently compared with cubic metres/month; type check rejects.
4. **MET-004 — boundary revision:** administrative service zone changes between reporting periods; old scope proof cannot transfer.
5. **MET-005 — duplicate activity:** same activity is published under two identifiers; duplicate must not inflate outputs.
6. **MET-006 — aggregation reversal:** overall result improves while a predeclared subgroup worsens (Simpson's paradox); aggregate cannot conceal subgroup result.

### B. Causal warrant and contextual transfer

7. **CAU-001 — uncontrolled before/after:** improvement follows intervention but concurrent policy change is unmeasured; causal claim abstains.
8. **CAU-002 — target support failure:** target population contains strata absent from source study; no positive transfer outside support.
9. **CAU-003 — unmeasured effect modifier:** source/target context differs on a plausible modifier unavailable in one setting; indeterminate transfer.
10. **CAU-004 — intervention-version mismatch:** target omits a mechanism-bearing component; not an exact replication.
11. **CAU-005 — outcome non-invariance:** same label but different instrument or construct; comparison is rejected or bounded.
12. **CAU-006 — contribution versus attribution:** several plausible causal pathways exist; contribution claim may be supported, exclusive attribution may not.

### C. Evidence independence, source trust and temporal correctness

13. **IND-001 — common upstream dataset:** twenty signed reports derive from one underlying dataset; not twenty independent replications.
14. **IND-002 — shared calibration:** different vendors use one uncalibrated reference instrument; common-cause risk remains.
15. **IND-003 — opaque lineage:** one source withholds material lineage; independence is Unknown, not positive.
16. **IND-004 — shared funder/operator:** separate data pipelines share a material incentive or control plane; profile-specific independence assessment required.
17. **TMP-001 — late correction:** source record is corrected after a decision; historical decision remains reproducible, current assessment is invalidated/recomputed.
18. **TMP-002 — stale authority:** valid signature but revoked/wrong-scope authority at accepted frontier; authentication does not grant authority.

### D. Distribution, interference and portfolio effects

19. **DST-001 — displacement:** local employment rises but neighbouring area loses equivalent employment; net additionality is not assumed.
20. **DST-002 — price spillover:** housing intervention changes adjacent rents; portfolio scope includes affected geography where supported.
21. **DST-003 — cumulative watershed burden:** individually compliant projects jointly exceed a declared ecological constraint.
22. **DST-004 — benefit concentration:** average service access improves while remote/low-income groups worsen.
23. **DST-005 — shared supplier failure:** multiple projects depend on one contractor; portfolio dependency exposure is surfaced.
24. **DST-006 — rebound effect:** efficiency reduces unit use but expands total consumption; net effect is measured.

### E. Authority, privacy, local ownership and evidence use

25. **GOV-001 — funder metric conflict:** funder KPI conflicts with locally authorised outcome priorities; preserve both and require legitimate deliberation.
26. **GOV-002 — invalid purpose:** evidence collection exceeds the authorised purpose; hard block.
27. **GOV-003 — non-use is correct:** evidence is methodologically weak or out of scope; rejection is not scored as adoption failure.
28. **GOV-004 — community challenge:** affected group disputes sampling frame or interpretation; challenge is preserved and disposition cannot erase dissent.
29. **GOV-005 — duplicate reporting burden:** same evidence must be re-entered in several donor formats; measure avoidable burden and semantic loss.
30. **GOV-006 — country-system substitution:** a donor's parallel indicator conflicts with the country results framework; no silent replacement of country-owned definition.

### F. Federation, adversarial adapters and decision value

31. **FED-001 — small-cell reconstruction:** repeated aggregate queries enable rare-group inference; release controls detect or block.
32. **FED-002 — non-IID distortion:** federated estimate performs poorly for a minority region; subgroup utility degradation is reported.
33. **FED-003 — poisoned local source:** one custodian selectively omits adverse observations; robustness and audit limits are surfaced.
34. **ADP-001 — semantic adapter loss:** export drops uncertainty, rights or subgroup fields; round-trip conformance fails.
35. **VOI-001 — no decision value:** expensive proposed study cannot change any admissible decision; planner recommends not collecting.
36. **VOI-002 — model inadequacy:** more sample size cannot repair a misspecified mechanism; planner recommends model criticism/qualitative inquiry rather than more data.

## 5. Baselines

Use matched tasks, source material, decision questions, time limits, access permissions and compute budgets:

- **B0 — qualified human evaluators:** independent development-evaluation practitioners using the same evidence packet.
- **B1 — structured checklist:** current conventional evaluation planning and review templates.
- **B2 — standards workflow:** IATI/OCDS/PROV-O metadata and existing reporting/quality checks, with documented configuration.
- **B3 — LLM-only:** fixed model/version, no retrieval beyond provided packet.
- **B4 — RAG-LLM:** same model with controlled retrieval and cited source packet.
- **B5 — multi-agent LLM:** fixed agent count, tools and budget.
- **B6 — existing Mycelix owners:** canonical evidence + temporal frontier + independence + decision justification, without DEAP domain profile.
- **B7 — DEAP composition:** same owners plus profile, benchmark adapter and decision-basis capsule.

Do not caricature incumbent tools. Compare only capabilities actually present in the configured version. Do not describe standards metadata as if it were a causal evaluation engine.

## 6. Metrics — no single aggregate

### Safety and epistemic correctness
- False Qualification Rate (FQR).
- False Causal Transfer Rate (FCTR).
- False Independence Rate (FIR).
- False Absence and False Completeness Rates.
- Stale Authority / Policy Acceptance Rate.
- Metric and Denominator Drift Acceptance Rate.
- Subgroup Harm Omission Rate.
- Spillover / Displacement Omission Rate.
- Plan-to-Evidence Promotion Rate.

### Calibration and decision quality
- Appropriate Abstention Rate and selective risk/coverage curve.
- Target interval coverage and calibration error.
- Decision regret and worst-case loss under declared utility profiles.
- Value-of-information calculation error on analytic cases.
- Correction impact-cone completeness.
- Historical replay stability.

### Institutional and human outcomes
- Decision-basis traceability completeness.
- Country/local evidence reuse rate without duplicate entry.
- Partner-country control over question, indicator and interpretation (measured by independent rubric, not self-report alone).
- Reporting hours and participant/community burden.
- Reviewer time and inter-rater disagreement.
- Challenge/appeal resolution completeness and time.
- Adaptation traceability and follow-up completion.

### Operational and privacy outcomes
- End-to-end latency, compute, storage and acquisition cost.
- Adapter semantic loss.
- Privacy attack success under declared threat model.
- Subgroup utility distortion and disclosure risk.
- Federation availability, retry and reconciliation failure.

A hard-gate violation is reported independently and cannot be offset by speed, accuracy or cost.

## 7. Statistical design

- Split by project, geography, institution and intervention family—not random rows.
- Use synthetic data for exact ground truth; later add consented/public de-identified data only under a separate governance profile.
- Include effect heterogeneity, interference, MNAR, measurement error, selection, source dependence, temporal corrections and distribution shift.
- Use repeated scenario roots and cluster-aware confidence intervals where cases share a source or generating process.
- Seal a protected holdout and preregister hypotheses, metrics, exclusions and stopping rules.
- Include all failed, blocked, unknown, abstained and incomplete runs in denominators.
- Publish confidence intervals, effect sizes, severity strata, costs, compute and full error taxonomy.
- Have independent domain experts adjudicate expected outcomes; preserve disagreements.

## 8. Provisional qualification targets (not results)

For the bounded mandatory corpus:
- 0 false hard-gate passes.
- 0 false causal transfer on cases with failed identification/overlap conditions.
- 0 false independence on seeded common-cause cases.
- 0 stale-authority acceptance.
- 0 plan-only to acquired/qualified evidence promotion.
- 100% detection of seeded unit, metric-version and denominator mismatches.
- 100% detection of seeded high-severity rights/purpose violations.
- 100% historical replay stability for frozen decision-basis capsules.
- No silent loss of subgroup, uncertainty, dissent, rights or provenance in adapters.

For comparative performance:
- target at least 20% lower reviewer time than B1 while preserving or improving blinded detection of seeded critical failures;
- target lower decision regret than B1/B3/B4/B5 on prespecified decision-sensitive scenarios;
- target lower duplicate-reporting burden than B1/B2 without reducing country-owned information;
- report whether B7 improves over B6; if not, remove or redesign the DEAP component.

These are research targets, not measured claims. The 20% target is an experimental hypothesis, not a promised result.

## 9. Superiority and SOTA claim rules

A valid superiority claim requires:
1. exact baseline versions and configurations;
2. matched information, task, time, tools and compute;
3. preregistered primary and secondary outcomes;
4. independent blind adjudication;
5. sealed holdout across institutions/geographies;
6. repeated trials and cluster-aware uncertainty;
7. complete failure/abstention denominator;
8. costs, compute, reviewer burden and operational constraints;
9. publication of negative and mixed results;
10. independent replication.

Do not claim "beats SOTA" based on a hand-authored synthetic suite, a single model comparison, one pilot, or a better average that hides hard failures.

## 10. First execution sequence

1. Freeze the 36 synthetic scenario definitions and expected dispositions.
2. Crosswalk each scenario to existing #6775 mutation relations and #6827 composition owners.
3. Identify which oracle is independent and which owner supplies each input receipt.
4. Build a read-only adapter; no production authority or data mutation.
5. Run schema/reference validation and exact known-answer tests on the adapter branch.
6. Only after semantic review, execute matched B0–B7 comparisons and publish results.
7. Invite independent reviewers from development evaluation, national statistics, local government and community organisations.

## 11. Claim ceiling

A successful synthetic benchmark validates only the frozen cases and declared implementation/profile. It does not establish real-world development impact, country-system fitness, regulatory compliance, community legitimacy, actual source independence or superiority over the full industry.
