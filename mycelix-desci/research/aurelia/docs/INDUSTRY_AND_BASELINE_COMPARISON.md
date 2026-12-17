# Industry and state-of-the-art comparison

**As-of date:** 2026-12-17

## Directly relevant comparators

| System / paper | Scope | Publicly described capability | AURELIA stance |
|---|---|---|---|
| ClinicalTrials.gov Record History | One registry's own record versions | View and compare study-record versions, including modules with changes | Integrate as source; do not duplicate registry UI |
| AACT / CTTI | Relational ClinicalTrials.gov data | Research-ready relational database and historical snapshots | Use as a data source where terms permit |
| Anamnesis Data | Cross-version ClinicalTrials.gov archive | Vendor-advertised large history corpus; verify release and license | Optional adapter only after licensing review |
| TrialRedline | Selected sponsor/phase/issuer universe | Change monitoring for selected publicly posted registry fields | Comparator for alerting, not a complete evidence-lineage system |
| Ying et al. (2026) | ClinicalTrials.gov outcome definition and outcome-change task | Sensitivity 0.97 (95% CI 0.95–0.99), PPV 0.95 (0.89–0.98); validation included 150 trials and 829 matched outcome pairs | Strong specialized baseline; reproduce faithfully before claiming advantage |
| Farquhar (2026) | Large-scale registered primary outcome vs paper screening | 46,365 trials processed in under 48h; in 123 manually reviewed pairs, 1 of 6 discrepancies detected (16.7% sensitivity), 100% specificity | Scale baseline; validation positive count is very small and sensitivity imprecise |

## AURELIA's intended differentiator

AURELIA is broader than primary-outcome text matching. Its benchmark unit is a scoped assertion tied to source lineage and public-availability time. Relevant dimensions include:

- trial identity and registry aliases;
- source version, public-posting time and retrieval time;
- population and eligibility;
- planned, registered, observed and reported roles;
- outcome hierarchy, measure, metric and timepoint;
- analysis population and estimand/intercurrent-event strategy;
- intervention, comparator and context;
- adverse-event definition, severity, seriousness, relatedness, period and denominator;
- protocol/SAP/results/publication reconciliation;
- absence, non-reporting, withholding and unavailability as distinct states.

The structural comparator in this tranche is deliberately conservative. It uses exact scope equality and abstains on scope differences. It does not yet perform semantic ontology mapping or LLM-assisted extraction. Those are separate research tasks and must be evaluated against the same adjudicated corpus.

## Proposed fair comparison

AURELIA should compare raw structured diff, lexical diff, a faithfully reproduced specialized LLM outcome matcher, and expert manual review. All methods must use the same frozen trial cohort, same as-of cutoff, same unit of analysis, and same human adjudication rules. Split by trial, not by extracted assertion. Report per-domain confusion matrices and confidence intervals clustered by trial.

## No-SOTA-overclaim rule

The Ying et al. study is currently the strongest direct comparator identified for its narrow outcome-change task. AURELIA should not claim superiority on that task unless it reproduces the same evaluation design or runs a same-corpus head-to-head comparison. Broader coverage is not equivalent to better accuracy.
