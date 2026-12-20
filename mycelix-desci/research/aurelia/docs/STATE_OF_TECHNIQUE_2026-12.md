# State of technique: trial-registration and evidence-integrity systems

**Review date:** 2026-12-17  
**Scope:** registry history, outcome-change detection, source reconciliation, reporting completeness, and clinical research assurance.

## Relevant systems and evidence

### Automated primary-outcome change detection

Ying et al., *npj Digital Medicine* (2026), DOI: [10.1038/s41746-026-03045-y](https://doi.org/10.1038/s41746-026-03045-y), evaluated an automated approach to clinical-trial registration and outcome-change detection. In its validation sample of 150 trials and 829 matched outcome pairs, the reported sensitivity and positive predictive value for detecting any outcome changes were 0.97 and 0.95. This is a strong comparator for its defined outcome-matching task. It is not a benchmark of full protocol/SAP/publication/harms/estimand reconciliation.

### Large-scale automated surveillance

Farquhar, *Clinical Trials* (published online 2026-10-16), DOI: [10.1177/17407745261491903](https://doi.org/10.1177/17407745261491903), reports screening 46,365 completed interventional trials from 2015–2025 and matching 27,555 to papers. In the reported manual validation sample of 123 pairs, six discrepancies were identified and the screening pipeline detected one, yielding reported sensitivity of 16.7% and specificity of 100%. With only six positive discrepancies, that sensitivity estimate is imprecise; the finding demonstrates that high-scale screening does not itself guarantee high recall.

### Registry histories and platform capabilities

- **ClinicalTrials.gov:** public record history and version comparisons are available in the platform. AURELIA should not duplicate record-history presentation; it should reconcile assertions across source types and semantics.
- **AACT / CTTI:** relational access to ClinicalTrials.gov data and historical snapshots. Treat as a data substrate, subject to current access and license terms.
- **Anamnesis Data:** advertises a compiled history of hundreds of thousands of trials and millions of versions. Verify exact release, permitted use, and license before relying on its data.
- **TrialRedline:** monitors selected registry changes for a narrower company-sponsored Phase 2/3 universe. Its scope is not equivalent to an all-trial research audit.
- **EU CTIS:** public documents and results are subject to EU transparency rules and trial-category exceptions. Absence of a public document is not proof that it does not exist or was not submitted.

## What AURELIA should and should not claim

AURELIA should not claim that a deterministic diff engine outperforms a high-performing outcome-matching model. Its differentiator is a broader audit unit: a scoped scientific assertion with source lineage, public-availability time, analysis population, endpoint identity, timepoint, estimand attributes, intervention/context, and safety-reporting definition.

The near-term contribution is a reproducible, human-adjudicated benchmark comparing:

1. Raw structured/lexical snapshot diff.
2. Existing specialized outcome-change methods, where their public protocol and data permit faithful reproduction.
3. Expert manual reconciliation.
4. AURELIA's scope-aware cross-source reconciliation and abstention.

Do not compare headline sensitivity across non-equivalent datasets, units, or discrepancy definitions.

## Sources

- Ying et al. 2026: https://doi.org/10.1038/s41746-026-03045-y
- Farquhar 2026: https://doi.org/10.1177/17407745261491903
- AACT: https://aact.ctti-clinicaltrials.org/
- ClinicalTrials.gov Record History: https://clinicaltrials.gov/study-basics/how-to-read-study-record
- ICH E9(R1): https://www.ich.org/page/efficacy-guidelines
- SPIRIT 2025: https://www.nature.com/articles/s41591-025-03668-w
- CONSORT 2025: https://www.bmj.com/content/389/bmj-2024-081123

## Limitations

This is a targeted state-of-technique review, not a systematic review. Vendor/platform descriptions are not independently verified performance studies. Published performance figures above are reported by their authors and are not reproduced by AURELIA.
