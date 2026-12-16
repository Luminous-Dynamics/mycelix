# Prospective indigenous-fruit selection and sensory protocol

## Primary question

Does a frozen evidence-informed selection policy select trees/families that deliver higher product-specific utility than expert and conventional baselines, at equal or lower evaluation cost?

## Biological unit and sampling

- Primary selection unit: individual tree or authenticated clonal lineage.
- Fruit is a subsample nested within tree; repeated fruits, photos, spectra and assay injections do not increase independent tree N.
- Family, provenance, site and season are explicit grouping/environmental levels.
- Keep random and stratified sentinels alongside active-learning selections to estimate selection bias.

## Comparator policies

1. Random selection, stratified by provenance/site.
2. Expert selection with criteria recorded before data collection.
3. Best single-trait rank.
4. Transparent multi-trait index with declared weights.
5. BLUP/GBLUP only if sample size, pedigree/genotype and design justify it.
6. Regularized ML only if independent biological N permits it.
7. Active-learning/value-of-information policy for allocating expensive assays.

## Split design

- All repeated observations from one tree/clone stay in one partition.
- Primary external split: held-out family or provenance.
- Secondary split: held-out site-season and forward-in-time season.
- Batch/instrument split for sensor transfer.
- Candidate rankings are frozen, timestamped and hashed before validation outcomes are measured.

## Outcomes

- Primary: prospective top-k qualified-candidate rate and realized selection gain.
- Secondary: selection regret, rank correlation, prediction error with units, 90% interval coverage/width, subgroup calibration, abstention, cost/time per qualified candidate, assay value-of-information and farmer/processor utility.
- Product metrics: directly weighed pulp/seed/shell/reject fractions, mass-balance closure with uncertainty, extraction throughput/labour, storage loss and blind sensory preference.

## Sensory design

Cross source region with consumer region to avoid confounding fruit origin with familiarity. Randomize coded samples and serving order. Record participant repeats separately from tree-level biological replication. Require ethics review, allergy/safety screening, consent and traceable food-safety approval before tasting.

## Statistical requirements

Pre-register primary outcomes, smallest effect of interest, power, multiplicity, missingness, exclusion criteria and confidence-interval method. Do not claim success from underpowered subgroup analysis. Report all sample flow and exclusions.

No experiment or sensory study has been conducted under this protocol.


## Uncertainty and assay allocation

Compare policies using paired policy differences at the independent site-season/family/provenance block level. Bootstrap those independent block differences, not fruit-level rows or assay injections. With few independent blocks, confidence intervals remain fragile; report the number of blocks and avoid a superiority claim.

For prospective selection, prefer a pre-registered absolute qualification threshold when one exists. A top-quartile threshold computed from the evaluation cohort is a descriptive ranking metric, not a stable product qualification standard.

For calibration, report interval coverage and mean interval width together; wide intervals can achieve nominal coverage while being operationally unhelpful. For assay allocation, calculate expected loss reduction from a declared decision model and compare it with assay cost in the same units. Preserve negative net value rather than forcing a positive value-of-information result.
