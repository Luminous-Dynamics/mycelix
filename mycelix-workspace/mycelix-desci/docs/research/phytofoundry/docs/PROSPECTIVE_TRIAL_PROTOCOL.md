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
