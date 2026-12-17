# PhytoFoundry evidence reconstruction and prospective study protocol v0.7

## A. *Strychnos* multi-study evidence reconstruction

### Public evidence to reconcile

- 2022: 42 morphotypes described at Bonamanzi; phenotype-based categories.
- 2023: SSR analysis of 32 morphotypes and 14 primer pairs. Methods describe three plants per morphotype, while marker tables report N=32. Determine whether DNA was pooled, one representative was genotyped, or the denominator changed. Supplement S1 is described as a Nei genetic-distance matrix, not raw individual allele calls.
- 2024: nutritional characterization across morphotypes.
- 2024: ripening/physical characterization; flesh and shell mass basis needs clarification.
- 2026: phenotype, bioactive assays and LC-QTOF-MS across 32 accessions; abstract reports extreme fruit mass and beta-carotene values requiring methods/units review.
- 2026: digestion/bioaccessibility work across 10 accessions; apparent recovery above 100% is an assay recovery/extractability metric, not human absorption.

### Reconciliation procedure

1. Archive source article, supplement and dataset snapshots with URL, version, retrieval date and SHA-256.
2. Extract biological units separately: location, tree, plant, morphotype, accession, fruit, pooled sample, tissue, extraction, assay replicate and marker replicate.
3. Create source-local IDs; preserve original strings and punctuation.
4. Matching codes create only candidate alias/category links.
5. Promote to same individual only with a tree tag/map, voucher, specimen barcode, DNA fingerprint or author-confirmed source record.
6. Promote to same clone/lineage only with authenticated propagation records.
7. Record missingness and denominator changes; do not infer genotype count from collection count or marker table N without method support.
8. Harmonize units, tissue, moisture basis, maturity, extraction, assay standard, calibration and replicate type before cross-study comparison.
9. Keep anomalies with review flags; do not silently delete or winsorize.

### Author clarification questions

**SSR 2023:** Were three plants per morphotype sampled independently? Was DNA pooled? How many DNA extractions and individuals entered each marker table? Can tree IDs, allele calls, electropherograms and sample map be shared? What does S1 represent?

**Chemistry 2026:** What was biological N per accession? Do labels refer to unique trees, pooled fruits or genebank lines? What is the mass basis/maturity stage? For beta-carotene: reference standard, calibration range, dilution, recovery, tissue, fresh/dry basis, chromatograms, replicate N and confirmatory method?

**Digestion 2026:** Are the 10 accessions linked to the 32-accession panel? What is meant by apparent recovery above 100%? What standards/blanks were used? Are raw feature tables and scripts available?

**Ripening 2024:** Were shell/pericarp, pulp and seed directly weighed? Does “whole fruit minus seed” exclude woody shell? Can the per-fruit raw mass table and separation protocol be shared?

### No-go rules

- No genotype-to-chemistry association until specimen/lineage links are verified.
- Do not use the 632.50 mg/100 g beta-carotene report for nutrient claims until units, basis, calibration and independent reference measurement are resolved.
- Retain 1,103–1,328 g mass reports as an extreme reported range, not a typical target. Prior literature includes a value around 1,113 g; the newer values are unusual but not automatically impossible.
- No seed, unripe-fruit or whole-fruit consumption recommendation.
- No health claim from DPPH, total phenolics, metabolomic annotations or INFOGEST data.

## B. Five-species phenolics dataset ingestion

Dataset DOI 10.17632/f67xvywyjz.1, CC BY 4.0. The repository page describes five fruits and UPLC-QToF profiling; a PDF preview lists accession codes. The raw XLSX is not yet ingested.

On acquisition:

1. Verify filename, dataset version and SHA-256.
2. Inventory sheets, hidden sheets, data dictionaries, units and formulas.
3. Separate biological replicates, technical replicates, injection runs, pooled QC, blanks and standards.
4. Resolve sample IDs to genebank material. One code per species is not biological N.
5. Record extraction solvent, tissue, maturity, drying/storage, batch, run order and QC drift correction.
6. Separate targeted, semi-quantified and untargeted features; record identification confidence and standard/MS/MS support.
7. Do not compare absolute concentrations before normalization basis and methods are harmonized.
8. Do not train within-species genomic prediction on five species-level labels.
9. Preserve CC BY 4.0 attribution and source checksum in derived artifacts.

## C. *Mimusops* sensory study correction

Cross fruit origin and consumer origin:

- sample fruit from both regions and multiple trees/populations/seasons;
- randomize blind sample codes and presentation order;
- consumers in both regions taste both source groups;
- model consumer, source population, tree, maturity, season and consumer × source interaction;
- measure matched chemistry/texture covariates;
- genotype exact source trees with suitable nuclear markers;
- preregister power and multiplicity handling; keep participant repeats distinct from tree biological replication.

## D. Prospective selection pilot (design only)

Compare expert selection, a transparent phenotypic index, mixed-model/BLUP where justified, genomic prediction only if eligible data exist, an active-learning/value-of-information policy, and random/stratified sentinels.

Freeze candidate lists, policy and model before held-out outcomes. Group all repeated fruits from one tree in the same split. Hold out provenance/site-season and future seasons. Balance maturity and protocol. Use blinded crossed sensory evaluation. Report missing/rejected samples. Primary outcomes: prospective top-k hit rate/enrichment, realized selection gain, selection regret with uncertainty, calibration/coverage, cost/time per qualified candidate and reproducibility across site-season strata.

This protocol is a design specification; it is not a report of experiments already performed.
