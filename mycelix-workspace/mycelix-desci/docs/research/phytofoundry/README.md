# PhytoFoundry — evidence-first fruit discovery and domestication

**Status:** research profile/design specification; not a validated crop-breeding product.  
**Date:** 2026-12-16  
**Integration:** domain profile over the existing Mycelix-DeSci scientific evidence kernel.

PhytoFoundry develops reproducible methods to discover, characterize, select, domesticate and validate fruit crops, initially focusing on underutilized Southern African species.

## v0.8 changes

- Separates biological entities from fruits, tissue samples, extracts, technical replicates and assay injections.
- Requires primary evidence beyond accession/morphotype labels for verified physical identity.
- Adds non-destructive workbook inventory and JSONL observation-validation tools in the companion research package.
- Adds prospective selection, tree-group leakage, interval calibration, cross-cultivar transfer and mass-balance metrics.
- Reframes the target as tree-to-product value: propagation, harvestability, edible fraction, processing, storage, market access and ecology.
- Adds updated 2026 genomic, sensor-transfer and South African postharvest research.
- Reuses Mycelix-DeSci's canonical evidence kernel; no competing ledger, trust score or identity authority.

## Initial research cases

- Strychnos spinosa: morphology, SSR, nutrition, metabolomics and digestion evidence reconstruction.
- Five-fruit ARC phenolics dataset: Dovyalis caffra, Carissa edulis, Dovyalis longispina, Vangueria infausta and Sclerocarya birrea.
- Mimusops zeyheri: crossed source/consumer-region sensory design and nuclear-genetic identity.
- Marula, wild medlar and Kei apple: provenance, propagation and product-specific qualification.

## Evidence status

- Five-fruit Mendeley dataset is CC BY 4.0. The Mendeley record and two GALA PDF previews were reviewed; the 282 KB XLSX is identified by filename but has not been acquired or inspected.
- Strychnos study labels overlap at morphotype-panel level; physical tree/sample identity is not proven.
- Mimusops published aggregate statistics were arithmetically reproduced earlier; raw data and causal interpretation were not reproduced.
- Synthetic fixtures validate software contracts only, not biological performance.
- No field/lab work, germplasm collection, new cultivar, health claim or institutional collaboration is claimed.

## v0.8 files

- docs/PROGRAMME_UPDATE_0.8.md — paradigm shifts and tree-to-product strategy
- docs/SOTA_2026.md — current frontier and transfer limitations
- docs/DATASET_ACQUISITION_STATUS.md — five-fruit workbook access status
- docs/PROSPECTIVE_TRIAL_PROTOCOL.md — prospective selection and sensory design
- docs/VALIDATION_STATUS_v0.8.md — explicit local and exact-head remote validation boundary
- docs/INDUSTRY_BENCHMARK_2026.md — named companies and stage-maturity comparison
- docs/METHODS_PAPER_BLUEPRINT.md — prospective publishable methods contribution
- schema/observation-0.8.schema.json — specimen/sample/replicate-aware observation contract
- tools/audit_workbook.py — non-destructive XLSX inventory
- tools/validate_observations.py — JSONL schema and semantic validation
- benchmarks/decision_metrics.py — prospective selection and data-integrity metrics
- data/COMPETITIVE_BENCHMARKS.csv — proposed benchmark targets
- data/OPEN_BLOCKERS.csv — unresolved evidence and release gates
- data/INDUSTRY_COMPARISON.csv — source-graded company and institutional comparators

## Validation boundary

The companion v0.8 research package includes local scripts and synthetic tests. A passing software check does not validate biological measurements, crop quality, food safety, field performance or Mycelix production integration. The raw five-fruit XLSX remains un-ingested.

## Selected references

- Five-species dataset, DOI 10.17632/f67xvywyjz.1: https://data.mendeley.com/datasets/f67xvywyjz/1
- Strychnos SSR study: https://pmc.ncbi.nlm.nih.gov/articles/PMC10421500/
- Fruit agriculture multi-omics review: https://doi.org/10.3389/fpls.2025.1707289
- Genomic forecasting for fruit trees: https://doi.org/10.1111/nph.71352
- Cross-cultivar apple SSC calibration transfer: https://doi.org/10.1016/j.foodres.2026.120436
- South African underutilized-fruit postharvest review: https://doi.org/10.17660/ActaHortic.2026.1460.41
- South African DFFE bioprospecting guidance: https://www.dffe.gov.za/bioprospecting-economy
