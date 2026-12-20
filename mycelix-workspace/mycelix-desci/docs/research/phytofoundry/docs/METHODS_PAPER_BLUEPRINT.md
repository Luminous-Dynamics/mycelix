# Methods paper blueprint: from specimens to cultivars

## Working title

**From Specimens to Cultivars: Evidence Graphs and Prospective Decision Benchmarks for Underutilized Perennial Fruit Domestication**

Alternative: **Decision-Centric Predictive Domestication for Data-Sparse Indigenous Fruit Crops**

## Paper type and intended contribution

Methods/framework paper with a reproducibility case study. The intended contribution is not an unvalidated AI crop predictor. It is a reusable method for maintaining biological-unit identity, integrating heterogeneous fruit-quality evidence, selecting assays adaptively, and evaluating prospective breeding decisions in under-characterized perennial fruit crops.

Potential venues to evaluate after results exist: *Plant Phenomics*, *Horticulture Research*, *New Phytologist* (Perspective/Methods fit must be checked), or a crop-specific open methods journal. Venue suitability is not yet assessed.

## Central thesis

For data-sparse perennial fruit domestication, the limiting step is often not a lack of model capacity but the inability to connect observations to the correct biological unit and make cost-effective decisions from sparse, heterogeneous, environmentally confounded evidence.

## Testable research questions

1. How often do published and public crop datasets leave tree, accession, fruit, pooled sample, biological replicate and technical replicate relationships ambiguous?
2. Does specimen-centric evidence modelling reduce false joins and technical-replicate inflation compared with a flat accession-level table?
3. Does a decision-centric selection policy improve prospective top-k qualified-candidate rate or realized product value over expert, random/stratified and conventional statistical baselines?
4. Can inexpensive RGB/mass/geometry/NIR measurements reduce reference-lab burden while preserving prospective decision utility across cultivars, sites, seasons and devices?
5. Does tree-to-product evaluation alter selection rankings compared with fruit-composition-only rankings?

## Proposed contributions

### C1. Biological evidence graph

Typed entities for provenance, population, individual tree, clone, family, plant, fruit, tissue, extract, assay and observation. Typed relationships have evidence grades, immutable source-local identifiers and reversible reconciliation. A string match never proves same physical specimen.

### C2. Decision-utility benchmark

Leakage-resistant grouped partitions, frozen shortlists, pre-registered thresholds, top-k enrichment, realized gain/regret, interval coverage and width, external sensor RMSEP, cost/time per qualified candidate, and assay value-of-information.

### C3. Adaptive phenotyping protocol

A two-stage or multi-stage measurement ladder: low-cost morphology and imaging, portable optical measurements with crop-specific calibration, then specialist reference assays on strategically selected and sentinel specimens. Random/stratified sentinels are retained to estimate active-learning selection bias.

### C4. Tree-to-product Pareto framework

Fresh-eating, processing, nutrition, resilience and community product profiles, with hard gates for identity, safety, biodiversity rights and conservation.

### C5. Indigenous-fruit evidence reconstruction case

Use *Strychnos spinosa*, *Mimusops zeyheri* and the five-species ARC phenolics dataset to demonstrate the method's ability to preserve uncertainty and expose cohort/measurement blockers. The five-species XLSX has not yet been acquired. The *Strychnos* links are not verified at physical-tree level. The *Mimusops* raw data are unavailable. These limitations must be resolved or the first paper must remain a methods proposal/protocol paper.

## Minimum viable study before claiming results

- At least one species with traceable individual trees or authenticated clonal lineages.
- Raw observations and full protocol metadata, including maturity, tissue, units, assay batch and biological/technical replicate hierarchy.
- Sufficient independent trees/families and site-season blocks based on prospective power analysis.
- At least one future-season or held-out provenance validation.
- A frozen shortlist before validation measurements.
- Expert and statistical baseline selection policies.
- Independent reference assays and blinded sensory evaluation for the relevant product profile.
- Cost, time and labour accounting through processing/storage where the claim includes product economics.
- Independent review of specimen links and analytical chemistry.

## Analysis plan

- Descriptive audit first: missingness, cohort flow, entity hierarchy, assay and batch structure.
- No row-level random split when observations are nested within tree/clone/family.
- Primary evaluation on paired independent blocks; use cluster-level uncertainty, not fruit/injection-level bootstrap.
- Report both point estimates and uncertainty, plus subgroup calibration.
- Report negative and null results.
- Separate measured outcomes, model predictions, literature claims, in-vitro results and consumer preference.
- Compare expert selection, random/stratified selection, single-trait ranking, transparent multi-trait index, BLUP/GBLUP when eligible, regularized ML when N justifies it, and active-learning assay allocation.
- Ablation: specimen identity evidence, sentinel sampling, sensor calibration transfer and product-specific objectives.

## Falsification criteria

The approach does not demonstrate an advantage if:
- specimen-centric records do not reduce ambiguous or incorrect joins;
- models fail prospective or grouped held-out tests;
- active assay allocation performs no better than uniform or stratified allocation at equal cost;
- apparent assay savings reduce selection utility or increase false acceptance;
- product-specific selection does not improve a measurable consumer/processor/farmer outcome;
- results are not reproducible across independent sites/seasons.

## Current data and readiness limitations

- Five-fruit phenolics XLSX: public dataset metadata/preview known; raw workbook not retrieved.
- *Strychnos*: SSR sample map/pooling ambiguity remains; 2026 chemistry units/calibration and physical specimen identity need review.
- *Mimusops*: source-region and consumer-region confounding; only a subset sequenced; raw tree-level data not available.
- No prospective biological selection study has been conducted by PhytoFoundry.

Therefore this is a paper blueprint, not a manuscript claiming experimental superiority. The first publishable result may be a registered protocol and data-quality methods note, followed by a prospective biological validation paper.
