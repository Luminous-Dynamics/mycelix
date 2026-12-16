# PhytoFoundry programme specification v0.7

## Objective

Build a reproducible discovery-to-domestication capability for valuable fruit crops, initially emphasizing underutilized Southern African species. The programme is not a genome-editing pipeline. It chooses the least-invasive scientifically justified route: natural diversity discovery, selection, propagation, conventional breeding, compatible hybridization and, only where justified, targeted engineering subject to safety and regulatory review.

## Paradigm shifts

### 1. Specimen-centric science

The unit of evidence is a traceable biological entity and observation, not a name string. Keep distinct entities for population, provenance, individual tree, clone, family, plant, fruit, tissue/sample, extraction, assay run and technical replicate. A morphotype or genebank accession label may be an alias/category; it is not automatically an individual genotype or physical tree.

### 2. Evidence graph rather than flat joined table

Relationships are typed and evidence-bearing:

- `same_physical_individual`: requires voucher, tag/tree map or equivalent direct evidence.
- `same_clone_or_propagated_lineage`: requires authenticated propagation records.
- `same_accession_label`: nomenclature match only; insufficient for biological pooling.
- `same_morphotype_category`: category membership, not individual identity.
- `candidate_related_material`: uncertain relationship requiring review.

Identity assertions are versioned and reversible. Source identifiers remain immutable; reconciliation adds a qualified edge rather than overwriting source records.

### 3. Decision-centric modelling

A model is useful only if it improves a future selection or assay decision at a defined cost. Report prospective selection gain, regret, top-k utility, calibration and cost per qualified candidate. R² alone is insufficient.

### 4. Product-specific Pareto fronts

Maintain separate profiles for fresh-eating, processing, nutrition, climate resilience and community/heritage objectives. Safety, rights, identity and conservation are hard gates, not compensable weighted attributes.

### 5. Active evidence acquisition

Choose the next observation/assay by expected reduction in decision uncertainty per unit cost. Retain random and stratified sentinels to quantify selection bias; do not assay only model-favoured or visually extreme fruit.

### 6. Perennial-cycle acceleration without false promises

Investigate mature-scion grafting, early-bearing parents, rootstock choice, controlled environments, clonal propagation, marker-assisted early selection, genomic prediction and overlapping generations. Report calendar-time savings only after controlled comparison. Do not assume annual-crop speed breeding transfers directly to long-lived trees.

## Initial research cases

### *Strychnos spinosa*

A valuable evidence-reconstruction case with public morphology, SSR, nutrition, ripening, metabolomics and digestion studies. Priority questions: specimen identity, cohort size, phenotype/genotype mapping, measurement basis, extreme fruit-mass and beta-carotene claims, and plant-part food safety.

### Five-species ARC phenolics dataset

The Mendeley dataset (DOI 10.17632/f67xvywyjz.1; CC BY 4.0) describes UPLC-QToF targeted/untargeted phenolic work on ARC genebank material: *Dovyalis caffra* (ARC1), *Carissa edulis* (ARC2), *Dovyalis longispina* (ARC3), *Vangueria infausta* (ARC4) and *Sclerocarya birrea* (BH8). The raw workbook has not yet been ingested; biological replication and source-tree lineage remain unresolved.

### *Mimusops zeyheri*

A study-design case for sensory source/consumer-region confounding and the difference between phenotype sample count and usable sequence count. Regional preference differences cannot be interpreted as genetic effects until source and consumer regions are crossed.

## Mycelix-DeSci integration boundary

Reuse the canonical scientific evidence kernel:

- research objects for studies, cohorts, protocols and datasets;
- artifacts for articles, supplements, raw data, code and assay outputs;
- atomic claims with precise scope;
- attestations for authorship, measurement, review, consent and correction;
- append-only event streams and versioned assessments.

Do not create a second identity registry, trust score or mutable science-claim store. This profile validates domain payloads before they enter the canonical API; it does not override that API or authorize biological action.

## Claim states

Use explicit states rather than a single confidence number:

- `reported`
- `reproduced_from_aggregate`
- `source_verified`
- `identity_linked`
- `independently_replicated`
- `prospectively_validated`
- `qualified_for_defined_use`

A metabolomic feature may be useful for hypothesis generation but not qualified as a nutrient claim or health claim.

## Non-goals for v0.7

No new cultivar claim; no human health claim from antioxidant or in-vitro digestion assays; no inferred tree identity from matching labels; no within-species genomic model from five species-level records; no plant collection, import/export, cross, transformation, environmental release or commercial use under this specification; no change to canonical DeSci APIs or Commons production zomes.
