# PhytoFoundry — evidence-first fruit discovery and domestication

**Status:** research profile/design specification; not a validated crop-breeding product.  
**Date:** 2026-12-16  
**Integration:** domain profile over the existing Mycelix-DeSci scientific evidence kernel.

PhytoFoundry develops reproducible methods to discover, characterize, select, domesticate and validate fruit crops, initially focusing on underutilized Southern African species.

## v0.7 changes

- Prospective selection utility replaces retrospective model score as the primary success criterion.
- Biological units are explicit: population, provenance, tree, clone, family, fruit, pooled sample, tissue sample, extraction and technical replicate.
- Accession/morphotype labels are aliases or categories, never proof of physical specimen identity.
- Product-specific Pareto profiles replace one universal “best fruit” score.
- Grouped, site/season-held-out and forward-in-time validation are required.
- Identity, food safety, rights and conservation are non-compensable qualification gates.
- The profile reuses the existing Mycelix-DeSci canonical event/evidence system. It does not create a second trust score, identity registry or mutable claim store.

## Initial research cases

1. *Strychnos spinosa*: reconstruct morphology, SSR, nutrition, metabolomics and digestion evidence.
2. Five-fruit ARC phenolics dataset: *Dovyalis caffra*, *Carissa edulis*, *Dovyalis longispina*, *Vangueria infausta* and *Sclerocarya birrea*.
3. *Mimusops zeyheri*: audit sensory source/consumer-region confounding and the phenotype/genotype sample denominator.
4. Marula, wild medlar and Kei apple: provenance, propagation and product-specific qualification.

## Evidence status

- Mendeley dataset DOI 10.17632/f67xvywyjz.1 is CC BY 4.0; metadata and a PDF accession-code preview were reviewed. The raw XLSX is not yet ingested.
- *Strychnos* labels overlap across publications at morphotype-panel level; physical tree/sample identity is not proven.
- Published *Mimusops* aggregate statistics were arithmetically reproduced in earlier local work; raw observations and causal interpretation were not reproduced.
- Synthetic benchmark fixtures test software calculations only, not biological performance.
- No field collection, laboratory experiment, cross, genetic transformation, regulatory submission or institutional collaboration is claimed.

## Files

- [PROGRAMME_SPEC.md](./PROGRAMME_SPEC.md)
- [PROTOCOL.md](./PROTOCOL.md)
- [BENCHMARKS.md](./BENCHMARKS.md)
- [RIGHTS_AND_SAFETY.md](./RIGHTS_AND_SAFETY.md)
- [DATASET_REGISTER.csv](./DATASET_REGISTER.csv)
- [SOURCE_REGISTER.csv](./SOURCE_REGISTER.csv)
- [WORK_PACKAGES.csv](./WORK_PACKAGES.csv)
- [observation.schema.json](./observation.schema.json)
- [tools/validate_register.py](./tools/validate_register.py)
- [tests/test_validate_register.py](./tests/test_validate_register.py)
- [VALIDATION_STATUS.md](./VALIDATION_STATUS.md)

## Validation

```bash
python3 tools/validate_register.py DATASET_REGISTER.csv
python3 tools/validate_register.py SOURCE_REGISTER.csv
python3 tools/validate_register.py WORK_PACKAGES.csv
python3 -m unittest discover -s tests -v
```

These checks validate local data contracts and scripts only. They do not validate underlying biological measurements, scientific claims or production integration.

## Selected references

- Five-species phenolics dataset, DOI [10.17632/f67xvywyjz.1](https://doi.org/10.17632/f67xvywyjz.1), CC BY 4.0.
- *S. spinosa* SSR study: https://pmc.ncbi.nlm.nih.gov/articles/PMC10421500/
- *S. spinosa* nutrition study: https://doi.org/10.1007/s10722-024-01982-9
- *S. spinosa* metabolomics study: https://doi.org/10.1016/j.sajb.2026.10.018
- Digital orchard review: https://doi.org/10.3389/fpls.2025.1725617
- Genomic forecasting in fruit trees: https://doi.org/10.1111/nph.71352
- South African DFFE bioprospecting guidance: https://www.dffe.gov.za/bioprospecting-economy
