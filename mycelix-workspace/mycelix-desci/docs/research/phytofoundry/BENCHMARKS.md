# PhytoBench Fruit v0.7 — benchmark and SOTA comparison

## Competitive claim policy

Do not claim “better than SOTA” without a frozen dataset, disclosed baselines, leakage-resistant split, adequate power, external validation and prospective outcomes. Targets below are hypotheses, not achieved results.

## Required baselines

1. Random and stratified-random selection.
2. Expert breeder/grower selection under preregistered criteria.
3. Single-trait phenotypic ranking.
4. Transparent multi-trait index.
5. Mixed model / BLUP or GBLUP where pedigree/genotype and design support it.
6. rrBLUP/GBLUP and multi-trait or G×E versions where justified.
7. Tree-based models where sample size supports them.
8. Deep-learning/multimodal challengers only where sample size and data volume justify them.

Models must use the same eligible training data and a documented tuning budget.

## Leakage-resistant evaluation

- tree-held-out: all fruits/assays from one tree remain in one fold;
- family/provenance-held-out;
- site-season-held-out;
- forward-in-time;
- instrument/batch-held-out;
- prospective frozen shortlist before new outcomes are known.

Random row-level splitting is exploratory only when repeated measurements occur within trees.

## Metrics

**Selection:** top-k precision/hit rate, enrichment over random/expert, realized selection gain, regret, expected utility under product-specific profiles, cost/time per qualified candidate, value of information per assay cost.

**Prediction:** RMSE/MAE with units, rank correlation, interval coverage and width, calibration by environment/population, subgroup error, abstention rate and error among accepted predictions.

**Sensor transfer:** bias, RMSEP, MAE, calibration slope/intercept, independent cultivar/provenance/season/maturity/device validation, recalibration burden, threshold false-acceptance rate.

**Product/processing:** directly weighed pulp, seed, shell, rejects and process loss; mass-balance closure with uncertainty; edible fraction; throughput/labour per kg edible product; storage/quality retention; blind sensory preference.

## Proposed qualification targets

| Measure | Target | Meaning |
|---|---:|---|
| Prospective top-k enrichment | ≥1.10× strongest eligible baseline | Relative enrichment, not 10 percentage points |
| Nominal 90% interval coverage | 85–95% overall; inspect subgroups | Also report interval width |
| Known tree/source leakage | 0 | Enforced by split construction |
| Model-ready record unit completeness | 100% | No missing/implicit unit or basis |
| Silent identity merges | 0 | Hard invariant |
| Sensor external-transfer RMSEP degradation | ≤20% | Otherwise recalibrate or abstain |
| Reference-assay reduction | ≥30% at non-inferior decision utility | Must be prospective, not simulated |
| Safety/rights gates | 100% passed before qualification | Non-compensable gates |

Report confidence intervals and minimum detectable effects. Underpowered trials remain underpowered; do not weaken criteria after seeing results.

## Product-specific Pareto fronts

- fresh eating: blind sensory preference, aroma, texture, convenience, shelf quality;
- processing: edible fraction, extraction, flavour/colour stability, throughput, storage;
- nutrition: safe edible serving, verified composition, bioaccessibility where measured, antinutrient/toxin constraints;
- resilience: survival, yield stability, water productivity, phenology under stress;
- farmer/community: establishment cost, propagation availability, labour, market access, local preference and benefit-sharing.

Show non-dominated candidates with uncertainty. A winner is use-profile-specific.

## Industry comparison

| Capability | Commercial breeders | Academic crop projects | PhytoFoundry niche |
|---|---|---|---|
| Elite germplasm and scale | Strong | Variable | Partner rather than duplicate initially |
| Multi-year trial networks | Strong in major crops | Project-dependent | Auditable local/community-relevant validation |
| Omics and molecular methods | Strong, capital-intensive | Often strong | Reproducible sample identity and integration |
| Proprietary pipelines | Strong | Less common | Open methods and transparent decision evidence |
| Neglected indigenous crops | Uneven investment | Variable local expertise | Concentrate on under-served crop diversity |
| Farmer/consumer/product integration | Mature in priority markets | Often limited | Product-specific value from the start |
| Evidence provenance | Internal systems vary | Data practices vary | Explicit source/sample/method lineage |

The realistic wedge is not immediate superiority over major apple/citrus/berry breeders. It is lower-cost, trustworthy decisions for under-characterized indigenous crops.

## Adversarial cases

Duplicate fruits from one tree split across train/test; accession-label collisions; clonal replicates treated as independent genotypes; missing maturity/unit/basis; assay batch confounded with species; sensory region confounded with fruit source; unexplained extremes; apparent recovery >100% mislabeled as human bioavailability; strong one-site accuracy but poor new-site calibration; non-random missingness hidden by complete-case analysis.

The benchmark must detect, flag or abstain. Synthetic adversarial tests validate software contracts only.


## Statistical upgrade: fixed thresholds and independent-cluster uncertainty

- Use a pre-registered absolute qualification threshold for the primary top-k hit/enrichment endpoint whenever a defensible target exists. A top-quartile threshold calculated from the same evaluation cohort is descriptive, not a stable qualification standard.
- Report interval coverage **and** mean interval width; coverage alone rewards unhelpfully wide intervals.
- Compare selection policies on paired, independent site-season/family/provenance blocks and bootstrap those block-level differences. Fruit-level observations and assay injections nested in one tree are not independent bootstrap units.
- Report the number of independent blocks and avoid broad superiority claims from very small cluster counts.
- Assay value-of-information must use a declared decision-loss model and a cost in commensurate units. Negative net value must remain visible.

The code includes fixed-threshold enrichment, mean interval width, cluster-bootstrap confidence intervals and value-of-information calculations. These are decision-support metrics, not evidence that a real breeding policy has improved outcomes.
