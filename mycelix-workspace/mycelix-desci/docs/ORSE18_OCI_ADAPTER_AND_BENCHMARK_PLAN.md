# ORSE-18 / OCI: provenance-to-correlation adapter and benchmark plan

**Status:** research specification; not implemented as a covariance solver. This document coordinates Mycelix ORSE-18/#6917, Position OCI/#6440, Symtropy correlation-aware sensing/OCI, and Symthaea evidence-update research.

## Executive boundary

Do not turn a typed lineage graph into a covariance matrix.

The programme has three non-interchangeable layers:

1. **Structural provenance (Mycelix):** which sensors, calibrations, datasets, transformations, clocks, power sources, organizations and model artifacts are declared upstream of an observation.
2. **Statistical dependence (Symtropy):** numerical covariance/cross-covariance information or a defensible admissible set of such matrices, derived from calibration data, physical assumptions and model uncertainty.
3. **Empirical claim support (Symthaea/DeSci):** whether the observed data support a claim under the declared history, likelihood model, operating regime and evidence provenance.

A shared lineage node may rule out an unjustified independence assumption, but it does not imply correlation coefficient 1. No declared common node does not imply zero correlation. A signed inventory is an authenticated declaration, not proof of completeness.

## Why OCI matters

Pedroso, Batista and Heemels introduced Overlapping Covariance Intersection (OCI) to use partial structural knowledge of correlation across multiple sources. The paper formalizes feasibility conditions and a family-optimal semidefinite-programming formulation for robust distributed estimation:

- Leonardo Pedroso, Pedro Batista, W. P. M. H. Heemels, *Overlapping Covariance Intersection: Fusion with Partial Structural Knowledge of Correlation from Multiple Sources*, IEEE Transactions on Automatic Control, early access 28 August 2026, DOI: [10.1109/TAC.2026.3728727](https://doi.org/10.1109/TAC.2026.3728727).
- Author/publication metadata: https://researchportal.ulisboa.pt/en/publications/overlapping-covariance-intersection-fusion-with-partial-structura/
- Related 2026 unified family-optimal CI/SCI SDP result: DOI [10.1109/LCSYS.2026.3698437](https://doi.org/10.1109/LCSYS.2026.3698437).

OCI is a relevant mathematical baseline, not a result that Luminous can claim to have improved merely by adding lineage metadata.

## Proposed owner boundaries

- Mycelix Position v2 (#6412): owner-native observation, estimate, prediction, time evidence, calibration references and failure-domain references.
- Mycelix ORSE-18 (#6917): claim-scoped typed lineage snapshots, append-only corrections, dependency queries, and honest unknown/shared/no-declared-path outcomes.
- Mycelix Position OCI research (#6440): map partial structural overlap into an admissible covariance structure and evaluate OCI feasibility/optimality.
- Symtropy correlation-aware sensing (#6512): numerical covariance models, finite-latent/common-mode experiments, sensitivity and sensing decisions.
- Symtropy ORSE-Bench (#8040): benchmark protocol and source-lineage scenario families.
- Symthaea history-conditional evidence update (#14514) and robust coupling work (#14448): evidence likelihood/coupling, not a substitute for Gaussian covariance fusion.

No project should create a duplicate Position schema, DeSci event store, authority engine, covariance registry or agent protocol.

## Adapter contract (future implementation)

A later adapter may consume a Mycelix lineage projection and emit a *structural constraint object*, not numeric covariance values. The object should include:

- claim/profile/version and snapshot/event references;
- exact observation artifact IDs;
- node and edge commitments;
- typed common ancestors by relevant failure mode;
- unknown/incomplete inventory declarations;
- source/identity/calibration/time/configuration references;
- provenance qualification state and validity scope;
- explicit statement that all dependency declarations are issuer assertions unless independently qualified.

The OCI solver input must separately include numerical objects with provenance:
- state/measurement model matrices and units;
- marginal error covariance estimates or intervals;
- admissible cross-covariance block constraints;
- calibration dataset IDs, calibration epochs and holdout protocol;
- assumptions and operating-regime applicability;
- conservative fallback when numerical bounds are unavailable or infeasible.

Never synthesize covariance magnitudes from node count, edge count, source-key count, failure-mode labels, reputation, or organizational diversity.

## Exact benchmark design

### Baselines

1. Centralized BLUE/Kalman fusion with the *true full joint covariance*, only in cases where the benchmark knows it. This is the accuracy/efficiency oracle, not a deployable unknown-correlation baseline.
2. Standard Covariance Intersection with trace-optimal and log-determinant-optimal weights.
3. Split Covariance Intersection (SCI).
4. Published/reference OCI family-optimal SDP implementation.
5. Mycelix/Symtropy current fixed-weight pairwise CI implementation (including the 0.5-weight path) as an implementation baseline, not labelled as OCI.
6. Symtropy finite latent common-mode covariance model as an ablation.
7. OCI with and without the Mycelix structural constraint adapter.

### Exact-known small-instance oracle

Generate reproducible joint covariance matrices for 2–6 estimates. Preserve the exact block structure, then redact selected cross-covariance values while exposing only the structural overlap pattern to candidate methods. The evaluator retains the full matrix as hidden truth.

Cases should include:
- fully independent sources;
- fully shared common-mode components;
- partially overlapping latent factors;
- different common causes on different subsets;
- shared infrastructure but independent measurement pathways;
- hidden common cause omitted from the submitted lineage graph;
- contradictory or over-broad lineage annotations;
- infeasible covariance constraints;
- numerical near-singularity and poor conditioning;
- temporally varying correlations and calibration drift.

### Metrics

**Consistency and calibration**
- NEES/NIS where the distributional assumptions and ground truth justify them;
- empirical confidence-ellipsoid coverage by nominal level;
- under-coverage / overconfidence rate;
- calibration by operating regime and time window;
- model-inadequacy and infeasibility detection.

**Estimation quality**
- state RMSE and bias;
- trace, log-determinant and maximum eigenvalue of reported covariance;
- conservative volume/trace gap versus exact centralized oracle;
- OCI objective gap versus the published family-optimal solution.

**Systems cost**
- p50/p95/p99 solver time;
- peak memory;
- communication bytes and required lineage metadata;
- scaling by number of estimates, state dimension, latent factors and graph size.

**Evidence and governance**
- false-independent structural declarations;
- false common-mode declarations;
- unresolved/unknown rate;
- stale calibration/timebase acceptance;
- unauthorized source or policy changes;
- reproducibility across machine/toolchain/solver versions.

### Statistical protocol

- Freeze code, solver versions, random seeds, dataset versions and analysis plan before the protected evaluation.
- Use paired scenarios and equal time/compute/communication budgets.
- Report results by scenario family and operating regime, not only aggregate averages.
- Use family-clustered bootstrap confidence intervals; don't treat variants from one covariance family as independent trials.
- Preserve raw estimator outputs and exact solver status/duality gaps.
- Run mutation tests against the evaluator and hide the full joint covariance from candidate code.
- Publish failures, infeasibility and fallback events, not just successful estimates.

## Acceptance gates for an initial campaign

These are proposed gates, not achieved results:

- 100% exact-known small-instance oracle agreement on feasibility classification.
- No false conservatism claim when the input marginal covariances themselves are not qualified.
- No covariance coefficient inferred from structural lineage labels.
- Empirical coverage reported with confidence intervals and stratified by regime.
- No statistically significant under-coverage on the preregistered in-domain test set.
- Candidate OCI implementation reproduces published reference outputs within declared solver tolerances.
- Any accuracy/efficiency gain over CI/SCI is reported with paired uncertainty intervals and the exact conditions under which it occurs.
- Under hidden common causes or incomplete lineage, the adapter returns unknown/conservative constraints rather than assuming independence.

## Research questions worth pursuing

1. Can claim-scoped provenance be projected into OCI overlap sets without overstating completeness?
2. How should time-varying lineage changes map to time-varying admissible correlation families?
3. Can calibration uncertainty itself be represented as a robust set of covariance bounds, avoiding plug-in point estimates?
4. Can the solver report a useful, explainable failure certificate when the structural/numerical constraint set is infeasible?
5. Can dependency information reduce conservatism while preserving coverage on held-out physical data?
6. How does selective disclosure of lineage affect the feasible correlation set and resulting uncertainty bounds?

## Explicit non-claims

This plan does not claim that:
- TCDQ establishes statistical independence;
- OCI numbers can be recovered from provenance graph topology;
- source diversity proves physical independence;
- a synthetic benchmark establishes industrial validity;
- the Luminous implementation currently beats OCI, CI, SCI, Kalman/BLUE or commercial sensor-fusion products.

The first implementation milestone is the Mycelix typed lineage declaration/projection. A later Symtropy adapter must be a separate, benchmarked numerical-fusion contribution.
