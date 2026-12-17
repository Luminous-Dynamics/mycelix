# Q-MAGE Benchmark Protocol v0.1

**Purpose:** establish a falsifiable route to differentiation against crystallographic, phonon, materials-ML, and scientific-workflow state of the art. Do not claim superiority from internal fixtures or synthetic examples.

## Benchmark governance

Every benchmark release must freeze and hash: dataset snapshot, train/validation/test assignments, structures, tolerances, software versions, comparator commands, numerical conventions, scoring code, and expected result schema. Keep development fixtures separate from hidden evaluation sets. Publish failures, abstentions, unavailable runs, and per-domain results. Never remove hard cases after seeing results without issuing a versioned benchmark change.

Required split strategies include prototype-family holdout, composition-system holdout, temporal holdout, and (where applicable) leave-element-out or leave-defect-family-out. Random structure splits alone are insufficient because polymorphs and near-duplicates can leak across partitions.

## Benchmark families

| ID | Family | Primary question | Independent comparators | Required measures |
|---|---|---|---|---|
| QMB-020 | Crystal symmetry conformance | Are the full operation sets, translations, permutations, settings, and tolerance boundaries correct? | Spglib; curated crystallographic reference cases | exact operation-set precision/recall; false-positive count; closure; permutation composition; tolerance sensitivity; abstention |
| QMB-021 | q-star and little-group conformance | Are reciprocal transforms, star arms, unitary and antiunitary little groups correct? | Phonopy; independent exact-rational oracle; Bilbao where applicable | exact arm-set match; group orders; antiunitary classification; boundary-condition coverage |
| QMB-022 | Mode representations and invariant algebra | Do mode matrices satisfy group relations, and are generated invariants complete and symmetry-valid? | Phonopy symmetry-adapted modes; ISODISTORT/ISOTROPY; independently coded symbolic checker | representation multiplication residual; unitarity; character/irrep agreement; invariant leakage; completeness on tractable groups |
| QMB-023 | Phonon physics | Are frequencies, eigenvectors, unstable modes, and their uncertainty reproducible across methods? | DFT/DFPT and finite-displacement references; Phonopy; published frozen reference data | frequency MAE/RMSE by branch and q-region; unstable-mode precision/recall; eigenvector overlap; convergence curves; cost |
| QMB-024 | Finite-temperature phase behavior | Are anharmonic/free-energy and transition predictions valid beyond the harmonic approximation? | SSCHA, TDEP, quasi-harmonic methods, available experimental measurements | transition-temperature error with intervals; free-energy differences; phase-boundary coverage; hysteresis/path dependence where measured |
| QMB-025 | MLIP transfer and abstention | Does a potential preserve the relevant physics out of distribution, and know when it does not? | MACE, CHGNet, M3GNet, SevenNet, Equiformer-family and current leaderboard entrants | energy/force/stress errors; stability-screening precision/recall/F1/DAF; MD failure rate; OOD calibration; selective risk/coverage; energy per atom-step |
| QMB-026 | Evidence and workflow reproducibility | Can an independent party reconstruct every declared result from frozen inputs? | AiiDA, atomate2/jobflow, NOMAD and native workflow provenance | exact artifact-hash verification; replay success; missing-provenance rate; version drift; time-to-reproduce; stale/unsafe dependency detection |
| QMB-027 | Experimental prediction and counterprediction | Do preregistered predictions survive blind experimental comparison and independent analysis? | XRD, Raman, INS, calorimetry, transport, microscopy and synthesis reports, depending on property | preregistered prediction error; calibration; independent sample replication; negative controls; non-supporting and inconclusive results |
| QMB-028 | Active-learning value of information | Does each expensive calculation or experiment reduce decision uncertainty efficiently? | Random, uncertainty-only, diversity, Bayesian optimization, expert-selected acquisition | decision regret; verified discoveries per CPU/GPU-hour and lab-hour; calibration; diversity; stopping regret |

## Advancement gates (targets, not achieved results)

1. **Symmetry:** 100% exact operation-set agreement on the frozen canonical reference suite for the declared supported domain. Zero false-positive symmetry operations. Out-of-domain inputs must return explicit unsupported/abstain, not a guessed group.
2. **q-star:** 100% exact arm-set agreement for exact-rational q-points; zero inferred rationality from float-only inputs; full closure and inverse tests for operation actions.
3. **Representation:** all declared matrices satisfy group multiplication and unitarity within a published numerical tolerance; no unreported degeneracy splitting/merging; comparison includes antiunitary cases.
4. **Invariant compiler:** exact rational coefficient construction where feasible; zero false invariants; completeness proved or bounded against independently generated orbit/Reynolds averages on finite reference groups. Unsupported nonsymmorphic phase factors block qualification.
5. **Physics:** report branch-resolved errors, soft-mode classification, convergence, and uncertainty. No universal cm^-1 or meV threshold is valid across all materials and methods; define thresholds before each property benchmark and use experimental resolution / scientific decision tolerance.
6. **Uncertainty:** publish 50/80/90/95% empirical coverage with confidence intervals, proper scores, risk-coverage curves, and OOD strata. Require abstention under severe shift; do not optimize a scalar ECE alone.
7. **Reproducibility:** 100% hash match for frozen local artifacts; 100% provenance completeness for required fields; no `complete` disposition when a required comparator is `not_run`, `unavailable`, `inapplicable`, or `fail`.
8. **Discovery:** compare Pareto fronts at matched fidelity and cost. Report precision, recall, F1, DAF, false-discovery count, calibration, and CPU/GPU/lab cost separately. Never let a combined score hide failed stability or reproducibility gates.

## Fair SOTA comparisons

- Spglib/Phonopy/ISODISTORT/Bilbao are specialist engines; compete on cross-engine conformance, end-to-end traceability, and verified hand-offs, not on replacing their mature numerical implementations.
- Matbench Discovery is a task-oriented ML crystal-stability benchmark. Match its exact dataset snapshot, split, label construction, evaluation code, and cost accounting before comparing. Include its task-specific metrics but also test phonons, finite-temperature behavior, domain shift, and experiments.
- AiiDA, atomate2/jobflow, FireWorks, and NOMAD address workflow execution, task graphs, and scientific data/provenance. Differentiate by linking computation outputs to narrowly scoped claims, explicit evaluation states, uncertainty dimensions, and independent attestations while preserving interoperability.
- DFT is a reference approximation, not absolute truth. Cross-functional and cross-code comparison, convergence, finite-temperature effects, and experimental comparisons remain necessary.

## Red-team cases

Include skew cells where naive fractional rounding fails; centered conventional cells with multiple translations; near-symmetry distortions around tolerance boundaries; exact and inexact q-points; q points on zone faces/edges; nonsymmorphic screw/glide operations; antiunitary little groups; degenerate subspaces; near-instability phonons; imaginary-mode sign changes under convergence; MLIP extrapolation to unseen chemistries; dataset duplicates; changed pseudopotential libraries; artifact corruption; clock/version drift; model overconfidence; and intentional false metadata.

## December 2026 baseline snapshot

The 4 December 2026 perspective by Ko, Bernales, and Aspuru-Guzik, *Foundational potentials for molecules and materials*, describes foundation potentials as useful for high-throughput screening and preliminary prediction in well-represented domains, while emphasizing that cross-domain quantitative reliability, applicability-domain detection, uncertainty, targeted high-fidelity data, and lifecycle costs remain central challenges. Report reference-data generation, pretraining, adaptation, memory, inference, and energy/cost rather than raw throughput alone.

The perspective reports a Matbench Discovery unique-prototype snapshot with EquiformerV3+DeNS-OAM at F1 0.931, precision 0.928, recall 0.933, and DAF approximately 6.1; the perspective states that this leaderboard was accessed 9 August 2026. **Do not label this result as a v1.3.1 run without matching commit-level provenance:** the Matbench Discovery GitHub release history dates v1.3.1 to 11 September 2026 and describes it as a package fix. The score snapshot and package release are distinct provenance items until their exact data/code commit is matched. The Matbench Discovery project also cautions that its leaderboard is task-specific and does not characterize every aspect of a model's ability to drive materials research. Match the exact benchmark release, data snapshot, DFT hull reference, split, and scoring code before making any numerical comparison.

A 9 December 2026 *Nature Machine Intelligence* review, *Six open questions in machine-learned interatomic potential foundation models*, explicitly frames foundational MLIPs as a fast-moving field with important unanswered questions. This reinforces the strategy: do not assume a single foundation potential is universally transferable. Improve the reliability of *decisions* by combining applicability-domain tests, calibrated uncertainty, independent high-fidelity references, experimental counterchecks, and reproducible evidence. Optimize a Pareto frontier over decision quality, abstention, transfer, and full lifecycle cost.

References for this dated snapshot: [Ko et al., 4 Dec 2026](https://doi.org/10.1088/3050-287X/aec468); [Creed et al., 9 Dec 2026](https://doi.org/10.1038/s42256-026-01324-7); [Matbench Discovery v1.3.1 release history](https://github.com/janosh/matbench-discovery/releases); [Matbench Discovery scope and caveat](https://github.com/janosh/matbench-discovery).

## Existing ecosystem references

- [Spglib documentation](https://spglib.readthedocs.io/en/stable/) — symmetry operations, space-group identification, Wyckoff assignment, and structure refinement.
- [Phonopy crystal symmetry](https://phonopy.github.io/phonopy/symmetry.html) and [symmetry-adapted phonon irreps](https://phonopy.github.io/phonopy/phonon-irreps.html) — Crystal tolerances, little groups, antiunitary operations, and mode subspaces.
- [ISODISTORT](https://iso.byu.edu/isodistort.php) — structural distortion modes induced by parent-space-group irreducible representations.
- [Bilbao Crystallographic Server DIRPRO](https://cryst.ehu.es/rep/dirpro.html) — direct products of space-group irreducible representations.
- [Matbench Discovery](https://github.com/janosh/matbench-discovery) and its [2025 framework paper](https://doi.org/10.1038/s42256-025-01055-1) — task-based evaluation of ML energy models for crystal discovery.
- Ko, Bernales, and Aspuru-Guzik, [*Foundational potentials for molecules and materials*](https://doi.org/10.1088/3050-287X/aec468), *AI Science* (4 December 2026) — current review of foundation-potential coverage, transfer, uncertainty, high-fidelity sampling, and lifecycle cost.
- [AiiDA](https://aiida.readthedocs.io/projects/aiida-core/en/stable/intro/index.html) — computational workflow provenance graphs.
- [atomate2](https://materialsproject.github.io/atomate2/user/index.html) — computational workflow automation for materials calculations and phononic independence.
- [NOMAD data and workflow model](https://docs.nomad-lab.eu/explanation/data.html) — schema-based scientific archives and workflow provenance.

## Publication rule

A benchmark result must include the manifest, frozen input hashes, executable command, software versions/commits, raw output hashes, metric code version, and a clear status (`pass`, `fail`, `not_run`, `unavailable`, `inapplicable`). An internal benchmark pass is not a live comparison until the independent comparator was actually run. An independent computational reproduction is not an experiment.
