# OPF uncertainty receipts and verifier-relative evidence integration

**Status:** documentation-level integration proposal. This document does not grant source-ingestion authority, verifier authority, policy authority, or operational authorization. No OPF uncertainty module is being merged into Mycelix by this document.

## 1. Decision

OPF should emit reproducible analytical receipts, but it should not create a second source ledger or a competing temporal evidence system.

Reuse the existing Mycelix boundaries:

- `docs/finance/FIN_SYS_SOURCE_PROFILE_V1.md` owns the macro-financial source-adapter contract and normalized source observation identity.
- `tools/economic/temporal-frontier-model/README.md` and [issue #6680](https://github.com/Luminous-Dynamics/mycelix/issues/6680) define verifier-relative causal-frontier semantics.
- OPF supplies typed model and uncertainty outputs, each bound to the exact source releases, model fingerprints, assumptions, units and calibration vintages it consumed.
- Symthaea may use uncertainty diagnostics to propose decision-relevant evidence acquisition; it cannot authorize policy or financial effects.
- Symtropy's benchmark-integrity work governs contamination, hidden holdouts and evaluator leakage.
- A separate institutional authority gate remains necessary for any spending, policy, procurement or other external effect.

## 2. Why the separation matters

A timestamp does not prove that a verifier's distributed state incorporated a source receipt. A model identifier does not prove which executable or coefficients were run. A forecast interval does not prove coverage when calibration residuals are dependent or the distribution changes.

The OPF result must therefore bind:
1. what the model saw;
2. which source and vintage it saw;
3. which executable/model configuration produced the result;
4. which uncertainty class the result represents;
5. which assumptions remain unresolved;
6. which verifier, policy epoch and causal frontier accepted the evidence, if such a certificate exists.

The first five are OPF analytical lineage. The sixth belongs to Mycelix's frontier verifier and must not be synthesized by OPF.

## 3. Source contract reuse: FIN-SYS

The existing FIN-SYS source profile already requires provider/source family, dataset/table/series identity, release/publication date, geography, sector/population, observation period, known-at/retrieved time, unit/denominator/price basis/currency, transformation lineage, source digest, coverage/missingness and revision/supersession relationship.

OPF should consume the resulting source receipt or normalized source record. It should not duplicate:
- BIS/IMF/World Bank adapters;
- SDMX version and dataflow registries;
- source licensing or permitted-use authority;
- revision and supersession history;
- source identity and provenance-family logic.

Every OPF uncertainty result should reference the FIN-SYS receipt IDs and exact transformation profile that supplied its inputs. A reference ID is a pointer, not cryptographic verification.

## 4. OPF uncertainty classes and result receipts

OPF keeps three classes separate.

### 4.1 Parameter uncertainty

The current Python reference provides a dependency-light shifted-Halton Gaussian-copula design and an optional SciPy scrambled-Sobol Gaussian-copula backend (power-of-two draw counts). Both use the same declared marginal and latent-dependence contract. In a finite OPF synthetic stress suite (32 conditions spanning 4/16 dimensions and smooth/discontinuous integrands, 24 replications per condition), scrambled Sobol had lower RMSE in all tested conditions; this is a narrow numerical-method result, not a universal sampler or economic-model superiority claim. Keep both backends and continue broader challenge testing. The sampling receipt records:
- parameter IDs and full marginal specifications;
- unit, evidence status, source references and explicit assumptions;
- latent correlation matrix and the interpretation that it is a Gaussian-copula latent correlation, not generally the transformed marginal Pearson correlation;
- algorithm/version, seed, skip and draw count;
- specification and generated-draw SHA-256 digests;
- a downstream evaluator ID and caller-supplied model/evaluator fingerprint.

A caller-supplied evaluator fingerprint is a declaration; the reference package does not prove that arbitrary callable code is correctly fingerprinted. Production integration should bind a reproducible build artifact, model configuration and exact input digests.

### 4.2 Structural uncertainty

Alternative model structures are retained separately, with model ID, model fingerprint, scenario, metric, period, unit and assumptions. The reported min/median/max/range is descriptive model spread. It is not a confidence interval or a probability distribution over models.

### 4.3 Predictive uncertainty

Forecast disagreement is computed only for matched variable, forecast origin, target, horizon, information vintage, unit and normalization scale. Disagreement is not forecast error.

Split-conformal intervals:
- use strictly pre-origin calibration residuals;
- bind model fingerprint, calibration-set ID, variable/horizon/unit, calibration origins/targets, source references and residual digest;
- use rank ceil((n+1)(1-alpha));
- remain unbounded when the required rank exceeds the available calibration sample;
- emit a finite-sample marginal coverage statement only when an explicit exchangeability basis is declared.

The exchangeability declaration is an assumption, not a proof. Ordinary macro time series are dependent; current OPF conformal logic makes no automatic time-series coverage claim.

## 5. Causal-frontier semantics from Mycelix #6680

OPF must not interpret its own timestamp, source ID or receipt hash as proof that a verifier had incorporated the evidence.

When a result is consumed in a Mycelix verifier context, it should be associated with a frontier query certificate returned by the accepted verifier-relative frontier implementation.

Required semantics:

- **Verified inclusion:** a receipt is called included only when its Merkle inclusion path is checked against an authenticated/trusted checkpoint under the verifier's accepted policy epoch.
- **BeyondCoveredCut:** means only beyond the represented, covered owner prefix. It is not global absence.
- **Indeterminate:** gaps, incomplete coverage, unknown root lineage or unverified proof boundaries remain indeterminate.
- **Concurrent:** incomparable frontiers remain concurrent; do not force them into wall-clock order.
- **Correction:** a later correction changes an as-known-at query only when the correction receipt is in the selected verifier's causal frontier and the lineage is valid.
- **Authority:** a query certificate is evidence, not authority to mutate a treasury, approve a budget, sign a contract or execute a policy.

Mycelix's own temporal-frontier README notes that Merkle inclusion proves a path relative to a supplied root; trusted root authentication, key lifecycle and witness/split-view detection are separate trust boundaries. OPF must preserve those qualifications.

## 6. Research integration points

### Symthaea ORSE-14 — decision-relevant experiment selection

[Symthaea issue #14429](https://github.com/Luminous-Dynamics/symthaea/issues/14429) studies safe active epistemology and decision-relevant experiment selection.

OPF uncertainty receipts can become inputs to:
- expected value of sample information (EVSI);
- decision-conditioned uncertainty reduction;
- measurement cost and delay;
- risk and safety constraints;
- abstention when the evidence cannot distinguish alternatives.

Do not maximize entropy reduction as a universal objective. The candidate experiment should be evaluated against an explicit decision loss or public objective, and any non-compensatory safety constraint remains a hard gate. Symthaea may recommend what to measure; the authorized institution decides what to do.

### Symtropy ORSE-16 — benchmark integrity

[Symtropy issue #8054](https://github.com/Luminous-Dynamics/symtropy/issues/8054) covers benchmark contamination, adaptive holdouts and evaluator leakage.

OPF's uncertainty benchmarks should use:
- public development fixtures plus sealed holdout families;
- exact, syntactic, semantic and task-template contamination checks;
- evaluator leakage canaries;
- fixed and freshly committed seeds;
- adaptive leaderboard-exposure records;
- hidden ground truth where possible;
- explicit evaluator/model version fingerprints.

A reproducible benchmark can still be invalid if its holdout is repeatedly exposed and optimized against.

## 7. Benchmark and acceptance programme

| Test | Acceptance requirement |
|---|---|
| Sampling replay | Same spec, matrix, algorithm version, seed and skip produce identical draw digest |
| Specification mutation | Any changed parameter specification changes the receipt digest and fails integrity validation |
| Correlation matrix | Asymmetry, non-unit diagonal, out-of-range entries and non-positive-definite matrices fail closed |
| Structural comparison | Incompatible metric/period/unit/scenario or duplicate model IDs are rejected |
| Forecast comparison | Different vintage, origin, target, horizon, unit or scale is rejected |
| Conformal leakage | Any calibration target at or after forecast origin is rejected |
| Small calibration set | If rank exceeds sample size, interval remains unbounded |
| Time-series dependence | No automatic exchangeability or coverage claim |
| Frontier coverage | Missing proof/gap/root trust remains Indeterminate, never NotKnown/Absent |
| Cross-language replay | Rust/Python canonical receipts and digests match exactly |
| Benchmark integrity | Hidden holdout and evaluator leakage controls pass without weakening gates |

External challenges should include:
- independent Monte Carlo, scrambled Sobol and Latin-hypercube samplers at equal evaluation budgets;
- Bank of England forecast-evaluation package for matched real-time forecast fixtures;
- IMF scenario-synthesis methods for scenario set completeness and probabilistic synthesis;
- MARIO/FIGARO/OECD models for compatible SUT/MRIO structure comparisons.

No one method is expected to win on every integrand, horizon, sector aggregation or data regime.

## 8. Non-goals

- No second macro-financial source ledger.
- No alternative timestamp-based causal frontier.
- No inference of absence from missing receipt references.
- No treatment of model spread as predictive coverage.
- No default probability assigned to structural alternatives.
- No autonomous policy or treasury authority.
- No claim of production readiness or external benchmark superiority based on synthetic fixtures.

## 9. Review sequence

1. Review this document with FIN-SYS and the #6680 temporal-frontier owners.
2. Freeze language-neutral JSON fixtures for OPF sampling, structural, disagreement and conformal receipts.
3. Resolve canonical encoding and digest semantics before any cross-language code.
4. Add a read-only OPF receipt adapter that consumes frontier query certificates; do not create a second receipt ledger.
5. Cross-language Rust/Python replay on frozen test fixtures.
6. Inject stale releases, source corrections, gaps, concurrent frontiers, split views and modified model fingerprints.
7. Benchmark proof verification and uncertainty computation separately from model runtime.
8. Only after independent review should any result influence another subsystem; it remains subject to the target subsystem's own authority gate.
