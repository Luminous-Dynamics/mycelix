# CIV-ECON-009 Cross-Stack Composition Contract v1

**Status:** research composition contract; not runtime integration.  
**Captured:** 2026-12-17.  
**Parent:** [Mycelix CIV-ECON-009 issue #5698](https://github.com/Luminous-Dynamics/mycelix/issues/5698).  
**Repository snapshot:** `Luminous-Dynamics/mycelix@b5d1dc5d6f2c24b519ccdca65daadbf086a5dc08`.

## 1. Purpose

This document executes the first implementation step requested by CIV-ECON-009: publish a cross-project schema/ownership crosswalk before adding another simulator, ledger, authority model, or evidence store.

The initial vertical is the existing synthetic water-allocation path in Symtropy CivBench #3319. It is deliberately narrow. It tests whether institutional intervention → mechanism → authorized transfer → delivered water → household water coverage is represented consistently across existing owners.

This contract composes existing work. It does not claim that the linked draft pull requests are merged, production-ready, empirically calibrated, or externally validated.

## 2. Cross-project ownership map

| Domain | Canonical owner / contract | What it owns | What consumers may do | Explicit non-claim |
|---|---|---|---|---|
| Civilization Twin architecture and causal timeline | Mycelix [#4816](https://github.com/Luminous-Dynamics/mycelix/issues/4816) | Composition of physical, economic, institutional, ecological, agent, and event-time state | Orchestrate matched institutional experiments and emit outcome vectors | The open issue is an architecture contract, not proof of a complete twin implementation |
| Socioeconomic profile and semantic boundaries | Mycelix [#4804](https://github.com/Luminous-Dynamics/mycelix/issues/4804) | Regime profile semantics; separates instrument, entitlement, ownership, authority, valuation, resource capacity and settlement | Bind experiment arms to explicit profiles | A regime label is not a complete treatment definition |
| Power, rights, agency and dependency semantics | Mycelix [#4806](https://github.com/Luminous-Dynamics/mycelix/issues/4806) | Non-domination observables and rights-floor constraints | Evaluate power, substitutes, dependency, exit and remedies | No universal power/freedom/justice scalar |
| Stock-flow and intergenerational accounting contract | Mycelix [#4808](https://github.com/Luminous-Dynamics/mycelix/issues/4808) | Required financial, physical, ecological, human and institutional stock families and conservation rules | Check cross-domain stock/flow reconciliation | A one-period flow result is not long-run sustainability evidence |
| Empirical calibration and identification | Mycelix [#4813](https://github.com/Luminous-Dynamics/mycelix/issues/4813) | Calibration split, identification, uncertainty and external-validity gates | Bind source data and validation claims | Good fit is not proof of mechanism correctness |
| Production/input-output fabric | Mycelix [#4814](https://github.com/Luminous-Dynamics/mycelix/issues/4814) | Production networks, intermediate inputs and critical supply dependencies | Connect service outcomes to production constraints | Planned or financial capacity is not physical supply |
| Behavioral pluralism | Mycelix [#4824](https://github.com/Luminous-Dynamics/mycelix/issues/4824) | Alternative bounded-behavior and expectation profiles | Cross institutions with behavior profiles | Rational expectations or one behavioral profile is not a neutral default |
| Goodhart and objective non-optimization | Mycelix [#4825](https://github.com/Luminous-Dynamics/mycelix/issues/4825) | Metric gaming, counter-metrics and authority boundaries | Adversarially test optimized indicators | No metric may become sole evidence, target, authority and success criterion |
| Paired capability-economy comparison | Mycelix [#5506](https://github.com/Luminous-Dynamics/mycelix/issues/5506) | Policy-profile adapter, matched schedule, evaluator-blind comparison and result artifact | Compare interventions under the same world | No universal policy winner or real-world causal effect from synthetic runs |
| Held-out model-family robustness | Mycelix [#5510](https://github.com/Luminous-Dynamics/mycelix/issues/5510) | Structural-model holdouts, robustness maps and regret diagnostics | Test whether conclusions survive alternative model structures | More seeds from one model family do not establish structural robustness |
| Endogenous feedback and lock-in composition | Mycelix [#5698](https://github.com/Luminous-Dynamics/mycelix/issues/5698) | Longitudinal feedback-loop qualification across existing owners | Compose the contracts above and report feedback outcomes | This workstream must not create a second Civilization Twin or universal liberation score |
| Physical water/resource state | Symtropy [PR #3391](https://github.com/Luminous-Dynamics/symtropy/pull/3391), issue [#3319](https://github.com/Luminous-Dynamics/symtropy/issues/3319) | Resource stocks, production, transfers, demand, delivery, and conservation for the declared resource-ledger slice | Supply the actual physical outcome state for this fixture | Draft research kernel; not a calibrated regional hydrology model |
| Independent one-tick water oracle | Symtropy [PR #3320](https://github.com/Luminous-Dynamics/symtropy/pull/3320) | Independent accounting reference for a bounded water settlement | Cross-check a selected ledger step | Not a second production ledger; does not model hydrology or the full network |
| Matched causal-path conformance | Symtropy [PR #3803](https://github.com/Luminous-Dynamics/symtropy/pull/3803), issue [#3319](https://github.com/Luminous-Dynamics/symtropy/issues/3319) | Typed mechanism path, matched arms, negative control, mediator ablation and ledger-derived outcome comparison | Qualify within-model path conformance | Not an empirical causal estimator; snapshot ID is currently an opaque assertion |
| Snapshot/output integrity receipt | Symtropy [PR #8152](https://github.com/Luminous-Dynamics/symtropy/pull/8152), stacked on #3803 | Emits explicit exogenous fields; independent Python verifier canonicalizes and SHA-256 hashes the four-arm snapshot and exact CSV artifact | Bind the declared synthetic fixture and output bytes to an exact source commit | Exact-head CI passed on run [50024902412](https://github.com/Luminous-Dynamics/symtropy/actions/runs/50024902412); receipt and output digest independently rechecked locally; hash proves byte identity, not publisher identity or truth |
| Shared evidence vocabulary | Symthaea [PR #9970](https://github.com/Luminous-Dynamics/symthaea/pull/9970), issue [#10076](https://github.com/Luminous-Dynamics/symthaea/issues/10076) | Cross-project claim and model-run semantics: epistemic class, source, time, space, uncertainty, model receipt and rights/access | Bind project-native artifacts without collapsing their evidence classes | PR is draft; its workflow set contains a failure and skipped jobs |
| Power/agency analytical observables | Symthaea [#7190](https://github.com/Luminous-Dynamics/symthaea/issues/7190) | Power, dependency, bridge concentration, substitutes, exit and rights-floor stress observables | Analyze the institutional consequences of the water-path scenario | Synthetic model output is not a real-world social diagnosis |
| Spatial-temporal dependency projection | Sol Atlas [#970](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/970), [PR #452](https://github.com/Luminous-Dynamics/sol-atlas-leptos/pull/452), [PR #974](https://github.com/Luminous-Dynamics/sol-atlas-leptos/pull/974) | Evidence-bound projection of explicitly supplied relationships and spatial/temporal scope | Render inspectable dependency paths and provenance | Renderer must not infer power/dependency from proximity or centrality |
| Regime/attractor classification | Symtropy [#6441](https://github.com/Luminous-Dynamics/symtropy/issues/6441), [PR #6442](https://github.com/Luminous-Dynamics/symtropy/pull/6442) | Candidate regime, basin, attractor and transition evidence | Future longitudinal extension after qualification | Excluded from the first water slice; exact-head PR workflow currently failed |

## 3. First vertical: water causal path

The first cross-stack experiment is bounded to the existing synthetic one-tick reservoir/household fixture:

`declared safeguard intervention -> transfer eligibility -> authorized transfer -> resource-ledger delivery -> household service coverage`

The Symtropy causal-path PR contains four arms:

1. control;
2. treatment;
3. sham negative control that changes an unrelated reputation counter;
4. mediator-ablation arm that preserves the primary safeguard assignment but blocks the declared transfer-eligibility mediator.

The required interpretation is narrow:

- **Path conformance:** the declared model path was executed and the independently ledger-derived outcome changed under the matched fixture.
- **Negative-control validity:** changing the unrelated counter does not change the physical outcome.
- **Mediator necessity:** suppressing the mediator removes the treatment effect in this fixture; if an effect survives, investigate an alternate path rather than forcing a pass.
- **Empirical causality:** not established. The synthetic model cannot establish a real-world effect or prove that all confounders are represented.

## 4. Unit and time crosswalk

The first vertical contains an explicit unit boundary:

| Artifact | Quantity | Unit / time basis |
|---|---|---|
| Independent one-tick oracle, Symtropy PR #3320 | Water stock, inflow, delivery, unmet demand and spill | Integer litres per discrete tick |
| Resource ledger, Symtropy PR #3391 | Water resource state and service metrics | Resource-ledger water unit; the causal-path fixture emits cubic metres |
| Causal-path outcome, Symtropy PR #3803 | Reservoir closing stock, household delivered water and coverage | Cubic metres and dimensionless fraction, per declared tick |
| Shared interchange contract, Symthaea PR #9970 | Measurement quantity, value, unit, uncertainty and temporal scope | Project-neutral claim/model-run envelope |

Required exact conversion:

`1 m³ = 1,000 L`.

The adapter must convert values explicitly before comparison. It must not infer that two numeric values are comparable because they refer to water. A service-coverage fraction is dimensionless and must not be added to a volume.

A Symtropy tick must be mapped to the model's declared event/operational time. It must not silently be represented as a day, month, or calendar observation. The cross-stack receipt must separately bind valid time, observation time and publication/known-by time when those concepts exist.

## 5. Evidence and run-receipt composition

The shared CSS interchange contract is the evidence vocabulary, not a replacement evidence database. Mycelix remains responsible for its identity, provenance, rights, dispute and revocation semantics; Symtropy binds model/parameter/solver/seed/data receipts; Symthaea binds cognitive/inference lineage; Sol Atlas binds spatial-temporal projection metadata.

For the water vertical, a composition receipt must reference (not copy as a second authority):

- exact Mycelix institutional/profile identity and rights-floor contract;
- exact Symtropy code/branch/commit for resource ledger and causal path;
- independent water-oracle artifact and version;
- initial physical state, demand, capacity, production and event schedule;
- intervention/control/negative-control/ablation identities;
- measurement unit, resource, region, tick and denominator;
- ledger-derived outcome record and its own artifact digest;
- source-data class (`scenario_assumption` for the current synthetic fixture);
- evaluator, oracle and schema versions;
- all failure, abstention and non-convergence dispositions.

### Integrity gaps that remain open

1. **In-memory snapshot ID remains opaque:** PR #3803 still compares `exogenous_snapshot_id` as a protocol string. The new stacked [PR #8152](https://github.com/Luminous-Dynamics/symtropy/pull/8152) emits the actual declared exogenous input fields and independently recomputes a canonical SHA-256 receipt in Python CI. This is a separate output-evidence layer; it does not change the Rust in-memory identifier into a verified digest. PR #8152 is draft. Its first exact-head workflow failed only in the demo step because snapshot fields widened rows already allocated to the final schema width; the producer was corrected to populate reserved columns in place. The corrected exact-head workflow was queued at this capture.
2. **Deterministic row key remains unauthenticated:** PR #3803 describes `source_record_id` as a deterministic CSV row key, not a ledger-issued signature. PR #8152 hashes the complete output CSV and binds its source commit, but it does not turn that row key into an authenticated ledger receipt. Preserve that distinction.
3. **Shared wrapper not yet implemented:** this document defines the Mycelix-side crosswalk; it does not add a runtime adapter or silently translate project-native schemas.
4. **Evidence profile:** current water inputs are synthetic assumptions, not observed Johannesburg or other regional water data.
5. **Model boundary:** the water oracle is one-tick and bounded; it does not include hydrology, evaporation, water quality, ecological minimum flows, multi-settlement losses or real distribution infrastructure.

## 6. Exact-head validation snapshot

Validation state was retrieved from GitHub for the exact PR head commits below on 2026-12-17. A successful workflow is not a merge, independent review, production qualification or empirical validation. All listed PRs remain draft/open at capture.

| Component | PR head commit | Exact-head workflow result | PR status |
|---|---|---|---|
| Symtropy water oracle #3320 | `40bf3ad0acd2e1f70b15e0ca598a12333a494483` | Runs `41511223718`, `41511223772`: success | Open, draft, base `main` |
| Symtropy resource ledger #3391 | `71b6f46e61f2803fe670e3437fcf7fd0689a6d4f` | Runs `41529979207`, `41529979167`: success | Open, draft, base `main` |
| Symtropy causal path #3803 | `61363bd8f334a55bbb125ce1fbd9f08d2913c4c4` | Run `42342176640`: success | Open, draft, base `research/civdyn-resource-ledger-2026-11` |
| Symtropy snapshot/output integrity #8152 | `312543a49a64d623ae3f7e85f22c1db729e735df` | Initial run `50022695379`: failed at CSV row-width assertion; corrected head `312543a49a64d623ae3f7e85f22c1db729e735df`, run `50024902412`: queued at capture | Open, draft, base `research/civdyn-causal-path-2026-11` |
| Symthaea CSS interchange #9970 | `c42ae98ace31368176f4f43f64c58254844bb11a` | Run `41869554681`: success; run `41869554692`: failure; other listed jobs skipped | Open, draft, base `main` |
| Sol Atlas evidence envelope #452 | `1c7e6433faf3fed3ad0d7e78826cdc78c8f12950` | Run `41526628720`: success | Open, draft, base `main` |
| Sol Atlas relationship projection #974 | `bd71fda934236b16803d28a7ad037dc615f8de22` | Run `45977987794`: success | Open, draft, base `research/civilizational-evidence-layer-2026-11` |
| Symtropy regime/attractor contract #6442 | `95c4796101f203ad9d4eb58713cbaa42df3b14f6` | Run `44867245464`: failure | Open, draft, excluded from first vertical |

Mycelix CIV-ECON-009 #5698 remains open and has no implementation PR at this capture. A second open issue #5699 has near-identical CIV-ECON-009 text; maintainers should reconcile the duplicate rather than split implementation or silently close either record.

## 7. Composition acceptance gates

The first integrated result may be called **cross-stack synthetic model-conformance evidence** only when all of the following hold:

1. Exact project-native schema/version crosswalk is recorded; no field is silently dropped or semantically widened.
2. The physical resource ledger remains the sole owner of persistent water stock/transfer/delivery state for this slice.
3. The independent water oracle accepts valid cases and detects seeded mass-balance violations.
4. The same resource, region, tick, unit and denominator are used for all matched arms.
5. Exogenous inputs are canonicalized and independently digest-checked, not merely assigned equal opaque IDs.
6. All matched arms have exactly one terminal disposition; failures/abstentions are retained.
7. Negative-control and mediator-ablation results are reported separately from path conformance.
8. A digest binds exact model, config, data, oracle, evaluator, output and schema artifacts.
9. The result remains `scenario_assumption` / synthetic model evidence; no empirical or policy-effect claim is promoted.
10. No simulator recommendation grants authority or mutates governance/resource state.

## 8. Next execution sequence

1. Review this crosswalk against the exact branch heads and schema owners.
2. Complete the snapshot-digest and output-artifact-digest bridge in the existing Symtropy causal-path work; do not add another ledger.
3. Attach a Mycelix policy/profile identity and rights-floor receipt to the existing matched water experiment.
4. Use Symthaea power/agency observables as an analytical consumer only after its schema and exact-head validation state is resolved.
5. Use Sol Atlas as a projection consumer only after the shared evidence envelope is qualified.
6. Run held-out structural variants and multiple behavior profiles through existing CIV-ECON / Civilization Twin contracts.
7. Only after source-backed geography, temporal coverage, rights/consent and calibration exist, move from synthetic water to a real regional case.

## 8.1 Related macro-financial fragility analysis

The institutional resilience composition also consumes a separately bounded borrower-level financial-fragility candidate profile:

- Symthaea [SYM-FIN-SYS-001 #5605](https://github.com/Luminous-Dynamics/symthaea/issues/5605) defines named Minsky-style hedge/speculative/Ponzi-finance candidate analysis.
- Symthaea [synthetic oracle #5607](https://github.com/Luminous-Dynamics/symthaea/issues/5607) defines the independent qualification corpus.
- Symthaea [PR #14482](https://github.com/Luminous-Dynamics/symthaea/pull/14482) implements the first bounded pure-std borrower kernel in `symthaea-economics`.
- Mycelix [FIN-SYS-001 #3070](https://github.com/Luminous-Dynamics/mycelix/issues/3070) remains the owner of source-bound macro-financial observations and their provenance.
- Mycelix [FIN-SYS-003 #3072](https://github.com/Luminous-Dynamics/mycelix/issues/3072) and synthetic accounting oracle [#3074](https://github.com/Luminous-Dynamics/mycelix/issues/3074) remain the stock-flow/accounting qualification owners.

The first Minsky kernel only supports a non-financial firm under an explicitly named operating-cash-flow measurement profile and a household under a separately named disposable-cash-flow-after-essentials profile. Sovereigns, financial institutions, sectors, country systems and global aggregates return `UnsupportedProfile` until their subject-specific semantics and aggregation theorems are qualified.

Preserve these distinctions:

```text
high debt stock != high debt-service burden
principal rollover != inability to cover interest
Minsky Ponzi-finance candidate != criminal Ponzi fraud
borrower-level candidate != country/system/global classification
```

The kernel's 28 authored unit tests are synthetic software tests, not the full evaluator-hidden 20-case oracle or empirical validation. Exact-head run 50026438936 failed before formatting because the root workspace glob included an examples-only directory without Cargo.toml; the PR now excludes that directory, and corrected-head run 50027757248 is queued. No compile/test pass is claimed yet. No output from it may be promoted into a country or global label without qualified source observations, a subject-appropriate profile, independent aggregation and held-out validation.

## 9. Claim ceiling

This crosswalk establishes a proposed composition boundary and a snapshot of repository artifacts/CI status. It does not prove the linked branches are merged, the whole stack compiles together, the model is empirically calibrated, the water intervention is causally effective in reality, or any economic regime is generally superior.
