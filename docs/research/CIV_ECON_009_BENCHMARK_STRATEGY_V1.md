# CIV-ECON-009 Benchmark Strategy v1

**Status:** research/qualification plan; targets are not achieved results.  
**Parent:** [CIV-ECON-009 #5698](https://github.com/Luminous-Dynamics/mycelix/issues/5698).  
**Companion cross-stack contract:** [CIV_ECON_009_CROSS_STACK_COMPOSITION_V1.md](CIV_ECON_009_CROSS_STACK_COMPOSITION_V1.md).

## 1. Competitive thesis

CIV-ECON should not attempt to replace mature macroeconomic, stock-flow-consistent, agent-based, financial-stability or distributional-accounting models with a smaller new simulator.

Its defensible differentiation is a **model-independent assurance and institutional-incidence layer**:

- consume more than one independently developed model;
- preserve each model's accounting, unit, behavioral, boundary and evidence semantics;
- evaluate physical provisioning, institutional control, distributional incidence, dependency, rights floors, exit and remedy;
- test whether conclusions survive alternative model structures;
- preserve disagreement and abstain where evidence is inadequate.

This is an integration/qualification claim, not a claim that CIV-ECON currently outperforms existing macro models.

## 2. State-of-the-art comparators

| Comparator | Demonstrated strength | CIV-ECON comparison boundary |
|---|---|---|
| FRIDA v2.1 (2026) | Stock-flow-consistent macroeconomy in disequilibrium, endogenous investment/innovation and climate-integrated long-horizon scenarios; the paper reports historical calibration over 1980–2023 and a 100,000-member uncertainty ensemble | Do not rebuild or claim to outperform its macro dynamics. Test whether its outputs can be consumed, reconciled and assessed for distributional/physical/institutional incidence under a declared adapter |
| DSK AB-SFC/IAM (2025) | Agent-based stock-flow-consistent integrated assessment with explicit sector balance sheets and financial flows | Use as a second structurally different macro-model comparator; preserve DSK-specific assumptions rather than normalize them away |
| BIS Debt Service Ratios | Quarterly household/corporate/total private non-financial sector debt-service measures across a multi-economy panel | Treat DSR as a flow-to-flow burden coordinate, not an insolvency or Minsky regime label; carry the BIS maturity-approximation and cross-country level-comparability caveats |
| IMF sovereign risk/debt sustainability frameworks | Debt stocks, gross financing needs, maturity/holder composition, debt fan charts, liquidity/rollover risk and realistic shock analysis | Keep sovereign liquidity/solvency analysis separate from firm/household Minsky cash-flow classification |
| OECD distributional household wealth | Experimental reconciliation of household wealth micro-statistics to national accounts across 22 countries | Extend incidence analysis to effective control, rights, physical provisioning, dependency and remedies; do not invent an alternative wealth-accounting standard |
| ABM validation / sensitivity literature | Distinguishes stylized-fact replication, out-of-sample prediction and policy-counterfactual adequacy; emphasizes calibration, sensitivity and structural robustness | Make evidence-objective alignment a first-class gate rather than treating more runs or one good fit as general validation |

### Primary references

1. Choi & Choi (2026), “Agent-Based modeling in financial markets: Modeling frameworks, validation challenges, and emerging applications,” *Networks and Heterogeneous Media* 21(3), DOI: [10.3934/nhm.2026043](https://doi.org/10.3934/nhm.2026043). The review distinguishes stylized-fact reproduction, out-of-sample prediction and policy-counterfactual credibility, and describes a layered validation sequence.
2. Rossi et al. (2026), “Building Standards for Agent-Based Models,” *Standards* 6(2), 24, DOI: [10.3390/standards6020024](https://doi.org/10.3390/standards6020024). The study codes 304 papers and reports an overall methodological-alignment index of 32.9%, with lower reported alignment for decision-support and predictive models. Its findings motivate explicit objective/method matching and stronger global sensitivity practice; they do not prove that every ABM is weak.
3. FRIDA v2.1 (2026), *Geoscientific Model Development* 19, DOI: [10.5194/gmd-19-9411-2026](https://doi.org/10.5194/gmd-19-9411-2026).
4. DSK AB-SFC/IAM (2025), *Ecological Economics* 236, DOI: [10.1016/j.ecoleco.2025.108641](https://doi.org/10.1016/j.ecoleco.2025.108641).
5. BIS Debt Service Ratio methodology and comparability FAQ: [BIS DSR documentation](https://www.bis.org/pages/statistics/dsr-documentation.pdf) and [BIS DSR FAQ](https://data.bis.org/faq?m=6_346_687).
6. IMF sovereign risk/debt sustainability guidance: [Market Access Countries SRDSF guidance](https://www.imf.org/en/Publications/Policy-Papers/Issues/2022/08/08/Staff-Guidance-Note-On-The-Sovereign-Risk-And-Debt-Sustainability-Framework-For-Market-521884).
7. OECD (2025), [Distribution of household wealth in line with national accounts](https://www.oecd.org/en/publications/distribution-of-household-wealth-in-line-with-national-accounts_ec97b58e.html).
8. Polycentric-governance longitudinal evidence: Nochta et al. (2026), DOI [10.1002/eet.70102](https://doi.org/10.1002/eet.70102); and the 2024 systematic review of 112 empirical polycentric-governance studies, DOI [10.1111/psj.12518](https://doi.org/10.1111/psj.12518).

## 3. Internal evidence lanes

These lanes are a CIV-ECON qualification convention, not a universal external standard.

| Lane | Claim class | Minimum evidence |
|---|---|---|
| E0 — implementation | The declared code/configuration executes and replays | Exact source/config/data/output digests, deterministic replay, complete terminal disposition |
| E1 — known-answer | The implementation satisfies independent analytical/accounting/physical oracles | Positive, negative, boundary and mutation controls; independent oracle implementation |
| E2 — mechanism conformance | The declared mechanism path executes under a matched model experiment | Control/treatment, sham negative control, mediator ablation, exact exogenous input identity and ledger-derived outcome |
| E3 — empirical calibration | Model parameters/observations are calibrated against qualified source data | Source-native provenance, measurement/coverage semantics, calibration split and residual checks |
| E4 — held-out prediction/hindcast | The model predicts/reconstructs unseen outcomes at a declared horizon | Issue-time frontier, sealed temporal/geographic holdout, proper scoring/calibration and baseline comparison |
| E5 — structural robustness | A policy/mechanism conclusion survives plausible alternative model structures | Held-out model family, scenario-family uncertainty, paired outcomes, conditional regret and failure matrix |

A result must state its lane. An E1 synthetic accounting pass is not E3 calibration; an E2 model-path result is not E4 prediction or real-world causal identification.

## 4. Qualification tracks and target metrics

Do not collapse these into a single score.

### A. Identity, evidence and reproducibility

- 100% of run and source artifacts bind exact model, profile, parameter, data, evaluator, oracle, schema and output identities.
- 100% of scheduled case-policy-model combinations receive exactly one terminal disposition: pass, fail, abstain, timeout, non-converged or excluded by a predeclared rule.
- Duplicate publications from one upstream source do not count as independent evidence.
- Missing, withheld, stale, revised and invalid observations remain distinct from measured zero.
- A digest proves byte identity, not publisher identity, authorization or truth.

### B. Financial and physical accounting

- 100% agreement with independent known-answer ledgers on the frozen oracle corpus.
- Zero unexplained financial-position creation/destruction under the declared instrument profile.
- Zero unexplained physical stock creation/destruction under the declared resource boundary.
- Project spending, physical inputs, inventory changes, maintenance and depreciation reconcile under explicit time/unit profiles.
- Asset revaluation, secondary-market trades, new borrowing and productive capital formation remain separate.

### C. Distributional and rights assurance

- No aggregate score may mask a subgroup's essential-service floor breach.
- Every rights/physical-feasibility gate reports its own numerator, denominator, unknown count and uncertainty.
- Report bottom-decile/worst-group outcomes and duration of unmet needs, not only means.
- No universal welfare, justice, dignity, power or civilization score in the base result.

### D. Causal mechanism qualification

- Every declared mechanism path has a matched control/treatment, sham negative control and mediator ablation where the causal structure warrants them.
- Zero false attribution in the frozen synthetic negative-control and disconnected-path corpus.
- Every arm uses a canonical, independently digest-verified exogenous snapshot.
- The outcome is tied to an exact resource-ledger result/output artifact.
- Surviving effects under mediator ablation are reported as alternate-path evidence, not forced into a pass.

### E. Sensitivity and uncertainty

Separate at least:
- stochastic/aleatory variation;
- parameter uncertainty;
- measurement/source uncertainty;
- scenario-distribution uncertainty;
- structural/model-family uncertainty;
- evaluator/oracle uncertainty.

Use Morris screening for broad factor identification where appropriate, then a justified global sensitivity method (e.g. Sobol for suitably independent inputs, or a method that preserves dependence for correlated inputs). Do not treat many seeds from one model family as independent evidence of structural generalization. Use hierarchical uncertainty summaries at the scenario/model-family level.

### F. Institutional feedback and reversibility

- Measure impulse response and cumulative excess unmet need after shocks.
- Measure persistence of dependency, exit cost, gatekeeper concentration and emergency authority after the initial shock ends.
- Measure whether support creates independent capacity or a permanent single-provider bottleneck.
- Measure time and cost to exit, post-exit continuity, appeal access, remedy delay and retaliation.
- Compare short-, medium- and multi-generational horizons with explicit clocks.
- Include feedback-edge ablations and structural counterexamples.


## 5A. Financial-fragility and Ponzi-fraud distinction

CIV-ECON must keep at least three different questions separate:

1. **Debt-service capacity:** can the relevant unit's cash flow meet interest and principal due over the declared period?
2. **Financing-regime dependence:** does principal repayment require rollover, or does interest itself require new borrowing, asset realization or capitalization under the named Minsky profile?
3. **Criminal Ponzi fraud:** are earlier investors being paid with funds collected from newer investors under deceptive investment representations? This is a distinct fraud concept, not an automatic interpretation of ordinary borrowing or refinancing. See the U.S. SEC's [Investor.gov definition](https://www.investor.gov/protect-your-investments/fraud/types-fraud/ponzi-scheme).

The first Symthaea implementation [PR #14482](https://github.com/Luminous-Dynamics/symthaea/pull/14482) is limited to non-financial firms and households under exact versioned cash-flow measurement profiles. It emits unit-level candidate dispositions only. It does not classify sovereigns, banks, sectors, countries or global aggregates.

Required qualification controls:
- high debt stock with strong debt-service cash flow remains a positive hedge-finance control;
- interest-covered principal rollover is distinct from inability to cover interest;
- new borrowing / capitalized interest / asset-sale support is separately observed rather than inferred from aggregate DSR;
- partial rollover and partial interest support preserve residual unpaid amounts;
- unknown cash flow or unknown support produces indeterminate results;
- the same upstream data republished by multiple outlets counts as one provenance family;
- unit classifications are not averaged into a country/global label without a separately specified aggregation theorem;
- Minsky candidate classifications are never promoted into criminal fraud claims.

Useful source comparators are BIS DSR for household/non-financial-corporate debt-service burdens and IMF sovereign risk/DSA for distinct sovereign solvency and liquidity/rollover analysis. Neither is itself a Minsky label or fraud finding.

## 5. Matched comparison design

Every institutional comparison must begin with the same world:

- same initial physical and financial stocks;
- same boundary and resource envelope;
- same exogenous event schedule;
- same observation/access scope;
- same action permissions;
- same time horizon and compute/tuning budget;
- same source and calibration frontier.

Only registered mechanisms may vary. Use event-keyed common random numbers for genuinely exogenous shocks; do not force policy-dependent events to remain identical.

Compare mechanisms rather than ideological labels:
- debt/equity and risk-sharing mix;
- price, queue, lottery and needs-priority allocation;
- universal essential-service floor plus market provision;
- cooperative/commons stewardship;
- mutual-credit and public/common capital pools;
- central, local and polycentric governance;
- explicit hybrids.

Include cases where incumbent/centralized/conventional arrangements legitimately perform better. Report outcome vectors, Pareto dominance and conditional regret, not a universal winner.

## 6. First executable sequence

1. Complete the synthetic water vertical in the existing Symtropy ledger/causal-path owner, with independent exogenous snapshot and output-artifact digests.
2. Bind the water experiment to Mycelix's exact socioeconomic regime/profile and rights-floor semantics.
3. Use Symthaea's power/agency observables as analytical outputs, not policy authority.
4. Use Sol Atlas only as an evidence-bound spatial-temporal projection of explicit relationships.
5. Run the first three feedback-loop families from #5698 under deterministic rule-based agents: scarcity/dependency/gatekeeping; crisis/emergency-authority normalization; capacity-building versus provider lock-in.
6. Add held-out structural variants and multiple behavioral profiles.
7. Only after source-backed geography, time coverage, consent/rights, calibration and held-out validation exist, move from synthetic water to a real regional case.

## 7. Current qualification status and claim ceiling

At the time this document is prepared:

- the cross-stack document/manifest/schema are draft PR artifacts;
- the water oracle, resource ledger and causal-path components remain draft research PRs;
- the snapshot/output-integrity PR has an initial failed demo run and a corrected exact-head rerun pending;
- the Minsky unit classifier is a draft PR with a dedicated package workflow pending;
- no combined Rust cross-project build, empirical water calibration, country-level Minsky classification, historical replay or external replication is claimed.

A successful CI run establishes only code behavior on the tested artifact. A synthetic policy comparison does not establish real-world causal impact. No result in this programme establishes that a particular ideology is universally superior or that the global monetary system is a literal Ponzi fraud.
