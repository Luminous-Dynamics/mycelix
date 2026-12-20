# ZA regenerative portfolio — owner-native execution coverage map v0.1

**Parent:** #7095 / PR #7096  
**Integration tracking:** #7099  
**Existing executable anchor:** Mycelix PR #6790

## Exact reference baseline

PR #6790 head `e02e814d66664fcabf6e8e0927a72c0dc93e08aa` passed dedicated exact-head workflow #46129979034. Its receipt states:
- seven exact pinned owner sources: six domain owners plus the immutable action-denominator owner;
- 18 canonical action-denominator owner tests;
- 11 cross-core harness tests covering seven named WSR cases;
- formatting, owner/harness tests, WSR slice, Clippy and exact-source receipt all passed.

The executed harness tests include:
- `wsr001_provider_completion_alone_never_establishes_restoration_or_quality`
- `wsr004_current_independent_evidence_only_reaches_local_review`
- `wsr006_wrong_zone_scope_qualifier_cannot_become_direct_support`
- `wsr009_expired_permit_and_revoked_crew_block_safety_critical_work`
- `duplicated_common_cause_cannot_satisfy_independent_k_of_n`
- `wsr010_action_coverage_uses_the_canonical_immutable_denominator_owner`
- `wsr010_denominator_revision_cannot_reuse_observations_from_prior_authority`
- `wsr010_complete_action_coverage_does_not_auto_close_the_service_episode`
- `wsr011_repeat_burst_is_a_new_episode_and_preserves_prior_closure`
- `wsr012_unresolved_high_consequence_water_quality_blocks_review_eligibility`
- `expired_upstream_source_requires_targeted_revalidation`

This is a real exact-head synthetic cross-core pass, but it qualifies only these seven named WSR cases and the declared owner/source snapshot. It does not qualify all 16 WSR cases, all 20 metamorphic transformations, field source truth, issuer authentication or utility service results.

A P006 consent/action-denominator regression has since been committed to the same #6790 branch at head `b74c52ec6736856976b0ff2f80e2a4a4a02e33e4`. Dedicated exact-head workflow [#50615859008](https://github.com/Luminous-Dynamics/mycelix/actions/runs/50615859008) was `queued` at this coverage-map update. Therefore this additional case is **authored, not yet counted as qualified execution**; an ancestor pass does not qualify the new head.

## Portfolio scenario-to-owner coverage

| Portfolio case | Existing owner / exact test mapping | Current coverage | Next integration action |
|---|---|---|---|
| P001 drought + intermittent power + demand surge | Symtropy #8260 SI water-volume primitive; Symtropy energy owners; climate/resilience modelling | Owner primitives exist; no coupled water/power portfolio test in #6790 | Define a bounded scenario adapter and independent resource/continuity oracle; do not create a new hydraulic or energy solver |
| P002 common-source duplication | #6790 `duplicated_common_cause_cannot_satisfy_independent_k_of_n`; Mycelix #6270 derived-status source class | **Executed synthetic cross-core control** for common-cause independence; no Watersearch/API history adapter in #6790 | Bind #6270 lineage/dependency group into owner-native source packets; test derived rows cannot count as independent |
| P003 repair accepted, quality release absent | #6790 WSR-001 and WSR-012 | **Executed synthetic cross-core controls**: provider completion is insufficient; unresolved high-consequence quality blocks review | Add no new logic unless a missing owner packet/claim is demonstrated; retain water-quality release as an external authority/evidence boundary |
| P004 NRW ratio improves while service floor falls | Mycelix #7017 service dimensions; IPB-S16 #7054; DEAP #6942 | **Mapping only; not cross-core executed** | Add KPI-versus-service outcome scenarios to the independent oracle; preserve cohort service floors as non-compensatory |
| P005 grant/guarantee misallocation | Mycelix #956 public-support covenant; Finance #5808/#5880/#7070; DEAP #6942 | **Owner specification exists; not composed into water harness** | Consume exact instrument and Finance receipts; test grant cash vs guarantee notional and governed benefit routing |
| P006 SME consent withdrawal, action denominator and resource conflict | #6790 `p006_withdrawal_blocks_contribution_even_when_action_denominator_is_complete`; Project Formation #6733; immutable Action Denominator #6792; Manufacturing Resource Offer #6533/#6541; temporal capacity snapshot #6993/#6997; physical booking authority #7111 | **Consent/action micro-slice passed** on #6790 code head `84867fcc253a82b4b0d4e57c38c8b741f1362984`; exact workflow [#50616368148](https://github.com/Luminous-Dynamics/mycelix/actions/runs/50616368148) passed the 12-test harness, owner-core tests, formatting and Clippy. Current #6790 tip `08ef6ad8eff61cb93fde91a43271b84d3eea22c1` only changes emitted workflow-receipt wording and is undergoing its own exact-head run. Physical-resource conflict remains unexecuted: #6541 is an offer only; #6993 snapshot arithmetic had authored-but-not-yet-executed tests at this update; #6997 defines the separate concurrent-authority benchmark; #7111 now owns physical resource-owner hold/booking. | Confirm exact-head validation of the receipt-only #6790 tip, then build one synthetic P006 resource-conflict adapter against #7111 receipts, consuming #6541 offer and #6993 arithmetic without duplicating them. Test simultaneous last-slot requests, stale schedule revision, idempotency, expiry, cancellation and uncertain commit. Do not count P006 as fully integrated until owner-authoritative resource booking passes. |
| P007 environmental-flow breach | Water rights PR #7084 / issue #7083; Symtropy #8260 | **Owner contracts / physical primitive only; no cross-core portfolio execution** | Bind authoritative legal-flow requirement and measured/modelled flow evidence; reject economic trade-off of hard rights floors |
| P008 repeat burst and deferred maintenance | #6790 WSR-011 `wsr011_repeat_burst_is_a_new_episode_and_preserves_prior_closure`; DEAP #6942 | **Executed synthetic cross-core control** for new episode identity and preservation of historical closure | Extend only with lifecycle / maintenance-cost and exposure-period owner evidence; do not rewrite old closure |
| P009 double-counted jobs and local value | Foundry #7065/#7069; DEAP #6942 / IFC AIMM impact-accounting crosswalk | **Mapping only; no owner-runtime composition** | Define deduplicated person/time and supply-chain value-added packets; verify overlapping direct/indirect employment is not added twice |
| P010 subsidy exit and systemic additionality | #956; DEAP #6942; OECD DAC Guidance 2025; IFC AIMM 2026 | **Method reference only; not a runtime case** | Require longitudinal post-support evidence, market definition and follow-on finance data; keep NOT_ESTIMABLE until identified |
| P011 cross-catchment burden displacement | Sol-Atlas spatial/catchment owner; REGEN #940; Terra handoff #6427; DEAP spillover semantics | **Mapping only; no coupled basin portfolio test** | Add spatially explicit upstream/downstream evidence refs; never infer net restoration from a single zone metric |
| P012 no-report, censored outage and hindsight | Mycelix #6270 derived-source semantics; DEAP #6942 temporal decision frontier; pilot gate #6143 | **Source/temporal contracts exist; no WSR adapter execution** | Add no-report/censoring/known-at mutations to the owner-native source and temporal-frontier evaluators; E2 remains blocked by #6143 |

## Work status vocabulary

- `EXECUTED_SYNTHETIC_CROSS_CORE`: exact named test ran through owner-native APIs plus independent oracle in #6790.
- `PARTIAL_EXECUTED_OWNER_SLICE`: one owner component is executed, but the full portfolio proposition is not.
- `OWNER_SPECIFICATION_ONLY`: relevant owner contract exists but no cross-core execution is evidenced.
- `MAPPING_ONLY_NOT_EXECUTED`: this profile identifies the requirement but has not run it through owner-native code.
- `FIELD_ADMISSION_BLOCKED`: any real-data claim remains blocked by #6143 until permission, snapshots, independent measurements and evaluator are admitted.
- `ADAPTER_AUTHORED_NOT_QUALIFIED`: code or fixtures exist, but the current exact-head workflow has not passed; this state is not included in executed-coverage counts.
- `WORKFLOW_ONLY_HEAD_REVALIDATION_PENDING`: the code-bearing parent head passed; a later workflow/documentation-only commit requires a fresh exact-head run before the current branch tip is called green.
- `OWNER_SPECIFICATION_OPEN`: an owner issue defines the required authority/contract, but no executable implementation or exact-head qualification exists.

Do not count mapping, authored fixtures, unit tests in another owner, skipped runs or open PRs as cross-core execution.

## Exact integration sequence

1. Attach P002/P003/P008 to the existing #6790 executable cases without modifying their owner semantics.
2. Complete P006 through Foundry/Craft consent and Manufacturing resource-owner adapters, keeping #6790's denominator owner unchanged. The consent/action-denominator regression is committed; its latest exact-head workflow is running. Physical resource-owner holds/bookings are now tracked separately in #7111, with #6993/#6997 as the arithmetic and benchmark references.
3. Add a first new DEAP + water-source temporal adapter for P012; do not build a parallel temporal store.
4. Add Finance/public-support P005 and P010 adapters using exact Finance owner receipts.
5. Add physical/rights P001/P007/P011 only through the existing Symtropy, Water Rights and Sol-Atlas owners.
6. Add KPI / enterprise impact P004/P009 through DEAP and Foundry owner packets.
7. Every new adapter requires an independent oracle, positive controls, negative controls, precision controls and exact-head pass.
8. Field or historical operational evaluation remains separate and blocked by #6143 admission.

## Claim ceiling

This map records the current boundary between executed synthetic composition, owner-only specification and future integration. It makes no claim of full benchmark coverage, field performance, municipal partnership or causal impact.