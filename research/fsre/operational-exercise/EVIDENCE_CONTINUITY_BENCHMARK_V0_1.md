# OCE / ITOPS — Cross-owner evidence-binding contract v0.1

**Date:** 17 December 2026  
**Tracking:** OCE-001 #7002 / PR #7003; focused composition issue #7015.  
**Status:** research protocol; owner review required. No performance result is claimed.

## 1. Research question

Can an independent reviewer prove that an OCE exercise record, an admitted ITOPS scenario, the exact action attempt history, the external-effect evidence, the terminal service outcome and any corrective retest refer to the same service, environment, configuration and temporal frontier?

This is a **cross-record binding** question. It is not another scenario-curration process, incident benchmark, event ledger, external-effect oracle, challenge escrow or operational simulator.

## 2. Existing owner work to compose

| Owner contract | Existing line | Required reuse |
|---|---|---|
| Exercise record | OCE #7002 / PR #7003 | Pinned profile, mode, service/cohort, scenario/configuration/time, steps, roles and corrective retest |
| Scenario admission and challenge lifecycle | ITOPS-SCENARIO-CURATE #6873 | Source rights/redaction, causal reconstruction, exact scenario/env/injector/oracle digest, reviewer and public/private/saturated lifecycle |
| Attempt history and retry safety | ITOPS overlay #6883 | Exact attempt/action/request IDs, complete scoped history, idempotency, partial/unknown effects and event/knowledge-time frontiers |
| Public terminal outcome corpus | #6853 | Public regression fixture identity and existing terminal semantics |
| Continuous operations timeline | #6864 / PR #6868 | Seeded time-indexed run, overlapping events, observation timing and service-state history |
| Compound-fault interaction | PR #6872 | Matched 2x2 arm identities and predeclared difference-in-differences metric |
| World + harness evolution | #6877 | Exact harness manifest, breaking/non-breaking change classification and qualification invalidation |
| Evidence propositions and source relationships | IPB-OBS #6140 | Source type, expected action coverage, independence/shared lineage, bitemporal availability and partial/unknown effects |
| Terminal outcome/evaluator | #6851 / #6357 / #4835 | Owner-native terminal disposition and evaluator/oracle separation |
| Experiment lineage/challenge custody | #5900 / #6031 | Exact artifact identities, access purpose and sealed-set custody |

No copied field becomes authoritative because the crosswalk is well-formed. Each owner remains responsible for its native authenticity, semantics and validation.

## 3. Keep the lifecycle propositions separate

```text
OCE_RECORD_CONFORMS
!= SCENARIO_ADMITTED
!= ACTION_AUTHORIZED
!= ACTION_ATTEMPTED
!= EXTERNAL_EFFECT_OBSERVED
!= TERMINAL_FUNCTION_PASSED
!= STABLE_THROUGH_HORIZON
!= CORRECTIVE_ACTION_CLOSED
```

OCE PASS cannot be converted to ITOPS AcceptedRecovery, FSRE service-floor PASS, authority, custody or underlying-need resolution.

## 4. Exact join fields

The verifier should require matching values across owner records for:

- scenario ID/version and admission receipt digest;
- exercise ID/profile ID/version/digest and categorical exercise mode;
- service/cohort/geography and scenario failure scope;
- environment image, initial-state, injector, workload and configuration digests;
- run/seed/time-basis and exact observation/as-of frontier;
- expected operation/action set and exact action/request/attempt IDs;
- evidence proposition ID, source owner/type/lineage and available-at time;
- terminal outcome/service functional proposition and observation horizon;
- corrective-action identity, later retest run and post-retest owner evidence;
- evaluator/oracle identity, version, conflict status and challenge split/custody.

Time must preserve separate event/effective time and knowledge/recorded/observed time. A later backfill cannot rewrite what was known at an earlier decision frontier.

## 5. Focused cross-owner mismatch mutations

Reuse the exact public fixtures and mutation functions already owned by #6873, #6883, #6853, #6868 and #6872. Add only the small join-mutation set that crosses their boundaries:

1. OCE record references another scenario admission receipt.
2. Admitted scenario and exercised configuration digests differ.
3. Environment/initial-state/injector identity differs between scenario manifest and attempt trace.
4. Claimed exercise mode or interval is broader than the scenario/run record.
5. OCE expected-action set differs from the owner-native attempt/effect denominator.
6. Attempt ID/action/request digest is substituted across runs.
7. Evidence is admitted at an earlier cutoff than its observed/available-at time.
8. Provider acknowledgement is promoted to independent effect evidence.
9. Shared or unknown source ancestry is promoted to independent corroboration.
10. Terminal outcome refers to another service, cohort, configuration or observation horizon.
11. Failed/unknown owner-native result is omitted from the join.
12. Corrective closure points to a prior, unrelated or out-of-scope retest.
13. Harness breaking change under #6877 reuses stale exercise/action qualification.
14. Evaluator/oracle/profile version changes but previous digest is replayed.

Unknown undeclared dependencies remain UNKNOWN/NOT_ASSESSED. Do not represent a missing lineage edge as evidence of physical independence.

## 6. Outputs and metrics

Return a reason-coded disposition: `PASS_WITHIN_DECLARED_BINDING_SCOPE`, `INVALID_BINDING`, `KNOWN_OWNER_FAILURE`, `INCOMPLETE` or `UNKNOWN`. Precedence and reason-code semantics must be fixed by the profile; no score or weighted aggregation.

Measure separately:
- subject/configuration mismatch acceptance;
- missing or extra action/evidence denominator errors;
- temporal-frontier violations;
- provider-acknowledgement-to-observation false promotions;
- shared/unknown dependency false-independence promotions;
- omitted owner-failure false passes;
- corrective-retest identity/ordering errors;
- false rejection of valid cross-owner records;
- independent reviewer reconstruction accuracy, agreement and time.

Hard gate: zero positive results on the frozen cross-owner mismatch controls; zero UNKNOWN/FAILED promotion; zero future evidence admission; all references match exact owner/subject/version/scope/configuration/time; every test has one terminal disposition.

Public known-answer and mutation cases are regression controls, not IID trials for estimating real-world operational risk. A sealed set must remain disjoint and controlled by #6873/#6031.

## 7. Competitive positioning and SOTA

This binding layer is not an agent performance benchmark. It supports three distinct evaluation lanes:

- OCE record conformance;
- ITOPS operational outcome and service recovery (#6846/#6851);
- persistent operations and harness drift (#6864/#6877).

Current research confirms why the boundaries matter:
- SREGym has 90 realistic SRE problems in a live cloud-native environment and reports up to a 40-point variation in end-to-end performance across fault types. Its 17-fault Lite cohort currently shows several systems at 100% E2E, so that narrow cohort is saturated for leaders even though it is not the full 90-problem suite.
- SRE-Marathon evaluates ongoing change and overlapping failures across three applications and about 60 faults per run; its best reported method reaches only 41.3/100 on its own metric.
- SWEOps-Bench evaluates 55 reproducible incidents across 16 Kubernetes operator projects; reported detection is 72.7–90.9% while end-to-end recovery is 14.5–52.7%.
- Incident-Arena evaluates 20 production-grounded tasks over three substrates with functional verifiers; its reported frontier models remain below 64.3%.
- ITBench-AA evaluates diagnosis on 59 tasks with three repeats, including 19 private tasks.
- EvoHarnessBench has 17 harness-evolution streams, 802 tasks, 520 tools, 42 skills and 62 agents; tool/skill/agent changes can erode previously solved-task performance.

These numbers are not directly comparable: scenario population, score, model/harness budgets and terminal propositions differ. Reproduce native protocols before claiming a ranking. Do not describe an OCE join pass as an SRE benchmark win.

## 8. Exit sequence

1. OCE, #6873, #6883, #6140 and #6851 owners approve the exact serialized crosswalk.
2. Freeze a small join-only public fixture using exact source fixture references; keep original owner corpora canonical.
3. Build a dependency-light read-only join verifier, with no new graph/ledger/authority.
4. Add focused mutation tests for every join boundary above.
5. Keep the held-out challenge under #6873/#6031; no candidate or scenario generator receives its answer key.
6. Reproduce local tests and hosted exact-head workflow; queued/skipped is not pass.

## 9. Claim ceiling

The join verifier establishes only that cited owner records bind to the same declared subject/configuration/time frontier while preserving owner-native dispositions. It does not prove source authenticity, scenario realism, hidden dependency absence, operational readiness, actual service delivery, legal validity, physical resilience or SOTA superiority.