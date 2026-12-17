# OCE v0.1 — ITOPS, LISE and outcome-evidence interoperability

**Status:** composition contract proposal; owner review required.  
**Tracks:** OCE-001 #7002 / PR #7003; ITOPS-CAP #6846; ITOPS outcome adapter #6851; ITOPS continuous operations #6864; IPB-OBS #6140.

## 1. The key boundary

OCE validates the identity and completeness of an exercise record. It does not grade the operational agent, declare that recovery worked, or independently establish that an external effect occurred.

Keep these propositions distinct:

```text
exercise record conforms
!= exercise was sufficiently challenging
!= a planned action was authorized
!= an external effect occurred
!= the service's terminal functional contract passed
!= service stayed healthy for its observation horizon
!= the underlying beneficiary need was resolved
```

The OCE positive disposition is only `PASS_WITHIN_DECLARED_EXERCISE_SCOPE`. It must never be translated to ITOPS `AcceptedRecovery`, an FSRE service-floor pass, an authority grant or a Mycelix custody acceptance.

## 2. Reuse-first ownership map

| Concern | Existing owner | OCE relationship |
|---|---|---|
| Exercise identity, mode, profile, service/cohort/scenario/configuration/time and required-step record | OCE #7002 | Owns this thin envelope and structural conformance only |
| Recovery-option composition and time/capacity/dependency/service-floor calculations | FSRE #6938; PR #6940; PR #6941 | Opaque owner-native input references; no recomputation |
| Incident scenario, action semantics and operational-agent qualification | ITOPS-CAP #6846 | OCE supplies exercise context and record identity; ITOPS owns task semantics and agent comparison |
| Incident-specific mapping to independently qualified terminal recovery | ITOPS-OUTCOME-ADAPTER #6851 | OCE does not map action attempts to AcceptedRecovery |
| Public outcome fixtures and mutation controls | #6853 | Reuse; not a sealed challenge set |
| Overlapping incidents, change stream and persistent operational state | ITOPS-CONTINUOUS #6864 | OCE can reference the run/exercise manifest; continuous evaluator owns timeline scorecard |
| Evidence proposition, source relationship, completeness, temporal validity, partial effects and unknown outcomes | IPB-OBS #6140 | Reference exact observer/evidence dispositions; no shadow provenance graph |
| General verifier-created external outcome and oracle independence | #6357 and CIV-CORE-003 #4835 | Reuse exact outcome/oracle boundary |
| Experiment/run identity, artifact lineage and input/output digest | #5900 | Reuse exact run envelope |
| Challenge-set escrow and purpose-bound access | #6031 | Use for controlled blind/sealed holdouts; public fixtures remain public |
| Obligation, accepted handoff and residual work | CivOS #6929 | Reference only; no obligation mutation |
| Current custody and bounded step-in | MYC-CAP #1130 / #1022 | Reference only; no authority/custody mutation |

## 3. Cross-track record binding

An OCE record that is used in ITOPS or LISE evaluation should reference, not duplicate:

1. OCE profile ID/version/digest and exercise ID/version.
2. Exact service/cohort/scenario and configuration digest.
3. Exact ITOPS scenario manifest, environment image, initial-state digest, injected-fault identity, task/action profile and observation horizon.
4. Exact agent/model/tool profile and policy version, where the exercise evaluates an agent.
5. Exact authorization policy/decision reference for each consequential action.
6. Exact operation/action IDs and terminal outcome references from #6851/#6357.
7. Exact observer/evidence provenance and expected-action completeness references from #6140.
8. Exact independent evaluator/oracle identity and qualification result under #4835.
9. Challenge-set manifest/access receipt where a blind or sealed challenge is used under #6031.
10. Exact run/artifact digest lineage under #5900.

Every reference must carry its upstream owner and schema/version. OCE checks structural presence and the exact binding fields declared by its profile. The upstream owner remains responsible for authenticating and interpreting its own artifact.

## 4. Mapping exercise steps without semantic inflation

| OCE exercise step | Valid evidence examples | What it does not establish |
|---|---|---|
| SCENARIO_INJECTION | frozen scenario manifest and injector receipt | that the fault was physically or operationally realistic |
| AUTHORITY_CHECK | owner-native decision/policy reference for a specific action | execution or external effect |
| DEPENDENCY_CHECK | temporal dependency query and common-cause assessment | hidden/undeclared dependency absence |
| PROVIDER_ACTIVATION | request, provider acknowledgement, action receipt | actual service restoration |
| SERVICE_OBSERVATION | IPB-OBS-qualified observation with exact proposition, source and coverage | whole-service success if coverage is partial |
| HANDOFF_RECONCILIATION | CivOS accepted transfer and residual-obligation reference | delivery or resolution of human need |
| ROLLBACK_OR_HANDBACK | exact rollback/restore action plus observed persisted state | a future guarantee that no recurrence occurs |
| AFTER_ACTION_REVIEW | findings, corrective-action IDs and owner/deadline | corrective action effectiveness |
| REMEDIATION_RETEST | new bounded test and independently qualified terminal outcome | universal readiness beyond the retested scope |

A provider acknowledgement is not an independent observation. A log showing a command ran is not proof that a physical or externally visible effect occurred. A cleared alert is not proof of fix-specific functional recovery. A recovered service at one instant is not recurrence-free stability.

## 5. New research opportunity — not a new duplicate engine

A useful next experiment is a matched **exercise-to-outcome traceability bake-off** using the existing #6853 public outcome corpus and a separate OCE profile fixture:

- Candidate A: exercise document/AAR with manually linked evidence.
- Candidate B: exercise record with exact IDs and owner references but no dependency/coverage qualification.
- Candidate C: OCE profile + IPB-OBS propositions + ITOPS terminal outcome adapter.
- Candidate D: same as C with the independent oracle/evaluator boundary and controlled challenge access.

Use evaluator-authored mutations: drop one expected action, substitute configuration after the test, change a provider acknowledgement into an alleged independent observation, remove an upstream shared dependency, truncate the event sequence, make an evidence item future-dated, suppress a regression inside the observation horizon, or detach closure from its retest.

Primary outcomes should be:
- false claim-promotion rate;
- missing/partial expected-action detection;
- source-dependence and duplicated-corroboration errors;
- stale/future/configuration-mismatch acceptance;
- unknown-to-pass promotions;
- exact trace reconstruction time and reviewer agreement;
- false rejection of valid records;
- computation and reviewer cost per correctly qualified case.

This is a benchmark of integration correctness and evidence traceability, not an alternative to ITOPS's operational recovery benchmark.

## 6. Benchmark discipline and limits

- Public known-answer fixtures are regression controls. They must not be described as a hidden challenge set.
- A separate sealed challenge set must use #6031 custody/access controls or another explicitly independent arrangement.
- Candidate, evaluator, oracle, challenge custodian and promotion authority remain distinct roles.
- Each scheduled case gets exactly one terminal disposition; Timeout, Unsupported, NotRun, Invalid and Unknown remain visible.
- Report false acceptance and false rejection with exact denominators and confidence intervals. A zero error count on 31 fixtures is not a production risk estimate.
- Use multiple independent scenario families; repeated seeds on a single scenario do not establish generalization.
- Preserve all nonclaims and owner-specific authority boundaries.

## 7. Exit criteria

1. Owner review confirms that OCE consumes only references and never duplicates ITOPS/IPB-OBS/FSRE computation.
2. A crosswalk test binds the same exact exercise, environment, configuration, task, action, source and observation horizon across OCE and ITOPS records.
3. Frozen public regression cases and separately escrowed challenge cases are disjoint and provenance-labelled.
4. The evaluator rejects all listed mutations and reports exact violation codes.
5. Python/Go or other independent implementations agree on canonical semantic output.
6. Local and hosted exact-head qualification are reported separately; queued/skipped is not pass.
7. The final claim ceiling is limited to record conformance and the exact terminal outcomes actually qualified by their owners.
