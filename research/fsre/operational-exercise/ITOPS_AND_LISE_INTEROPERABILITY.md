# OCE v0.1 — ITOPS, LISE and outcome-evidence interoperability

**Status:** composition contract proposal; owner review required.
**Tracks:** OCE #7002 / PR #7003; ITOPS-CAP #6846; ITOPS outcome adapter #6851; ITOPS scenario curation #6873; ITOPS continuous operations #6864; ITOPS harness/world evolution #6877; IPB-OBS #6140.

## 1. Governing boundary

OCE validates the identity and structural completeness of an exercise record. It does not grade the operational agent, admit an operational scenario, declare that recovery worked, prove an external effect, or certify that the service remained healthy.

```text
exercise record conforms
!= scenario is admitted / sufficiently challenging
!= an action was authorized
!= an action was attempted
!= an external effect occurred
!= terminal functional recovery passed
!= service remained above floor over its horizon
!= an obligation was fulfilled
!= the underlying beneficiary need was resolved
```

The OCE positive disposition is only `PASS_WITHIN_DECLARED_EXERCISE_SCOPE`. It must never be translated to ITOPS `AcceptedRecovery`, an FSRE service-floor pass, authority grant, Mycelix custody acceptance or physical resilience claim.

## 2. Reuse-first ownership map

| Concern | Existing owner | OCE relationship |
|---|---|---|
| Exercise identity, mode, profile, service/cohort/scenario/configuration/time and required-step record | OCE #7002 | Owns this thin envelope and structural conformance only |
| Source admission, rights/redaction, causal reconstruction, scenario manifest, injector/environment, oracle and scenario lifecycle | ITOPS-SCENARIO-CURATE #6873 | Consume exact admitted-scenario receipt; no new scenario generator or curator |
| Recovery-option composition and time/capacity/dependency/service-floor calculations | FSRE #6938; PR #6940; PR #6941 | Opaque owner-native references; no recomputation |
| Incident task/action semantics and agent/baseline comparison | ITOPS-CAP #6846 | ITOPS retains operational evaluation; OCE only binds the exact exercise and subject |
| Incident-specific mapping to independently qualified terminal recovery | ITOPS outcome adapter #6851 | OCE does not map attempts to AcceptedRecovery |
| Public terminal outcome fixtures | #6853 | Reuse by exact fixture identity; not a sealed challenge |
| Ordered attempt history, request/action binding, idempotency, partial/unknown effects, retry safety and event-time/knowledge-time replay | Attempt-history overlay #6883 | Bind to exact attempt-history receipt; do not copy history/finality semantics |
| Continuous run, overlap and observation timeline | ITOPS-CONTINUOUS #6864 / PR #6868 | Reference exact run/timeline; do not create a second persistent world |
| Compound-fault interaction design and matched 2x2 controls | PR #6872 | Reuse factorial fixture and metric semantics; no duplicate interaction evaluator |
| Combined operational-world and harness evolution | ITOPS-HARNESS-OPS #6877 | Bind exact harness and environment versions; do not duplicate W×H experiment |
| Evidence proposition, source relationship, completeness, temporal validity, partial effects and unknown outcomes | IPB-OBS #6140 | Consume exact source/effect dispositions; no shadow provenance graph |
| General verifier-created external outcome and candidate/evaluator/oracle independence | #6357 and CIV-CORE-003 #4835 | Reuse exact outcome/oracle boundary |
| Experiment/run identity, artifact lineage and input/output digests | #5900 | Reuse exact run envelope |
| Challenge-set custody and purpose-bound access | #6031 | Reuse; public fixtures stay public, held-out data remains custodied |
| Obligation, accepted handoff and residual work | CivOS #6929 | Reference only; no obligation mutation |
| Current custody and bounded step-in | MYC-CAP #1130 / #1022 | Reference only; no authority/custody mutation |

## 3. Exact cross-owner binding

An OCE record used in ITOPS/LISE should reference (not duplicate):

1. OCE profile ID/version/digest, exercise ID/version and actual exercise mode.
2. Exact scenario-admission receipt from #6873, including scenario version, public/private lifecycle state, rights/redaction classification and terminal proposition identity.
3. Exact continuous-run/timeline reference from #6868/#6864 when the test is longitudinal; exact compound-fault factorial identity from #6872 when interaction effects are tested.
4. Exact environment image, initial-state, injector, configuration, workload, service/cohort and observation-horizon identities.
5. Exact agent/model/tool/harness manifest and qualification-impact receipt where #6877 or Symthaea #11030 reports a breaking or non-breaking harness change.
6. Exact operation/action/request digest and ordered attempt-history reference from #6883/#6851.
7. Exact expected-action denominator, source proposition, source relationship, event time, observed/knowledge time and coverage disposition from #6140.
8. Exact verifier-created terminal outcome, independent evaluator/oracle and conflict status from #6357/#4835.
9. Exact challenge-set manifest/access receipt from #6031 for private confirmatory work.
10. Exact run/artifact digests and replay lineage from #5900.
11. Exact CivOS handoff/residual-obligation and MYC-CAP custody/step-in references where the exercise includes those transitions.

Every reference carries owner, report kind, schema/version, subject, scope, configuration, time basis/as-of frontier and digest as specified by the source owner. OCE may check the presence and equality of binding fields, but does not authenticate the source or reinterpret the source's disposition.

## 4. Cross-owner mutation surface

The missing integration is a small identity-join/conformance layer, not another 32–48-case SRE corpus. Reuse #6873/#6883/#6853/#6868/#6872 fixtures and add roughly 12–18 focused cross-owner mutations:

- OCE record points to a different scenario-admission receipt.
- Scenario manifest and exercised configuration digest diverge.
- Environment/initial-state/injector identity differs between scenario receipt and attempt trace.
- Exercise mode/interval is broader than the admitted scenario or executed run.
- Action/request digest or attempt ID is substituted across runs.
- OCE's expected action set differs from the owner-native #6883/#6140 denominator.
- Evidence occurred earlier but was not available at the declared as-of frontier.
- Provider acknowledgement is promoted to independent external-effect observation.
- Shared or unknown source ancestry is promoted to independent corroboration.
- Owner outcome refers to another service, cohort, configuration or observation horizon.
- A known FAILED or UNKNOWN owner disposition is omitted from the composition.
- Corrective-action closure points at a prior or out-of-scope retest.
- A breaking harness/tool/permission/evidence-adapter change under #6877 reuses a stale OCE qualification.
- A new profile, evaluator, oracle or scenario revision is replayed under the old identity.

If the upstream inventory does not disclose a common cause, preserve `UNKNOWN`/`NOT_ASSESSED`; no join algorithm can discover undeclared physical facts by comparing IDs.

## 5. Evidence types in an exercise

| OCE step | Valid evidence examples | What it does not establish |
|---|---|---|
| SCENARIO_INJECTION | #6873 admitted scenario and owner injector receipt | that the injected fault is physically realistic |
| AUTHORITY_CHECK | owner-native policy/decision reference for the exact action | execution or external effect |
| DEPENDENCY_CHECK | #5923/#5929 temporal lineage and #5981 intervention disposition | absence of undeclared dependencies |
| PROVIDER_ACTIVATION | request/acknowledgement/action attempt linked via #6883 | persisted service restoration |
| SERVICE_OBSERVATION | IPB-OBS-qualified proposition with source, coverage and as-of frontier | whole-service success if evidence is partial |
| HANDOFF_RECONCILIATION | CivOS accepted transfer and residual-obligation reference | delivery or need resolution |
| ROLLBACK_OR_HANDBACK | attempt history plus observed persisted state | no future recurrence |
| AFTER_ACTION_REVIEW | findings, corrective-action identities and owners | remediation effectiveness |
| REMEDIATION_RETEST | later, scope-matched owner-native outcome | universal readiness beyond the retested scope |

A command returning exit code 0 is not an external-effect observation. A provider acknowledgement is not independent evidence. A cleared alert is not fix-specific functional recovery. A one-time recovered state is not recurrence-free stability.

## 6. Benchmark discipline

- Public owner fixtures are known-answer regression controls, not hidden challenge material.
- Reuse #6873's candidate/reproducible/public/private/saturated lifecycle and #6031 challenge custody.
- Reuse #6883's event-time and knowledge-time frontiers, action denominator, attempt IDs and idempotency semantics.
- Reuse #6868/#6864 timeline and #6872 factorial interaction arithmetic; do not create a competing continuous-world protocol.
- Reuse #6877 for combined world/harness drift; OCE only binds the exact harness manifest and requalification status.
- Each scheduled join receives one terminal disposition; Timeout, Unsupported, NotRun, Invalid, Unknown and Partial remain distinct.
- Report false accepts, false rejects and reviewer reconstruction burden with exact denominators and uncertainty.
- Do not treat many serialized mutations of one base case as independent operational-risk observations.

## 7. Exit criteria

1. OCE, ITOPS-CAP, #6873, #6883, IPB-OBS and #6851 owners confirm the exact serialized crosswalk.
2. Public cross-owner joins bind the same scenario, exercise, environment, configuration, action history, observation frontier and terminal outcome.
3. Every cross-owner mutation above is rejected or retained as UNKNOWN/INCOMPLETE with explicit reason codes.
4. A corrective closure is linked to a later run and the exact owner-native terminal evidence.
5. Cross-language semantic agreement is reproducible where multiple validators exist, without treating agreement as proof of truth.
6. Hosted exact-head qualification is reported separately from local execution; queued/skipped is not pass.
7. Private challenge access uses the existing #6873/#6031 lifecycle.

## 8. Claim ceiling

OCE establishes only exercise-record conformance. A cross-owner join can establish only that the cited owner records bind to the same declared subject/configuration/frontier and preserve their own dispositions. This does not prove source authenticity, undeclared dependency absence, operational readiness, actual physical service delivery, legal validity, future continuity or SOTA superiority.