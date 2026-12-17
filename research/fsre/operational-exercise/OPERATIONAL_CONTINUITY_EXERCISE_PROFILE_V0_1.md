# FSRE-OCE-001 — Operational Continuity Exercise Profile v0.1

**Status:** research specification; non-activating.  
**Tracking:** #7002.  
**Purpose:** validate exercise-record conformance, not operational readiness.

## 1. Record identity and scope

Every record binds:
- exercise ID and immutable record version;
- service, beneficiary/cohort, geography and scenario identifiers;
- exact configuration digest and configuration version;
- exercise start/end times and evidence cut-off;
- actual exercise mode and claimed mode;
- pinned profile ID, version and digest;
- declared participants, roles and organizational affiliations;
- exact upstream input references and evidence digests;
- ordered step records, findings and corrective actions.

The configuration digest binds the exercised arrangement, not merely a service name. Any material change to provider, dependency, topology, capacity, authority, funding, custody or service scope requires a new configuration identity or explicit requalification.

## 2. Exercise mode semantics

Modes are categorical and intentionally do not form a linear ladder:
- `TABLETOP`: discussion-based walkthrough; no live operational capability inferred.
- `COMPONENT_TEST`: a bounded component or control was tested.
- `PARTIAL_FAILOVER`: a declared subset of service functions was transferred or failed over.
- `FULL_FAILOVER`: the declared complete in-scope service configuration was failed over.
- `LIVE_OPERATIONAL_EXERCISE`: live operating procedures were exercised under an authorized plan.

The claimed mode must equal the recorded mode. A higher-sounding label cannot be inferred from the number of steps or evidence items.

## 3. Pinned profile

The profile ID/version/digest is pinned by the verifier. It declares:
- mandatory and optional steps in exact order;
- required roles and independence declarations;
- required upstream evidence kinds and owner labels;
- allowed exercise modes;
- validity windows and freshness requirements;
- critical findings and corrective-action rules.

Submitters cannot weaken requirements by changing the submitted profile and recomputing a digest. The verifier must match a trusted, locally pinned profile definition.

## 4. Owner-qualified inputs

The profile consumes references; it does not recalculate owner predicates.

| Input family | Owner boundary | OCE treatment |
|---|---|---|
| Recovery-option qualification | FSRE | Exact opaque report reference |
| Dependency inventory / common-cause disposition | Temporal dependency lineage / intervention owner | Exact report reference; graph separation is not proof of independence |
| Time-qualified capacity and resources | Resource / FSRE owner | Exact report reference; no scheduling |
| Access and spatial scope | Sol-Atlas | Exact report reference; no reachability computation |
| Purpose-bounded authority | Governance authority owner | Exact report reference; no authority issuance |
| Service trajectory and floor | FSRE trajectory owner | Exact report reference; no trajectory calculation |
| Obligation handoff and residual work | CivOS #6929 | Exact reference; no obligation mutation |
| Current custody | MYC-CAP #1130 | Exact reference; historical acceptance is not current health |
| Default / step-in / bounded remedies | MYC-CAP #1022 | Exact reference; OCE grants no step-in right |
| Finance commitments and reservations | Finance owner | Exact reference; no funding or settlement |
| Remediation closure | Independent retest owner per profile | Exact retest and post-retest closure evidence |

Each reference declares owner label, report kind, digest, configuration binding, scope, validity interval and evidence time. The OCE verifier checks structural agreement only. It does not cryptographically authenticate the source or prove the source owner is honest.

## 5. Required exercise sequence

The v0.1 profile declares the following ordered steps:
1. `SCENARIO_INJECTION`
2. `AUTHORITY_CHECK`
3. `DEPENDENCY_CHECK`
4. `PROVIDER_ACTIVATION`
5. `SERVICE_OBSERVATION`
6. `HANDOFF_RECONCILIATION`
7. `ROLLBACK_OR_HANDBACK`
8. `AFTER_ACTION_REVIEW`

Each step records status, actor/role, organization, timestamps, evidence reference(s), scope and findings. Optional skipped steps are not failures; required skipped or absent steps are incomplete unless a known gate failure takes precedence.

## 6. Corrective actions

Every finding has a stable corrective-action ID, severity, owner, due date, status and evidence references. A BLOCKING or MAJOR corrective action cannot close from a declaration alone. Closure requires:
- a completed `REMEDIATION_RETEST` step;
- exact configuration/profile binding for the retest;
- retest time later than the failed exercise and action creation;
- closure evidence created after and referring to the retest;
- independent retest role where required by the pinned profile.

Duplicate corrective-action IDs, closure-before-retest, stale closure evidence, or mismatched retest scope are invalid.

## 7. Dispositions and precedence

- `PASS_WITHIN_DECLARED_EXERCISE_SCOPE`: all structural requirements passed for the exact declared exercise.
- `INCOMPLETE`: required evidence, roles, steps, freshness or retest closure is absent/unknown.
- `FAILED`: a required step or required upstream gate is known to have failed.
- `INVALID_INPUT`: malformed, contradictory, out-of-profile, future-leaking, mismatched or prohibited claims.

Precedence: `INVALID_INPUT` > `FAILED` > `INCOMPLETE` > scoped pass.

## 8. Nonclaims

Every report keeps these claims false:
- production readiness;
- current or future service continuity;
- actual service delivery;
- resolution of the underlying human need;
- legal validity of an assignment, handoff or step-in;
- independent validation or authenticated witness identity;
- physical resilience or safety;
- causal benefit of the exercise;
- qualification of an unexercised provider.

Digests prove byte identity, not truth. Declared actor/organization separation is not identity verification or independence evidence.

## 9. Explicit non-goals

OCE does not:
- execute or orchestrate an exercise;
- dispatch providers or allocate resources;
- issue or mutate authority;
- transfer service obligations or custody;
- qualify substitute providers;
- compute dependency, capacity, spatial access or service trajectories;
- authenticate evidence sources or identities;
- provide a universal score, provider ranking or blacklist;
- certify production or legal readiness.

## 10. Qualification requirements

The frozen known-answer corpus must include positive, incomplete, failed and invalid records. Negative controls include future evidence, stale evidence, wrong configuration, wrong owner/type, profile downgrade, claim promotion, missing mandatory step, failed upstream gate, unauthorized role, duplicate corrective action, retest before closure, and unknown fields.

Require:
- 100% schema validation for public fixtures;
- zero positive dispositions for any frozen prohibited mutation;
- deterministic fixture regeneration;
- exact cross-implementation semantic agreement;
- all nonclaim flags false for every output;
- exact-head CI success (queued/skipped is not pass);
- independent reviewer and sealed challenge corpus before any runtime claim.

A local synthetic pass is not empirical or operational evidence.
