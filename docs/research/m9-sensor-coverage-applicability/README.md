# M9 Sensor Coverage Applicability Adapter (M9-SCA) v0.1

**Parent owner:** Mycelix #6219 — LISE assurance invalidation and targeted requalification  
**Related owners:** #181, #1087, #1207, #2631, #4753, #4835, #6136, #6140, #6214, #6219  
**Status:** public synthetic adapter seed; no production integration or blind holdout

## Purpose

This profile makes the M9 sensor-coverage proposition consumable by the existing LISE claim-specific invalidation architecture. It tests whether owner-produced evidence results all refer to the same claim, subject, scope, evidence frontier, operation and expected action denominator.

It does **not** implement sensor attestation, evidence provenance, change-impact closure, currentness, operation history, exact-operation authorization, a generic EvidenceLease, a trust registry or an effect executor.

## Paradigm shift

The question is not "is the sensor healthy?" It is:

> Which exact claim does this sensor evidence support, for which subject and observation frontier, under which source/observer dependencies, with what completeness, and can that claim still be used for this exact operation?

A sensor report may remain cryptographically authentic while its measurement profile is no longer applicable to a changed build. A source may remain authentic while independence is downgraded after a shared collector is discovered. A current observation may still be incomplete for the expected action set. A valid historical approval is not permission to commit a later changed operation.

## Owner boundaries — compose, do not duplicate

| Property | Owner consumed | M9-SCA responsibility |
|---|---|---|
| Reusable evidence horizon | #181 EvidenceLease | Check that a consumer cap never exceeds the owner horizon; no new lease algebra |
| Subject/evidence applicability | #1087 EvidenceApplicability | Preserve exact owner disposition for the scoped sensor/measurement claim |
| Temporal currentness/frontier | #2631 CurrentnessAssessment and #1207 causal/epoch semantics | Verify same declared frontier reference; do not create clock/currentness service |
| Source relationship / independence / observation coverage | #6140 | Preserve owner dispositions; never promote provider/self-reported evidence |
| Scoped operation history / denominator | #6214 | Check exact action-denominator binding |
| Exact operation / effect boundary | #6136 and #4753 | Check operation digest reference; always recheck owner finality at effect boundary |
| Change-impact closure | #6219 | Preserve affected/unaffected/change-coverage outputs; do not compute a second dependency graph |
| Evaluator/oracle separation | #4835 | Keep fixtures and answer key separate; public files are calibration only |

The M9 prototype's old private TTL/SQLite/event-chain design is **not** proposed as a replacement for #181 or any owner-native state. Sensor-specific details (boot/config/build/kernel/hooks, per-sensor counter ownership, expected sensor set) belong in the M9 domain profile and owner-provided evidence references.

## Adapter output

The reference validator returns only:
- **binding_status:** whether owner outputs are complete and consistently bound to one claim/subject/scope/frontier/operation/action denominator;
- **horizon_status:** whether the consumer cap respects #181's verified interval;
- individual owner dispositions: applicability, currentness, source relationship, observation coverage, history completeness, finality and change coverage.

It never returns PERMIT, AUTHORIZED, CURRENT=true, INDEPENDENT=true or a generic assurance score. The effect-boundary instruction is always RECHECK_OWNER_FINALITY.

## Public fixtures

- 20 synthetic scenarios in 10 strict A/B one-leaf pairs.
- Separate 20-row expected-output file.
- Cases cover target-subject mismatch, frontier mismatch, horizon widening, common-cause discovery, incomplete observation coverage, action-denominator mismatch, operation substitution, incomplete history, incomplete change frontier and dimension-specific requalification.
- No blind holdout. These fixtures test the adapter join, not the source-owner algorithms.

## Run

    python3 validate.py

The validator uses only Python's standard library. The Draft 2020-12 corpus schema validates the top-level scenario envelope and references the per-record scenario schema; the oracle has its own schema. The bundled validator performs closed-field/semantic checks using the Python standard library and is not represented as a full JSON Schema 2020-12 engine.

## Qualification targets (prospective, not results)

- 0 mismatched subject/scope/frontier/operation/action bundles accepted.
- 0 consumer horizon widenings accepted.
- 100% preservation of owner-specific status axes.
- 0 cases where a binding result becomes effect permission.
- 100% rejection of any owner bundle that is incomplete, cross-subject or cross-frontier.
- Separate under-invalidation, over-invalidation, false-independence and coverage-completeness denominators in the parent #6219 programme.

## Industry positioning

NIST SP 800-137 / RMF Monitor supplies an established continuous-monitoring and ongoing-authorization framework; TUF addresses signed metadata expiry, rollback/freeze and delegated-role lifecycle; Sigstore Rekor provides transparency-log inclusion/checkpoint consistency. None is a drop-in semantic applicability engine for sensor evidence. M9-SCA does not replace them: it asks whether their outputs, M8 sensor observations and LISE exact-operation claims are joined without widening or scope substitution.

SRE benchmarks such as SREGym, SWEOps-Bench and SRE-Marathon evaluate diagnosis/mitigation/recovery under operational faults. This adapter does not measure agent repair capability, so their headline scores are not score-compatible. The relevant contribution is a new evidence-currentness and cross-owner binding axis that can later be consumed by ITOPS/FSRE scenario runs.

## Claim ceiling

A passing fixture replay establishes only that the adapter preserves and cross-binds the supplied synthetic owner outputs. It does not authenticate sources, establish observer independence, prove global sensor completeness, validate legal authority, authorize external effects, or establish production security or SOTA superiority.
