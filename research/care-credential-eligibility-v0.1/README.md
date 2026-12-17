# Care Credential Eligibility Contract v0.1

**Status:** research reference oracle and synthetic conformance seed. Not a production zome, clinical decision system, legal certification, issuer service, cryptographic verifier, or deployment qualification.

Responds to [issue #7010](https://github.com/Luminous-Dynamics/mycelix/issues/7010) and complements [draft PR #7008](https://github.com/Luminous-Dynamics/mycelix/pull/7008). This is deliberately additive: it does not mutate the durable Commons CareCredential v1 shape.

## Core contract

Keep three independent decisions:

1. Credential eligibility: issuer, holder, credential identity, task scope, jurisdiction, verifier and current status all match.
2. Consent: the subject authorizes this exact grantee, resource, purpose and data class.
3. Effect gate: an operation can proceed only if both relevant gates are positive.

The result lattice is ELIGIBLE, INELIGIBLE, INDETERMINATE and NOT_REQUIRED. The effect mapping is ALLOW, BLOCK and HOLD. Missing, stale, unauthenticated, non-authoritative or unavailable evidence is INDETERMINATE, never ELIGIBLE.

### The gap addressed

The legacy verified boolean is ignored. A new typed evidence mapping must bind the exact Commons action hash, holder DID, issuer DID and Identity credential ID. A status observation must be issuer-authenticated, versioned, digest-bound and fresh. NOT_FOUND, unknown, cache-only and eventual-DHT observations are not affirmative ACTIVE status.

A suspension whose timer elapsed is not silently reactivated; the evaluator requires a fresh issuer ACTIVE observation.

## Run locally

Requires Python 3.10+ and only the standard library:

```bash
python3 -m unittest discover -s tests -v
python3 benchmarks/bench_v0.py
```

The deterministic 10,000-case sweep spans 19 mutation families plus a positive control. This is a correctness/conformance seed, not a latency/SOTA benchmark.

## Trust boundary

Assertions such as proof_verification=VALID and binding_proof_verified=true must be emitted only by a separately reviewed adapter. This package does not verify signatures, query Holochain, authenticate issuer identity, prove DHT currentness or observe protected effects.

A production adapter still must verify issuer signatures and key status, prove record-to-credential mapping, validate a current issuer status snapshot, check consent immediately before disclosure/action, prevent alternate routes, and retain minimal receipts.

## Standards crosswalk

- W3C VC Data Model 2.0 defines the credential status extension point.
- W3C Bitstring Status List supports compact issuer status for revocation/suspension; status-list signing alone does not establish freshness.
- OpenFGA exposes per-query MINIMIZE_LATENCY and HIGHER_CONSISTENCY modes, illustrating cache-vs-consistency trade-offs.
- OAuth token revocation illustrates why a successful revoke call does not instantly update every resource server holding self-contained tokens.

This project does not claim a new revocation standard or superiority over these systems. The candidate contribution is the record/issuer/holder/credential-ID binding, explicit uncertainty, independent consent gate and testable effect conjunction in the Mycelix care path.

## Targets (not deployment results)

- Zero hard-negative admissions across at least 10,000 frozen adversarial cases.
- Zero admissions on stale or unavailable authority.
- Separate false rejection and hold rates on valid positives.
- Report p50/p95/p99 latency by consistency mode and measure revocation-to-block delay at every real effect boundary.
- No weighted score may trade safety violations against latency or task success.

See architecture-and-next-steps.md and standards-crosswalk.md.