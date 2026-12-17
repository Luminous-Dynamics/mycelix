# Care Credential Eligibility Contract v0.1

**Status:** research reference oracle and synthetic conformance seed. Not a production zome, clinical decision system, legal certification, issuer service, cryptographic verifier, or deployment qualification.

Responds to [issue #7010](https://github.com/Luminous-Dynamics/mycelix/issues/7010), complements [draft PR #7008](https://github.com/Luminous-Dynamics/mycelix/pull/7008), and is proposed in [draft PR #7019](https://github.com/Luminous-Dynamics/mycelix/pull/7019). It is deliberately additive: the durable Commons CareCredential v1 record is not changed.

## Core contract

Keep three independent decisions:

1. Credential eligibility: issuer, holder, credential identity, task scope, jurisdiction, verifier and current status all match.
2. Consent: the subject authorizes this exact grantee, resource, purpose and data class.
3. Effect gate: an operation can proceed only if both relevant gates are positive.

The result lattice is ELIGIBLE, INELIGIBLE, INDETERMINATE and NOT_REQUIRED. The effect mapping is ALLOW, BLOCK and HOLD. Missing, stale, unauthenticated, non-authoritative or unavailable evidence is INDETERMINATE, never ELIGIBLE.

### The gap addressed

The legacy verified boolean is ignored. A typed evidence mapping binds the exact Commons action hash, holder DID, issuer DID and Identity credential ID. A status observation must be issuer-authenticated, versioned, digest-bound and fresh. NOT_FOUND, unknown, cache-only and eventual-DHT observations are not affirmative ACTIVE status.

A suspension whose timer elapsed is not silently reactivated; the evaluator requires a fresh issuer ACTIVE observation.

### Second finding: incomplete Bitstring Status List pointer

The current Identity VC issuance path sets every BitstringStatusListEntry statusListIndex to "0" and leaves statusListCredential unset. Zero is a valid index; the defect is that there is no URL to dereference to the status-list VC. The index is the only link to a status bit, and all credentials sharing index zero would collide if placed on the same list. The optional status-entry id is not a substitute for statusListCredential.

The reference status-list oracle checks pointer and list-VC shape, the adapter's exact dereference URL, purpose, correct placement of credentialSubject.encodedList, separate status-list issuer trust, freshness and adapter-decoded 1-bit status. The status-list VC's own id is optional under W3C v1.0. It does not itself fetch or cryptographically verify the list, decompress the bitstring or extract the bit.

## Run locally

Requires Python 3.10+ and only the standard library for the evaluator/tests:

```bash
python3 -m unittest discover -s tests -v
python3 benchmarks/bench_v0.py
python3 benchmarks/bench_status_list_v0.py
```

The two deterministic 10,000-case sweeps cover 19 credential/consent mutation families and 13 status-list mutation families, each with a positive control. These are conformance/correctness sweeps, not throughput comparisons or SOTA claims.

## Trust boundary

Assertions such as proof_verification=VALID, binding_proof_verified=true and status_list proof/decoded-bit results must be emitted only by a separately reviewed adapter. This package does not verify Ed25519/Data Integrity proofs, query Holochain, authenticate issuer identity, fetch or decompress a status list, decode status bits, prove DHT currentness or observe protected effects.

A production adapter still must verify issuer signatures and key status, prove record-to-credential mapping, validate a current issuer status snapshot, check consent immediately before disclosure/action, prevent alternate routes, and retain minimal receipts.

## Standards crosswalk

- W3C VC Data Model 2.0 defines the credential status extension point.
- W3C Bitstring Status List v1.0 requires statusListCredential and statusListIndex; index is the only link to the bit; encodedList is inside credentialSubject. The status-list issuer may differ from the original VC issuer.
- OpenFGA exposes per-query MINIMIZE_LATENCY and HIGHER_CONSISTENCY modes, illustrating cache-vs-consistency trade-offs.
- OAuth token revocation illustrates why a successful revoke call does not instantly update every resource server holding self-contained tokens.

This project does not claim a new revocation standard or superiority over these systems. The candidate contribution is the record/issuer/holder/credential-ID binding, explicit uncertainty, independent consent gate and testable effect conjunction in the Mycelix care path.

## Targets (not deployment results)

- Zero hard-negative admissions across at least 10,000 frozen adversarial cases per contract layer.
- Zero admissions on stale or unavailable authority.
- Separate false rejection and hold rates on valid positives.
- Report p50/p95/p99 latency by consistency mode and measure revocation-to-block delay at every real effect boundary.
- Zero duplicate (status-list URI, purpose, integer index) slots.
- No weighted score may trade safety violations against latency or task success.

See architecture-and-next-steps.md, bitstring-status-list-audit.md and standards-crosswalk.md.

The production Bitstring Status List work must still implement the standard's minimum-size and actual encoding algorithm (default minimum 131,072 entries, at least 16 KB uncompressed bitstring, GZIP plus Multibase base64url, defined bit order), randomized index assignment, privacy-preserving status-list delivery, and cross-language decoding vectors. The v0.1 fixtures only exercise shape/decision semantics; they are not valid status-list wire vectors. W3C allows ecosystem-defined statusPurpose strings; this care profile interprets revocation and suspension, while unknown purposes become INDETERMINATE. A production publisher still needs the default 131,072-entry minimum (unless an ecosystem profile changes it), at least 16 KB uncompressed bitstring, GZIP + Multibase base64url encoding, randomized indexes and correct bit ordering. Status-list retrieval should be privacy-preserving (for example, holder stapling, OHTTP or a CDN not operated by the issuer), and a verifier may require a newer list. A holder-stapled list may be privacy preserving, but a verifier may require a newer list.
