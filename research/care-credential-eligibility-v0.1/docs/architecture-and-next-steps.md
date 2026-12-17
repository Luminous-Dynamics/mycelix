# Architecture and Next Experiments

## Current Mycelix gap

The Commons CareCredential v1 record includes holder, credential type, issuer string, issue/expiry times, a mutable `verified: bool`, and free-form metadata. New entries start unverified; a separate verification path can set the flag. This does not encode a portable verifier receipt, task scope, jurisdiction or Identity credential ID.

The Identity revocation zome uses a string credential ID. Its current check response can report ACTIVE when there is no revocation link and does not return an issuer-signed monotonic status snapshot. The W3C-style Identity credential verifier treats UNKNOWN as a verification error, but it still does not prove the join from a Commons action hash to the exact Identity ID/issuer pair.

## Paradigm shift

Move from boolean verification to claim-specific, time-bounded eligibility:

`record hash + holder + issuer + VC ID -> signed credential -> task scope -> jurisdiction -> verifier -> current issuer status -> resident consent -> exact effect gate`

Do not combine these into one reputation/trust number. Authenticity, expiry, scope, jurisdiction, revocation and consent are different claims.

## Result lattice

- ELIGIBLE: all required evidence is authenticated by the adapter, bound, current and policy-matching.
- INELIGIBLE: positive evidence of a disqualifier (revoked, suspended, expired, wrong issuer/holder/scope/jurisdiction).
- INDETERMINATE: missing, stale, unauthenticated, unavailable, eventual-only or inconsistent evidence.
- NOT_REQUIRED: policy explicitly says no credential is required for this task.

The effect boundary allows only an eligible credential plus an independently authorized consent result. Unknown maps to HOLD, never ALLOW.

## Holochain integration sequence

1. Add a versioned Commons evidence reference; preserve v1 bytes/readers.
2. Bind Commons action hash, holder DID, issuer DID and Identity VC ID with authenticated mapping evidence.
3. Define issuer-signed status snapshots with issuer/ID, revision, digest and checked_at. NOT_FOUND must remain distinct from ACTIVE.
4. Do not infer ACTIVE from a missing DHT link. DHT eventual reads cannot populate issuer_signed_snapshot.
5. Re-check required credential and consent before disclosure or service acceptance, not when the shortlist was generated.
6. Add Sweettest with multiple agents, delayed DHT gossip, disconnected issuer, stale cache, rejoin, concurrent status events and replayed snapshots.
7. Test direct zome, bridge, SDK, UI and legacy paths as alternate-route negative controls.
8. Capture an effect witness proving no protected disclosure or mutation occurs on HOLD/BLOCK.

Do not make local robot/home-device interlocks dependent on a remote DHT query.

## Benchmark protocol

Keep denominators separate:

- false admission on hard negatives;
- false rejection and unnecessary hold on valid positives;
- stale/unknown revocation acceptance;
- record/holder/issuer/VC-ID mapping errors;
- scope and jurisdiction mismatch;
- consent subject/grantee/purpose/resource/data-class mismatch;
- revocation-to-block delay at each effect boundary;
- alternate-route bypass rate;
- unknown outcome fraction;
- p50/p95/p99 latency, CPU, memory and DHT traffic by consistency mode.

Include positive controls, hard negatives, stale/unknown cases, an allow-all baseline and a deny-all baseline. Freeze hidden held-out combinations and an independent oracle. Do not compare headline percentages across different tasks, threat models, models, infrastructure or evaluators.

## Comparator arms

- Legacy verified bool + existing status check (characterize, do not treat as sufficient).
- Fail-closed W3C-style Identity verifier.
- Issuer-published W3C Bitstring Status List verifier.
- Higher-consistency authorization path where available.
- Proposed Mycelix exact mapping + currentness + consent conjunction.

## Claim ceiling

The local oracle pass proves only that the deterministic evaluator responds as expected to its supplied synthetic evidence. It does not prove cryptographic authenticity, Holochain DHT freshness, source completeness, field competence, clinical suitability, production enforcement, legal compliance or absence of alternate effect paths.
