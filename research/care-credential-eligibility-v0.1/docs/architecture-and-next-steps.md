# Architecture and Next Experiments

## Current Mycelix gap

The Commons CareCredential v1 record includes holder, credential type, issuer string, issue/expiry times, a mutable verified boolean, and free-form metadata. New entries start unverified; a separate verification path can set the flag. This does not encode a portable verifier receipt, task scope, jurisdiction or Identity credential ID.

The Identity revocation zome uses a string credential ID. Its current check response can report ACTIVE when there is no revocation link and does not return an issuer-signed monotonic status snapshot. The W3C-style Identity credential verifier treats UNKNOWN as a verification error, but it still does not prove the join from a Commons action hash to the exact Identity ID/issuer pair.

## Paradigm shift

Move from boolean verification to claim-specific, time-bounded eligibility:

record hash + holder + issuer + VC ID -> signed credential -> task scope -> jurisdiction -> verifier -> current issuer status -> resident consent -> exact effect gate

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

Do not make local robot/home-device interlocks dependent on a remote Holochain query.

## Bitstring Status List interoperability finding

The current Identity VC issuance code constructs a BitstringStatusListEntry with statusListIndex "0" and statusListCredential set to None. The CredentialStatus model permits optional values, so this shape serializes, but it is not a usable W3C status-list pointer: statusListCredential MUST be a URL to a VC whose type includes BitstringStatusListCredential. The statusListIndex MUST be a non-negative base-10 integer string. Zero is valid; the problem is that no list URL is supplied. The optional status-entry id is not a substitute, and statusListIndex is the only link to the status bit.

The issuance path gives every credential index zero. If these were later attached to the same status-list URI and purpose, they would collide on one bit. The source path does not establish a status-list VC publisher/index allocator. A separate status-list credential issuer is permitted by W3C and should have its own trust policy.

The status-list VC stores encodedList inside credentialSubject, whose type is BitstringStatusList. The adapter must check that the requested pointer URL is the exact URL actually dereferenced, that the requested purpose is present, and that validFrom/validUntil and a local freshness policy are satisfied. The status-list VC's own id is OPTIONAL in W3C v1.0: do not require it to be present merely to bind the fetched response. Do not assume a signed but old holder-stapled list is current.

Recommended integration:
1. Add a status-list VC publisher and serialized unique randomized index allocator.
2. Bind each issued VC to the actual list URL and allocated index.
3. Publish signed list updates with a defined validity window.
4. Use a separate trust set for status-list issuers; preserve original credential issuer separately.
5. Add cross-language vectors for proof verification, GZIP decompression, bit ordering and index extraction.
6. Until this lifecycle exists, do not advertise W3C Bitstring Status List support from the placeholder. Use a clearly named Mycelix revocation profile or fail strict status-enabled issuance.

## Benchmark protocol

Keep denominators separate:

- false admission on hard negatives;
- false rejection and unnecessary hold on valid positives;
- stale/unknown revocation acceptance;
- status-list pointer conformance and missing-list rate;
- duplicate status slot allocation per list URI and purpose;
- cross-language status-bit decoding agreement;
- issuer/holder/record/VC-ID mapping errors;
- scope and jurisdiction mismatch;
- consent subject/grantee/purpose/resource/data-class mismatch;
- revocation-to-block delay at each effect boundary;
- alternate-route bypass rate;
- unknown outcome fraction;
- p50/p95/p99 latency, CPU, memory and DHT/status-list traffic by consistency mode.

Include positive controls, hard negatives, stale/unknown cases, an allow-all baseline and a deny-all baseline. Freeze hidden held-out combinations and an independent oracle. Do not compare headline percentages across different tasks, threat models, models, infrastructure or evaluators.

## Comparator arms

- Legacy verified bool + existing status check (characterize, do not treat as sufficient).
- Fail-closed W3C-style Identity verifier.
- Issuer-published W3C Bitstring Status List verifier.
- Higher-consistency authorization path where available.
- Proposed Mycelix exact mapping + currentness + consent conjunction.

## Claim ceiling

The local oracle pass proves only that the deterministic evaluator responds as expected to its supplied synthetic evidence. It does not prove cryptographic authenticity, Holochain DHT freshness, source completeness, field competence, clinical suitability, production enforcement, legal compliance or absence of alternate effect paths.

The status-list publisher must also implement the W3C generation profile: random index assignment; default 131,072-entry minimum unless an ecosystem profile sets a different bound; at least 16 KB uncompressed bitstring; GZIP + Multibase base64url encoding without padding; and the specified bit ordering. Privacy matters: prefer holder-stapled status or cacheable privacy-preserving retrieval (e.g. OHTTP / a CDN not operated by the issuer) over per-credential issuer lookup. A verifier may still reject an older stapled list and retrieve a fresher list. v0.1 does not implement these wire-level operations.

## Holochain currentness boundary

Holochain validation receipts confirm that particular validation authorities received, validated and stored DHT operations; the developer documentation explicitly cautions that accumulated receipts do not guarantee the current availability of the action because validators can disappear or be replaced. Public DHT data is stored on a shard/authority model and distributed through gossip. Consequently a receipt count or an absence from a local query should not be promoted into an issuer-authenticated, globally current ACTIVE status. The production adapter needs an explicitly defined currentness contract (issuer-signed snapshot, bounded lease, quorum/barrier, or hold-on-unknown policy), tested under partitions and late gossip. See the official [validation receipt guide](https://developer.holochain.org/build/validation-receipts/) and [DHT overview](https://developer.holochain.org/concepts/4_dht/).
