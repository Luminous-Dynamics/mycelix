# Mycelix Research: User-Controlled Entertainment Interoperability

**Status:** Related-work and architecture proposal; no zome behavior changed  
**Date:** 2026-12-20  
**Parent programme:** Luminous Media

## 1. Important scope distinction

The existing Mycelix Media cluster is designed for decentralized journalism and content provenance: publication, author attribution, fact-checking and community curation.

Mycelix Music is a separate research/prototype programme focused on artist economics and music distribution. Its README explicitly describes the current source as a prototype, not a production release; it includes HLS/DASH-related streaming code, but that is not evidence of a production-grade universal video player or universal provider integration.

This proposal does **not** redefine either project.

It identifies the Mycelix capabilities that could support a separate entertainment-interoperability domain:
- portable identity and household authority;
- consent and provenance;
- user-controlled watchlists and preference data;
- creator attribution and licensing;
- optional private synchronization;
- auditable, revocable data-sharing relationships.

Do not fold commercial streaming credentials, provider DRM, or public viewing histories into the journalism publication/fact-checking zomes.

## 2. The architectural shift: portable personal state, federated provider truth

The user's personal media state and providers' commercial catalog state have different authorities.

| Data | Authority | Mycelix role |
|---|---|---|
| Work metadata | Licensed catalog/source | Preserve source and version provenance |
| Streaming offer | Provider or licensed availability source | Store signed/attributed observation |
| Provider entitlement | Provider account / user-authorized evidence | Record evidence class; never invent access |
| Watchlist | User or household | Portable, exportable and revocable |
| Local playback progress | User's device | Store as local assertion |
| Provider playback progress | Authorized provider integration | Preserve provider confirmation |
| Household sharing policy | Household members / delegated authority | Explicit consent and revocation |
| Creator attribution/license | Creator and rights-holder evidence | Link to Mycelix attribution where appropriate |

The paradigm shift is to separate **who controls a personal record** from **who can make a claim about a provider catalog or commercial entitlement**.

Mycelix can help users control their own state. It cannot make a third-party service reveal data or grant a playback right.

## 3. Proposed domain objects

Keep these in a future entertainment-specific module rather than extending publication semantics by accident.

- MediaWorkRef: canonical work ID plus external identifiers.
- HouseholdMediaProfile: household-owned references, constraints and sharing defaults.
- WatchlistEntry: work/edition reference, owner, timestamp, priority, notes and visibility.
- ProgressAssertion: position, duration, source class (local, provider-confirmed, user-asserted), timestamp and device.
- ProviderCapabilitySnapshot: provider, market, supported features, source, observed time and expiry.
- AvailabilityObservation: provider, offer, market, observation time, validity and provenance.
- ConsentGrant: subject, recipient, purpose, data classes, scope, expiry, revocation state and receipt.
- RecommendationReceipt: candidate IDs, deterministic feature snapshot, ranking version and explanation references.
- CreatorRightsReference: creator attribution, license/offer terms and evidence pointer.

Avoid one global media profile containing all household members' histories. Use separate personal namespaces with explicit shared projections.

## 4. Identity, privacy, and revocation

Mycelix identity and verifiable credentials may support portable authentication and selective claims, but the system should not require a DID or blockchain to let someone save a title.

Recommended authority model:

1. Local device creates a private watchlist entry.
2. User chooses whether to sync it to a household or personal account.
3. A scoped consent grant defines recipient, purpose and data classes.
4. Synchronization creates an auditable receipt with version and revocation reference.
5. Revocation stops future access and triggers deletion/tombstoning workflows for controlled replicas.
6. A receipt proves that a declared operation occurred; it does not prove the underlying preference is true or that a provider entitlement exists.

Do not publish raw viewing history to a public DHT. If Holochain replication is used, use private/encrypted app data with explicit replication scopes, minimum metadata, key rotation and revocation semantics. A public DHT record must not expose a household's viewing habits.

Do not use a DID signature as proof that a person has an active streaming subscription. Such entitlement must come from the provider or be labeled as user-declared and unverified.

## 5. Integration with existing Mycelix domains

| Existing domain | Appropriate relationship | Boundary |
|---|---|---|
| Identity | User/household identity and scoped credentials | Identity does not prove provider entitlement |
| Personal | Encrypted personal media state, export and recovery | No default household disclosure |
| Attribution | Creator/rights-holder records and license references | Do not infer rights from authorship alone |
| Media publication | Journalism/source provenance and publication links | Not the commercial streaming catalog |
| Media fact-check | Epistemic claims about public content | Not a rating or user-preference authority |
| Media curation | Curated collections and community signals | User taste remains private; no forced public votes |
| Music | Artist-controlled distribution/economic models | Keep artist monetization separate from universal aggregator |
| Governance | Household or community policy where explicitly needed | Never use collective votes to override a member's private data rights |

## 6. Provider and standards interoperability

The system should use existing industry standards where they fit, and publish narrow, versioned adapter profiles rather than inventing a universal protocol prematurely.

Relevant standards and integration precedents:

- **EIDR:** audiovisual work/version identifiers; useful for resolving title and edition identity. https://www.eidr.org/
- **DVB-I:** internet service discovery and programme metadata; includes a model for presenting broadcast and broadband linear services in a coherent receiver UI. https://dvb.org/solutions/service-discovery-metadata/
- **HbbTV 2.0.5:** connected-TV applications, accessibility, DVB-I and voice-assistant integration. https://www.hbbtv.org/resource-library/specifications/
- **ATSC 3.0:** US-oriented IP-based terrestrial TV system, interactive applications, emergency information and personalization. https://www.atsc.org/atsc-documents/type/3-0-standards/
- **MPEG-DASH:** adaptive streaming over HTTP; relevant to first-party or licensed playback pipelines, not a way to access a commercial service. https://www.mpeg.org/standards/MPEG-DASH/
- **Android TV / Google TV:** media actions, Watch Next and media sessions depend on app integration and platform support. https://developer.android.com/training/tv/get-started/google-tv
- **Apple TV app:** participating apps supply metadata/catalog feeds, entitlement status, playback events and deep links. https://developer.apple.com/videos/play/tech-talks/509/

## 7. Open adapter manifest proposal

A future provider adapter manifest should be machine-readable and explicit:

- manifest schema version;
- provider identity and supported markets;
- catalog and availability sources;
- attribution / license / terms URLs;
- capability matrix;
- authentication mode and scopes;
- cache and freshness rules;
- permitted deep-link schemes/domains;
- progress read/write semantics;
- rate limits and error taxonomy;
- known limitations and conformance test identifiers.

Every field that cannot be verified is unknown. A manifest is a claim about an adapter implementation, not a signed claim by the streaming provider unless the provider itself attests it.

## 8. Adversarial and privacy test matrix

Required negative cases before syncing private household state:

- user revokes a household grant while a peer is offline;
- stale replica attempts to restore revoked data;
- one member requests deletion while other members retain their own independent entries;
- provider offer is valid in another country but not the selected market;
- a local progress assertion is incorrectly presented as provider-confirmed;
- an unverified account declaration is incorrectly used as entitlement evidence;
- a creator attribution record is mistaken for a streaming license;
- a provider deep link redirects to an untrusted domain;
- household member A attempts to read member B's private viewing history;
- old encryption keys or revoked credentials continue to authorize a replica.

Target: zero unauthorized reads or writes in the negative-control suite. Any unknown authorization or revocation state must fail closed for disclosure.

## 9. Proposed benchmarks

| Area | Proposed target |
|---|---:|
| Watchlist export/import | 100% semantic preservation over versioned fixtures |
| Conflict handling | Deterministic merge or explicit conflict; zero silent data loss |
| Revocation | No new disclosure after revocation is observed |
| Private profile isolation | Zero cross-member reads in negative tests |
| Provenance completeness | 100% of offer assertions retain source + timestamp + market |
| Unknown-state safety | 100% unknown entitlements remain non-authoritative |
| Sync reliability | p95 ≤ 5 s on connected reference nodes; offline queue correctness tested separately |

These are engineering acceptance targets, not current Mycelix results.

## 10. Implementation order

1. Keep this work at the documentation/contract boundary.
2. Define typed domain objects and consent semantics in a standalone design proposal.
3. Evaluate whether existing Mycelix Personal/Identity primitives are actually reusable; do not assume a crate is production-qualified because it compiles.
4. Build local-only watchlist state in the Luminous Media client first.
5. Add optional encrypted sync after revocation and replica tests are executable.
6. Integrate artist/rights metadata from Mycelix Music only through explicit references.
7. Keep publication, fact-check and civic media functions separate.

**Non-claim:** Mycelix does not control external streaming providers, does not provide universal playback authority, and does not currently establish automatic cross-provider progress synchronization.
