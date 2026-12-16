# LOG-COMMONS-S1 — Symtropy Transport Proposal Admission Profile v0.1

**Status:** draft, effects-disabled.  
**Parent:** Mycelix #5044 / LOG-COMMONS-S1.  
**Sources inspected:** Symtropy `symtropy-transport-optimization` batch allocator/verifier, PR #1638 and stacked oracle work PR #1662; Mycelix Logistics Commons S0 PR #4902.  
**Claim ceiling:** static edge-model feasibility within declared supplied candidate pools only.

## 1. Purpose and boundary

This profile admits a deterministic Symtropy allocation report as a **proposal**. It is an adapter and independent reference-verification boundary, not an optimizer, authority provider, reservation system, booking API, dispatch service, or event ledger.

The profile MUST NOT:
- create, hold, commit, release, or consume any real resource;
- issue a booking, carrier commitment, dispatch instruction, shipment, custody handoff, delivery assertion, or payment effect;
- infer producer identity/authority from a repository string or commit hash;
- infer physical resource identity from graph edge IDs;
- infer route-candidate completeness or global/network optimality from a producer label;
- infer that a signed/hash-bound report is physically true.

## 2. Source model and v0.1 limitations

Symtropy's current `SharedCapacityBatchReport` carries one selected route per indivisible demand, a selected scalar objective, total metrics, per-edge capacity use, candidate-pool completeness metadata, optimality scope and search-step count. The current batch selector searches exactly over the route candidates supplied by its caller. Its `ExactOverCallerAssertedSearchDomains` scope echoes caller assertions; it is not an independent proof of search-domain exhaustiveness.

The source model currently uses **static capacity keyed by edge ID**. It does not yet represent time-windowed physical resource aliases, owner-issued capacity evidence, leases or bookings. Symtropy #1639 defines that next-stage model: canonical physical-resource identity, operation intervals, typed capacity semantics, shared alias accounting, evidence freshness and explicit unserved demand.

Therefore profile v0.1:
- verifies static edge-ID capacity only;
- preserves unserved demand explicitly;
- preserves the producer's per-demand candidate-completeness assertions;
- never calls a static edge ID a physical asset;
- never reports a booking or dispatch state;
- returns unsupported/indeterminate rather than guessing when a consumer asks for physical/time-window guarantees.

## 3. Canonical envelope

The JSON Schema in `schemas/symtropy-transport-proposal-v0.1.schema.json` defines the envelope. The canonical hash profile used here is intentionally narrow:

- UTF-8 JSON, no BOM;
- object keys are ASCII and lexicographically sorted;
- no insignificant whitespace;
- floating-point values are prohibited; quantities, metrics and timestamps are non-negative integers;
- arrays whose order is semantically canonical are sorted as specified by the schema;
- duplicate JSON object keys are rejected before validation.

The profile-specific serializer is not advertised as a general RFC 8785/JCS implementation. Hashes bind bytes/structures only. Issuer authentication, authorization, key currentness, and source truth remain separate Mycelix owner checks.

## 4. Required source bindings

The proposal binds:

1. producer repository, exact 40-character commit and crate;
2. model/profile identifier, version and SHA-256;
3. scenario manifest identifier and SHA-256;
4. source network snapshot identifier, revision, observation/validity interval and SHA-256;
5. exact demand-set SHA-256;
6. exact candidate-pool input SHA-256 and producer-reported search-step count;
7. currency and one declared scalar optimization objective;
8. per-demand candidate route pools and their completeness labels;
9. assignments and explicit unserved demand;
10. the exact static edge table used by the independent verifier;
11. producer-reported total metrics and edge-capacity ledger;
12. fixed `PROPOSAL_ONLY` state and fixed claim ceiling.

The verifier also receives expected network, demand, candidate-pool, scenario and model-profile digests from a separately admitted context. Candidate-pool bytes are separately bound because Symtropy’s report echoes completeness metadata but the adapter must retain the exact caller-supplied route candidates used to generate the report. The envelope carries the candidate pools as input provenance, not as a new optimizer output. A self-consistent digest supplied only by the producer is not enough to establish that the source was admitted.

## 5. Independent verification

The reference verifier recomputes, without calling Symtropy production code:

- snapshot, scenario, demand-set, candidate-pool and model-profile digest equality;
- freshness against the admitted snapshot and verifier time;
- unique, sorted demand/edge/pool/assignment identities;
- exactly one of assigned or unserved for every demand;
- selected route membership in that demand's supplied candidate pool;
- route continuity and origin/destination match;
- edge capacity-unit compatibility with demand quantity units;
- shared edge-ID use across all assignments;
- each edge's static capacity limit;
- distance and elapsed-time sums;
- quantity-scaled operator/user/external cost, energy, GHG and declared risk-proxy sums;
- selected scalar objective value;
- exact equality of producer-reported and independently reconstructed capacity-use tables;
- consistency of optimality scope with per-demand candidate-completeness declarations;
- non-authoritative proposal state and claim ceiling.

The proposal validity window MUST not extend beyond the source snapshot validity window. The verifier exposes both `verify_proposal` for already-parsed values and `verify_proposal_json` for duplicate-key-safe strict parsing.

The verifier does not authenticate the producer commit or model profile. It records `producer_authentication=NOT_EVALUATED_BY_THIS_REFERENCE_VERIFIER`; Mycelix's existing identity/capability owners must resolve this before any further trust decision.

## 6. Dispositions

- `ACCEPTED_NONAUTHORITATIVE_PROPOSAL`: the report is internally consistent within the static edge model and exact admitted inputs. It is still only a proposal.
- `INDETERMINATE`: required admitted snapshot/model/scenario is stale, missing or mismatched; no positive qualification is emitted.
- `UNSUPPORTED`: schema, objective, quantity unit or requested guarantee is outside this profile.
- `REJECTED`: malformed, contradictory, over-capacity, forged, omitted, replayed or over-claimed input.

No disposition from this profile is a resource reservation or operational authorization.

## 7. Adversarial corpus

The test suite includes positive control and mutations for:
- duplicate JSON keys;
- stale/mismatched network snapshot;
- expired source validity;
- model-profile and scenario mismatch;
- duplicate/omitted demand;
- double classification of assigned/unserved demand;
- route not present in supplied candidates;
- disconnected route and endpoint mismatch;
- edge over-capacity;
- mismatched capacity unit;
- forged aggregate metric or objective value;
- forged/missing capacity ledger use;
- candidate completeness/optimality scope promotion;
- proposal state promoted to dispatch authority;
- explicit unserved demand preservation.

## 8. Next-stage prerequisites

A later physical-resource/time-window profile must wait for Symtropy #1639 and must independently verify:
- exact canonical physical-resource IDs and graph-edge alias mappings;
- typed capacity dimension/unit and time basis;
- half-open operation intervals and overlap accounting;
- owner-issued capacity evidence, source revision, freshness, supersession and conflicts;
- no double counting across aliases or incompatible capacity scopes;
- candidate-pool completeness limits and explicit search-budget exhaustion.

Any operational reservation remains a separate Mycelix owner-authoritative compare-and-consume/lease and effect-receipt workflow, not a side effect of proposal admission.

## 9. Interoperability

The proposal envelope is not a substitute for transport event standards. For physical shipment visibility, use a reviewed GS1 EPCIS 2.0.1 / CBV 2.0.0 adapter, preserving source-native event time, record time, event identity, unknown fields and provenance. For public transport use applicable GTFS/GTFS-Realtime and MDS profiles; for charging use OCPP/OCPI adapters when those resources enter scope. Successful schema conversion is not proof of a physical event or owner authority.
