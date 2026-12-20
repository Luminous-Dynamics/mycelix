# Regional DTN Service-Offer Federation Profile v0.1

**Date:** 2026-12-20  
**Status:** research/conformance proposal; reference validator and synthetic tests exist.  
**Target integration:** Mycelix Pulse / Transport architecture, without adding a competing route planner or resource booking service.

## 1. Executive decision

Do not build another contact-graph router.

Use the operator's local **CCSDS Schedule-Aware Bundle Routing (SABR), CGR, ION Inter-Regional Forwarding (IRF), or native scheduler** to generate a constrained service offer. Federation composes offers across regional boundaries, checks evidence/scope/time/capacity feasibility, and asks each resource owner to book its own resource. The actual data plane remains the operator's DTN implementation.

The architectural contribution is a **federation contract above routing**:

1. each operator exports a small privacy-preserving service offer instead of its internal contact graph;
2. passageway/bridge offers carry a separate membership-epoch authorization;
3. a federation can evaluate a route's time, serialization, uncertainty, volume and cost vector;
4. resource booking is delegated to the resource owner and recorded as owner receipts;
5. partial or ambiguous owner outcomes remain held/unknown until reconciled;
6. custody, bundle delivery to an application agent, application processing and external effect remain distinct evidence claims.

This is a composition and qualification hypothesis, not a claim that the individual mechanisms are new.

## 2. Standards and industry baseline

| Standard/implementation | Existing responsibility | LCF/Mycelix role |
|---|---|---|
| **CCSDS 734.3-B-1 SABR** | Scheduled-contact route computation over a time-varying contact plan, with transmission timing/volume and OWLT considerations | Consume its local route/service result; do not replace the scheduler |
| **ION CGR** | Local contact-graph route computation in the ION stack | Use as a pinned local route source |
| **ION-DTN IRF PR #111** | Proposes flat peer-region inter-regional forwarding, passageway nodes, multi-region membership and loop-trace handling | Integrate above its forwarding boundary; test membership/bridge/route quality gaps |
| **CCSDS 902.9-B-1 SMURF** | November 2026 Blue Book defining request formats for communication planning, reports, data entities, service packages and submissions | Map provider-facing service requests to SMURF request types; do not invent another request API |
| **CCSDS 902.4-B-1 SPDF** | September 2026 Blue Book for expressing provider service packages and resource allocation/configuration information | Map accepted owner service packages into regional-offer/booking receipts where semantics align |
| **CCSDS 734.6-O-1** | June 2026 Orange Book experimental custody-transfer and compressed status-reporting work | Reuse as relevant; experimental status is not a finalized Recommended Standard |
| **BPv7 custody-transfer I-D -01** | November 26, 2026 working draft for custody extension block and compressed custody signal | Treat custody as hop-by-hop retention/re-forward responsibility, not delivery |
| **Mycelix #7119** | Single-resource owner booking reference: local capacity Hold/AcceptedBooking, half-open windows, CAS and idempotency | Call the owner booking service; do not reproduce its capacity ledger |
| **Mycelix #436/#437/#5062/#5066/#6376** | Contact graph semantics, semantic adapters, durable delivery, correlation calibration, full-fabric qualification | Compose these owners and feed their independent evidence into this profile |

### ION IRF status snapshot

ION-DTN PR [#111](https://github.com/nasa-jpl/ION-DTN/pull/111) was still open on December 20, 2026, targeting `integration` from `irf-port`. Its description says it reworks a hierarchical region tree into a flat peer-region mesh and adds passageway routing. It lists unresolved issues: cross-region membership changes need out-of-band re-briefing, a non-bridge relay may decline silently, and no path-cost metric is defined. The PR head observed in this review is `3393019454273f0ac49dd18fa89baffbb5fbb0b4`; GitHub returned no combined status entries and no workflow runs for that head. The PR's description-level `tests/irf` result must not be treated as a GitHub CI pass.

### CCSDS service management mapping

SMURF is a *request-format* standard. Its five categories provide a natural adapter surface:

- Communication Planning Request: seek/refresh provider communication planning information.
- Report Request: request provider-side reports used as source evidence, not independent proof by themselves.
- Data Entity Request: request referenced service-management data entities.
- Service Package Request: request a provider's scheduled service package.
- Submission Request: submit the relevant service-management request/package.

SPDF describes the provider's service package and associated resource allocation/configuration information. LCF's regional offer can reference the relevant SMURF request and SPDF package IDs/digests; it must not reinterpret an accepted provider service package as application delivery, physical path independence, or a global cross-provider atomic reservation.

## 3. The regional-offer contract

Each offer is signed/attested by its operator and contains:

- an opaque offer ID, operator ID, source/destination region IDs and opaque ingress/egress boundary IDs;
- `segment_kind = regional_transit | passageway`;
- a pinned local scheduling profile, implementation revision, plan revision, generation/expiry, explicit time scale, clock error bound and plan commitment digest;
- service window, schedule class, data rate, maximum byte volume, fixed transit component and separate transit/OWLT uncertainty;
- resource owner, resource ID, resource revision, unit and booking profile;
- bridge membership epoch and separate bridge authorization evidence for passageways;
- a failure-domain evidence reference whose assurance remains unknown until an independent appraisal process verifies it;
- a vector of price, energy, metadata exposure and relay burden, never collapsed into a scalar confidence/cost score;
- evidence ID, issuer, evidence/scope digests, observation/expiry, signature reference and verifier profile.

The private local contact graph is not carried in the offer. The plan digest binds the provider's declared plan revision and offer content, but it does not prove the hidden graph's accuracy or physical execution.

### Exact-time semantics

- Contact/service plan timestamps use an explicitly declared `TAI`, `UTC`, `GPS`, or `DTN_EPOCH` time scale in integer nanoseconds.
- Evidence envelope times use Unix seconds.
- Mixing time scales is rejected. Conversion requires a separately qualified time-conversion adapter and uncertainty bound; this v0.1 validator deliberately does not convert.
- A `scheduled` contact is handled by the deterministic feasibility path. `predicted` and `opportunistic` contacts require a probabilistic/online adapter and cannot silently use scheduled-contact guarantees.
- Payload serialization is `ceil(payload_bytes * 8 * 1e9 / data_rate_bps)`. A route is rejected if transmission plus clock margin does not fit any selected service window.
- Fixed transit and uncertainty are added separately. Do not hide payload serialization inside an undocumented average latency.

### Bridge authorization

A passageway is not merely another region hop. It is an explicit operator decision bound to:

- exact offer ID and operator;
- source/destination region pair and boundary IDs;
- membership epoch;
- authorization ID;
- validity interval and evidence issuer.

A stale or mismatched bridge authorization rejects the offer. This profile does not automatically propagate membership changes or configure IRF. It provides a versioned control-plane record for those existing forwarding operations.

## 4. Composition algorithm and claim ceiling

The v0.1 reference evaluator:

1. validates the JSON Schema and exact evidence/plan/offer digest bindings;
2. rejects expired/future evidence, stale plans, unsupported schedule classes and inconsistent time scales;
3. checks region and opaque-boundary continuity;
4. checks each payload's byte volume and serialization time against its conservative service window;
5. adds fixed transit, timing uncertainty and OWLT uncertainty;
6. rejects routes missing their deadline;
7. outputs a cost vector and a stable candidate digest;
8. returns `ELIGIBLE_FOR_OWNER_BOOKING`, never `ACTIVE` or `DELIVERED`.

For multiple candidates, the policy retains the **Pareto frontier** over arrival, uncertainty, monetary cost, energy, bytes forwarded, metadata exposure and relay burden. Hard feasibility is evaluated first. No candidate can trade away a safety, authorization or deadline failure for a lower price or a higher weighted score. Cross-currency comparisons require a separately qualified FX snapshot; v0.1 rejects them.

Every route returns `diversity_assurance = UNKNOWN_NOT_ESTABLISHED_BY_ROUTE_OFFER_COMPOSITION`. Separate ASNs, operators, region IDs, boundaries or plan digests do not establish physical path independence.

## 5. Resource booking and partial outcomes

Route composition is not booking. After a candidate is selected, the coordinator calls each resource owner's booking API. In Mycelix this should reuse the owner-side resource booking contract in #7119 (or the finalized successor), rather than creating a second capacity ledger.

Receipts bind transaction ID, route ID, offer ID/digest, owner ID, resource ID/revision, time scale, hold-valid-until and state. The local evaluator distinguishes:

- `AWAITING_OWNER_BOOKING` — no owner receipts yet;
- `HELD_NOT_ARMED` — all owner holds are present, but no activation is authorized;
- `PARTIAL_HOLD_REQUIRES_RECONCILIATION` — some holds coexist with rejections;
- `UNKNOWN_REQUIRES_RECONCILIATION` — an owner response is missing or unknown while other holds may exist;
- `BOOKING_REJECTED`, `BOOKING_EXPIRED`, or mixed rejection/expiry where appropriate.

An ambiguous timeout is not a rejection. A held resource must not be auto-released merely because the federation coordinator lost an acknowledgement. The owner-side service is authoritative; recovery uses exact transaction/operation IDs and read-only reconciliation. Any compensation is a new, scoped owner action with its own receipt. `HELD_NOT_ARMED` does not imply configuration applied, ingress opened, forwarding observed or delivery.

## 6. BPv7 custody and completion ladder

Keep four concepts separately typed:

1. custody accepted by the next custodian (hop-by-hop retention/re-forward responsibility);
2. bundle delivered to the destination BP application agent;
3. destination application processed or rejected the operation;
4. independently verified external effect (a separate domain-specific evidence claim).

The November 2026 BPv7 custody draft explicitly says custody transfer does not guarantee end-to-end reliability. RFC 9171's application-agent delivery status is not a claim that the application processed the payload. Physical cargo custody belongs to a separate logistics semantic namespace (see #437).

## 7. Privacy and threat model

The offer reveals only service-level data needed for composition. The operator's internal node list, contact edges and full routing table remain private. Opaque boundary IDs and commitments reduce direct graph disclosure, but timing, capacity, price, revisions and repeated offer patterns may still reveal topology or behavior. The profile therefore makes no anonymity claim and calls for metadata-inference tests against relay, provider, federation coordinator, DHT participant and external network observer vantage points.

Threat cases include stale plan replay, forged issuer, altered commitment, wrong bridge epoch, bridge withdrawal, owner response loss after a durable hold, duplicate booking receipts, coordinator restart, expiry races, mixed time scales, clock skew, price/currency mismatch, correlated physical failures and maliciously optimistic route offers. Signature verification and revocation are performed by the production evidence adapter, not the Python structural validator.

## 8. Benchmark plan

See `benchmark-plan-v0.1.md`. Compare against pinned SABR/CGR/ION IRF and each operator's native booking/admission system. Do not claim LCF beats SABR as a route optimizer; the v0.1 code is a *fixed-offer feasibility composer*. The value hypothesis is reduced integration friction and false claims at the federation boundary, plus better multi-objective route selection and explicit reconciliation of partial bookings.

## 9. What this increment actually executes

The local Python reference validator and synthetic fixture cover offer/schema/evidence/bridge/time/serialization/route continuity/Pareto/owner receipt semantics. The synthetic case intentionally ends at partial booking requiring reconciliation. It does not connect to an owner booking service, ION, SABR, SMURF, SPDF, BPv7 or a router. The full 58-test suite exercises malformed, stale, replayed, scope-mismatched, over-volume and partial-booking cases.

The next integration step is an adapter against the exact Mycelix #7119 owner booking contract and an ION IRF/SABR lab trace, not another stand-alone resource ledger or forwarder.
