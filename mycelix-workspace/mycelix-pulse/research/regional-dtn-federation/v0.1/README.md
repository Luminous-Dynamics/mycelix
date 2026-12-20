# Regional DTN Offer Federation — LCF companion profile v0.1

**Status:** draft research/conformance profile with a small Python reference validator and synthetic fixtures. This is not a production DTN router, scheduler, booking system, cryptographic verifier, or service provider.

## Why this is a separate, narrow contribution

The Mycelix mainline already has the architecture and owners this work should compose with:

- [#436 — separate physical-route, communication-contact, and evidence-reconciliation graphs](https://github.com/Luminous-Dynamics/mycelix/issues/436) owns graph semantics and the `ContactWindow` concept.
- [#437 — loss-aware adapters for EPCIS/DCSA/ONE Record/UN/CEFACT](https://github.com/Luminous-Dynamics/mycelix/issues/437) owns external semantic profile mapping and loss reporting.
- [#7119 — single-resource owner booking reference state machine](https://github.com/Luminous-Dynamics/mycelix/pull/7119) owns local owner-side Hold/AcceptedBooking semantics, including half-open time capacity and CAS revisions.
- [#5062 — durable outbox/inbox replay](https://github.com/Luminous-Dynamics/mycelix/issues/5062) and [#5091 — delivery interleaving model checks](https://github.com/Luminous-Dynamics/mycelix/issues/5091) own durable message delivery/recovery semantics.
- [#5066 — calibrated common failure-domain models](https://github.com/Luminous-Dynamics/mycelix/issues/5066) owns the evidence path for measured co-failure, not an assumed provider-count score.
- [#6376 — end-to-end Pulse fabric qualification](https://github.com/Luminous-Dynamics/mycelix/issues/6376) owns the cross-layer evidence trace and independent replay programme.

This profile adds the missing *regional service-offer composition contract*: it consumes route/service options produced by local SABR/CGR/IRF or operator-native systems, verifies their bounded claims and composes a candidate across regions without disclosing the operators' internal contact graphs. It then hands each resource reservation to that resource owner. It does not duplicate #436's graph, #7119's booking service, or the transport work.

## Local execution

Python 3.10+ and `jsonschema==4.26.0`:

```bash
python3 -m pip install -r requirements-dev.txt
./run-tests.sh
```

The 60-test suite is deterministic and uses no network access. Run the optional local Pareto microbenchmark with `python3 tools/bench_route_composition.py --counts 3,10,64,256,1024 --repeats 3 --output reports/benchmark-comparison-v0.1.json`. The example has three offers: intra-region service in region A, an explicitly authorized A-to-B passageway, and intra-region service in region B. The booking fixture deliberately returns one held owner resource, one rejected bridge booking, and one missing owner response. The expected aggregate is `UNKNOWN_REQUIRES_RECONCILIATION`.

## Files

- `regional_offer.schema.json` — opaque, versioned regional offer envelope.
- `route_request.schema.json` — fixed candidate route request with explicit time and offer-plan digests.
- `booking_receipt.schema.json` — resource-owner receipt bound to exact transaction, route, offer, resource revision and time basis.
- `tools/regional_federation.py` — structural/evidence-scope validation, fixed-route feasibility, incremental Pareto skyline, and receipt reconciliation.
- `tools/bench_route_composition.py` — same-candidate comparison of exhaustive Pareto ranking vs incremental skyline; synthetic reference microbenchmark only.
- `reports/benchmark-comparison-v0.1.json` — measured local scale sweep.
- `fixtures/` — entirely synthetic three-region route and partial-booking case.
- `benchmark-plan-v0.1.md` — industry baselines and proposed qualification gates.
- `REGIONAL_DTN_FEDERATION_PROFILE_V0_1.md` — full protocol and interoperability boundaries.

Run the optional local microbenchmark with `python3 tools/bench_route_composition.py --counts 3,10,64,256,1024 --repeats 3 --output reports/benchmark-comparison-v0.1.json`.

## Claim boundaries

- Offer evidence and booking receipt signatures are referenced by `signature_ref` but **not cryptographically verified** by this Python validator. A production Mycelix verifier must authenticate the issuer, credential chain, revocation state and exact signed bytes.
- A plan digest binds the disclosed offer metadata. It does not prove the undisclosed route graph, actual contact geometry, capacity, path quality, or execution.
- An operator's `audit_evidence_reference_supplied` label is not independent proof. This implementation always returns `diversity_assurance = UNKNOWN_NOT_ESTABLISHED_BY_ROUTE_OFFER_COMPOSITION`.
- Only `scheduled` offers are admitted by this deterministic feasibility validator. Predicted or opportunistic contacts require an explicit probabilistic/online adapter and cannot silently inherit scheduled-contact guarantees.
- Route eligibility is not capacity booking. Booking receipts are checked for structure and scope; the resource owner remains the authority for local holds.
- `HELD_NOT_ARMED` is not activated, forwarding, or delivery. `UNKNOWN_REQUIRES_RECONCILIATION` and `PARTIAL_HOLD_REQUIRES_RECONCILIATION` must not be converted into rejection or automatic release.
- No ION IRF, CCSDS SABR, BPv7, BPsec, SMURF, SPDF, gNMI, NETCONF, Holochain or physical-radio protocol is implemented here.
- The Pareto microbenchmark compares only two Python implementations on deterministic synthetic candidates. It is not an industry/SOTA/network benchmark. The incremental skyline remains worst-case quadratic when candidates are mutually non-dominated.
