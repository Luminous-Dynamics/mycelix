# LOG-COMMONS-S1 — Symtropy proposal admission reference

**Status:** effects-disabled reference contract and verifier; not a Holochain zome, reservation service, dispatcher, or production integration.

This slice implements the Mycelix S1 boundary in [issue #5044](https://github.com/Luminous-Dynamics/mycelix/issues/5044): receive a versioned Symtropy allocation proposal, independently check its declared static model facts, and retain it as a **non-authoritative proposal**. It does not create a route optimizer and does not mutate stock, transport capacity, charging resources, bookings, money, or vehicles.

Draft implementation PR: [Mycelix #6968](https://github.com/Luminous-Dynamics/mycelix/pull/6968).

## Run the reference tests

```sh
python3 -m unittest discover -s mycelix-workspace/simulations/logistics-commons-s1-admission/tests -v
python3 mycelix-workspace/simulations/logistics-commons-s1-admission/scripts_validate_fixtures.py
```

The verifier uses only the Python standard library; fixture/schema validation uses the pinned development dependency in `requirements-test.txt`. `fixtures/valid_static_proposal.json` is synthetic; tests construct fresh digest-bound copies and apply adversarial mutations.

## Verified claim ceiling

The reference verifier can establish, relative to the exact embedded and externally admitted snapshots:

- unique demand and edge identities;
- one classification per demand: assigned or explicitly unserved;
- candidate-pool membership and declared completeness semantics;
- route continuity and endpoint consistency in the supplied static graph;
- shared **static edge-ID** capacity conservation;
- recomputed route metric aggregates and selected scalar objective;
- matching source, scenario, model-profile, demand-set and candidate-pool digests;
- non-authoritative proposal state.

It cannot establish producer authentication, physical resource identity across aliased graph edges, time-window capacity, live/current physical availability beyond the admitted snapshot window, route-candidate exhaustiveness, global/network optimality, legal authority, reservation, booking, dispatch, physical movement, custody, delivery, or recipient acceptance.

## Source mapping and critical limitations

See [Symtropy batch report mapping](docs/SYMTROPY_BATCH_REPORT_MAPPING_v0.1.md). In particular, the current Symtropy `SharedCapacityBatchReport` does **not** emit an `unserved` field; the S1 envelope's unserved list is a separately declared normalization extension and its reason is not independently proven by this verifier. A direct, unextended mapping of a successful current report has an empty unserved list.

The source Symtropy batch report is exact only over the candidate routes supplied to its selector. Its current static edge model does not yet provide the full time-windowed physical-resource evidence described by Symtropy #1639. This v0.1 adapter therefore accepts **static-edge-only proposals** and states that limit explicitly. It must not project an edge ID into a physical asset or treat an optimizer's capacity table as an owner commitment.

## Owner responsibilities

- Symtropy: route candidate generation and deterministic proposal report.
- Symthaea: model validity, data rights/coverage, uncertainty and transfer evidence.
- Sol-Atlas: read-only spatial projection and conflict visibility.
- Mycelix: identity, scoped authority, federation, lifecycle, commitment and reconciliation.

Producer identity and capability verification remain with Mycelix's existing owners; this reference verifier reports them as `NOT_EVALUATED`.

## Interoperability

This is not a replacement for industry event interchange. Future physical shipment events should map through a reviewed GS1 EPCIS 2.0.1 / CBV 2.0.0 profile, preserving original source payloads and event/record times; it should not turn an optimization proposal into an EPCIS event. Passenger/transit exchanges should use applicable GTFS/GTFS-Realtime and MDS profiles; charger communications/roaming should use OCPP/OCPI adapters where in scope.
