# Civic Inventory and Allocation Qualification Benchmarks v0

**Status:** proposed / unmeasured; hard-gate contract  
**Date:** 2026-12-16  
**Related:** RFC v0, PR #6936, issue #6929

## 1. Qualification rule

Safety invariants are non-compensatory. A single hard-gate failure blocks qualification for that protocol version. Do not hide a stock-conservation failure inside a composite score or trade it against latency.

## 2. Hard gates

| Invariant | Acceptance criterion |
|---|---:|
| Provider lot stock conservation | 0 unexplained quantity imbalance |
| Provider available stock | never below 0 |
| Active reservations | never exceed on-hand stock |
| Aggregate request allocations | never exceed requested quantity |
| Authority scope | 0 unauthorized hold, commit, release or physical event |
| Receipt binding | 0 hold receipt reused across grants |
| Idempotency | 0 duplicate logical effects on exact retry |
| Intent collision | 0 changed intent accepted under existing key |
| Uncertain outcomes | 0 timeout/partition silently converted to success or release |
| Physical returns | 0 stock restored without evidenced return |
| Evidence chain | 0 tampering accepted |
| Request authorship | 0 requester-author substitution |
| Beneficiary redress | 0 provider self-adjudication of its own contested claim |
| Need status | 0 shipment/receipt automatically interpreted as need resolved |
| Portability | 0 silent loss of dispute, residual obligation or authority provenance |

## 3. Required adversarial families

- INV-CAS: two or more writers use the same lot revision; exactly one stale writer may commit.
- INV-LIFE: partial dispatch, partial receipt, return, loss, count adjustment and reservation release conserve all quantity buckets.
- REQ-CAS: multiple providers compete for one request; aggregate allocation remains bounded.
- HOLD-REPLAY: duplicate and changed-intent hold receipts are handled deterministically.
- XAUTH-AMB: crash, response loss and partition at every provider-hold, request-grant and provider-commit boundary; unknown outcomes remain reserved until reconciled.
- AUTH-REV: issuer, organization, delegation, policy version or revocation changes between offer and commit.
- DHT: local transaction result, authored evidence and independent peer visibility are recorded separately.
- EVID: dispatch, receipt, provider assertion, beneficiary dispute, independent determination and resolution remain distinct.
- EXPORT: round-trip partial state, residual need, authority provenance and dispute history across adapters.

The companion reference package defines 19 proposed scenarios and has 37 new inventory-ledger unit tests. Those are in-memory reference results, not a Holochain or production qualification.

## 4. Competitive baselines

Compare the same pinned scenario corpus against:
1. naive read-then-write control (unsafe negative control);
2. each pilot provider's current warehouse/inventory system and configuration;
3. relational transaction baseline (conditional update, unique idempotency, event append in one transaction; include PostgreSQL concurrency semantics);
4. standards-only integration (GS1 EPCIS/CBV for physical visibility events, plus the relevant FHIR/HSDS workflow exchange);
5. CivOS overlay with provider lot CAS, request allocation CAS and append-only cross-party evidence;
6. Holochain adapter, only after implementation and exact pinned two-conductor/multi-agent execution;
7. optional Google Spanner transaction-semantics reference and Zanzibar authorization-consistency reference. These are semantic/SOTA comparators, not price- or workload-equivalent product comparisons.

Operational comparators should include OpenBoxes where warehouse/inventory fit is relevant and the UN Logistics Cluster's LogIE where humanitarian logistics information exchange is relevant. CivOS should integrate mature systems rather than claim their inventory, logistics, directory or case-management functions as novel.

## 5. Measure

Record p50/p95/p99 for reserve, allocate, commit, dispatch and receipt; throughput per authority shard; stale-version conflicts; retry count; false availability; provisional hold duration; stock lock-up/spoilage cost; ambiguous commit count; reconciliation time; revocation propagation; DHT publish-to-peer visibility latency separately from local transaction latency; evidence reconstruction time; provider staff minutes; beneficiary effort; time-to-service; and semantic export/import loss.

Set numeric SLOs only after a provider baseline is measured under a declared workload and infrastructure. A fast run that breaks a hard gate is disqualified. A safe protocol that causes unacceptable delay or staff burden must be redesigned rather than declared successful by safety alone.

## 6. Current competitive landscape (evidence boundaries)

- OpenBoxes documents inventory, shipment, purchase-order and lot/expiry workflows for resource-scarce settings. It is an operational warehouse comparator, not a direct CivOS equivalent.
- UN Logistics Cluster LogIE supports humanitarian logistics information exchange and map-based operational coordination. It is an interoperability/coordination comparator.
- GS1 EPCIS/CBV 2.0.1 is an event-sharing standard for supply-chain visibility. Map physical shipping, receiving, return and loss where semantics fit; do not export a mere availability query as physical movement.
- Google Zanzibar (USENIX ATC 2019) is a high-end relationship-authorization and consistency reference. Its reported production scale and latency are not comparable to an in-memory CivOS model.
- Google Spanner is a strong external-consistency/serializable-transaction semantic reference. Holochain DHT convergence and countersigning must not be represented as equivalent stock-transaction semantics.
- NIST SP 800-162 and SP 800-205 provide ABAC and attribute-lifecycle baselines. NIST IR 8611 (2026) explores database-embedded fine-grained access control. CivOS should reuse mature authorization and database enforcement rather than reinvent them.

## 7. Primary sources

- Holochain validation: https://developer.holochain.org/concepts/7_validation/
- Holochain countersigning: https://developer.holochain.org/concepts/10_countersigning/
- GS1 EPCIS archive: https://ref.gs1.org/standards/epcis/archive
- OpenBoxes: https://www.openboxes.org/about/index.html
- Logistics Cluster LogIE: https://logcluster.org/en/what-we-do/emergency-response/logie?language=en
- Zanzibar: https://research.google/pubs/zanzibar-googles-consistent-global-authorization-system/
- Spanner external consistency: https://docs.cloud.google.com/spanner/docs/true-time-external-consistency
- NIST ABAC: https://csrc.nist.gov/pubs/sp/800/162/upd2/final
- NIST attribute considerations: https://csrc.nist.gov/pubs/sp/800/205/final
- NIST IR 8611: https://csrc.nist.gov/pubs/ir/8611/final
