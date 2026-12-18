# LISE provider effect qualification matrix v0.1

**Status:** benchmark and adapter-evidence contract, 18 December 2026. This is not a production provider adapter, payment processor, universal receipt, or certification. It specifies what must be measured and documented before an adapter can claim idempotency, fencing, recovery, or outcome assurance.

## Why this is a separate qualification layer

A locally unique operation ID, a provider idempotency key, a provider acknowledgement and an independently observed outcome are different things.

A provider may offer a useful idempotency API while still having a bounded retention period or a regional uniqueness boundary. An application may reserve budgets correctly within one process without providing cross-host uniqueness. A payment adapter may return a transaction hash without independently verifying settlement or the beneficiary's credited balance.

LISE therefore qualifies each provider along independent dimensions. No single "idempotent=true" flag is sufficient.

## Required provider capability declaration

Every adapter submission must include an immutable, version-pinned provider capability declaration. Every property is one of:

- **DOCUMENTED** — explicitly stated by provider documentation for the cited version/account/region.
- **TESTED** — verified by controlled fault injection against the exact provider deployment and API version.
- **UNSUPPORTED** — provider or deployment explicitly does not offer the capability.
- **UNKNOWN** — not documented, not tested, or evidence scope does not cover it.

Unknown is not a synonym for unsupported, but neither can be promoted to a safety guarantee. For high-impact mutation, a missing required guarantee causes HOLD/UNSUPPORTED rather than an optimistic permit.

### A. Idempotency contract

| Dimension | Required declaration | Qualification question |
|---|---|---|
| Key syntax | Charset, max length, case sensitivity, canonical format | Can stable Mycelix operation identity map injectively into the key format? |
| Uniqueness scope | Account, merchant, tenant, endpoint, region, resource, or other scope | Can two credentials, endpoints or regions use the same key and still create two effects? |
| Retention | Minimum/maximum retention, start event, expiry behavior | What happens if retry occurs after the retention window? |
| Payload binding | Whether changed request parameters under same key conflict | Does changed payer, payee, amount, currency, target or purpose return conflict? |
| Concurrent duplicate | Behavior while original request is in flight | Is second request blocked, returned as same result, or treated as transient? |
| Response correlation | Returned idempotency key or equivalent provider operation reference | Can caller prove the response corresponds to the intended key? |
| Query/reconciliation | Lookup by provider operation ID, key, merchant reference or stable reference | Can UNKNOWN be resolved without submitting another mutation? |
| Region/failover | Shared or isolated deduplication store across regions and disaster recovery | Does regional failover preserve the same deduplication contract? |
| State-store outage | Explicit transient/no-effect signal vs ambiguous provider state | Is mutation held when the idempotency store is unavailable? |

**Normative Mycelix rule:** never replace an expired/unknown provider key with a new key for the same logical operation. Reconcile through a provider query or an explicitly qualified independent process. If reconciliation is unavailable, preserve UNKNOWN and block conflicting mutation.

### B. Budget reservation is a separate capability

Do not infer a shared budget guarantee from idempotency support, or infer provider duplicate suppression from a local budget reservation. The machine-readable declaration therefore records a separate budget-reservation group:

| Dimension | Required declaration | Qualification question |
|---|---|---|
| Reservation atomicity | Atomic check-and-debit semantics or explicit single-writer allocation | Can two concurrent child agents both read the same remaining amount and overspend? |
| Amount representation | Integer minor units, fixed-point scale or other exact representation | Are all operations exact and currency/unit tagged? |
| Concurrency scope | Process, host, account, region or globally coordinated ledger | Which competing requests are serialized together? |
| Cross-process sharing | Shared ledger or disjoint allocation guarantees | Can independent workers/runs each spend a full local copy of the same allowance? |
| Unknown-outcome hold | Whether a reservation remains occupied while payment is indeterminate | Can another request spend the same funds while the first payment is unknown? |
| Cancellation/compensation | Separate release/refund/reversal semantics | Is a released reservation safe because no effect occurred, or is a compensating effect needed? |

Circle Agent Spend Lab is especially instructive here: the README documents concurrent local budget reservations in integer micro-USDC and holding the reservation after an uncertain payment, but also says the state, budget and replay protection live in one process and separate runs do not share an allowance. These are useful runtime controls, not a cross-host global budget guarantee. A provider idempotency key does not fix that local budget scope; a distributed budget ledger does not automatically provide provider idempotency.

### C. Fencing and authority contract

| Dimension | Required declaration | Qualification question |
|---|---|---|
| Generation support | Resource/provider-side monotonic generation or equivalent | Does the actual effect endpoint enforce it, not just a gateway? |
| Activation | Request, durable apply, acknowledgement and query semantics | Can activation succeed while acknowledgement is lost? |
| Persistence domain | Storage failure domain for high-water register | Does it survive host failover, snapshot restore and disaster recovery? |
| Route coverage | All mutation APIs, regions, protocols and direct paths | Can an unprotected route create the same effect? |
| Old leader behavior | Semantics for stale epochs/leases after failover | Does local lease validity matter after the provider advances? |
| Recovery | Read-only reconciliation and activation re-acknowledgement | Can read-only state be queried while mutation is paused? |

If a provider does not support provider-side fencing, the adapter must document the alternative protection and residual risk. A Mycelix-side epoch alone does not prove the external resource will reject a stale actor.

### D. Outcome, partial-effect and observation contract

| Dimension | Required declaration | Qualification question |
|---|---|---|
| Provider outcome states | Applied, not applied, pending, partial, unknown, conflict | Does the provider distinguish failure-before-effect from response loss after effect? |
| Read-after-write | Consistency/visibility delay and authoritative query | How long until operation status is reliable? |
| Webhooks/events | Delivery, signature, replay, ordering and retention | Can duplicate, delayed or dropped events be detected? |
| Atomicity boundary | Which sub-effects commit together | Can debit succeed while credit/fee route fails? |
| Cancellation | Whether cancellation is pre-effect, post-effect, or compensating | Is cancellation a new separately authorized operation? |
| External finality | Provider's stated status vs settlement/network finality | Is "accepted" distinct from "settled/final"? |
| Independent observation | Source identity, shared dependencies, completeness and cutoff | Does evidence independently establish the external outcome? |

Provider reports remain **ProviderReportedOnly** until #6140's evidence-kind, source-independence and coverage obligations are met. A transaction hash, provider receipt or successful HTTP response is not by itself independent observation.

## Published comparator profiles

These entries are research evidence profiles, not live tested adapters. Each fact must be rechecked against the exact provider documentation and deployment before operational use.

### Adyen API idempotency

Official documentation states:

- Idempotency is supported for POST requests; a key is sent in the idempotency-key header, with a maximum length of 64 characters.
- The provider returns the first response for a duplicate processed request; callers can check the returned idempotency-key header.
- Keys are stored at company-account level and are valid for 7–14 days after first submission.
- Simultaneous requests to multiple regional endpoints do not share duplicate detection across regions.
- A transient-error: true response is a safe retry signal for the same key after backoff; absent/false is not.
- An in-flight duplicate may return 409 or 422 with error 704.
- If the idempotency state store is unavailable, Adyen documents 503/error 703 and a transient-error signal.

Source: https://docs.adyen.com/development-resources/api-idempotency

**LISE interpretation:** Adyen's documented idempotency is useful and stronger than a blind client-side retry, but the 7–14 day retention and cross-region uniqueness boundary must be represented. For a high-impact operation, a Mycelix adapter must not switch to a non-idempotent request when the idempotency store is unavailable merely because the provider documentation lists that as an option. It should hold, reconcile and escalate. If two regions can receive the same logical operation simultaneously, the system must use a single qualified region or an upstream globally unique owner boundary, and test the route/failover design.

This is a documentation-based profile. No live Adyen endpoint, merchant account or transaction was tested.

### Circle Agent Spend Lab

The public Apache-2.0 Circle Agent Spend Lab is a useful runtime-payment comparator. Its README describes employee and agent signatures, local company assignment checks, policy-controlled sellers/models/price caps/session budget, human provider choice, USDC/x402 payment through a Circle Agent Wallet, and decision records with links to on-chain receipts. It rechecks authority after quotes, after approval and immediately before payment. Concurrent requests reserve integer micro-USDC budget; uncertain payment holds the reservation and blocks later purchases.

Its own documented limitations are equally important:

- It is a research prototype, not production-ready without modification.
- State, budget and replay protection live in one process; separate runs do not share an allowance.
- Signing keys and trust files are local and administrator-modifiable.
- Wallet ownership is not cryptographically bound to the agent.
- Local JSONL journals are append-only but not tamper-evident or protected.
- The payment adapter reports settlement; the harness does not independently verify it.
- It explicitly says that a successful payment does not prove the purchased answer is correct.

Sources:
- Repository and README: https://github.com/circlefin/circle-agent-spend-lab
- The sample records 137 tests passing, 9/9 company-agent walkthrough and 11/11 offline cases in its 11 November 2026 verification snapshot; these are project-reported test results, not independent certification.

**LISE interpretation:** Circle demonstrates valuable runtime spend reservations, staged reauthorization and UNKNOWN holds. It is not evidence of global/shared budgets across hosts or independent settlement observation. The right Mycelix comparison is Circle alone versus Circle-style runtime controls composed with #6189 owner admission, #6193 distributed uniqueness and #6140 independent evidence qualification—not a claim that Mycelix has already implemented a better wallet or payment adapter.

## Qualification scenarios to add to provider-specific adapters

The following scenarios should be instantiated for each provider only when the provider API exposes the relevant contract:

- **P01 Key expiry:** exact retry inside and outside documented retention; outside retention must reconcile before any new mutation.
- **P02 Cross-region duplicate:** simultaneous same key to two regions; establish whether the provider deduplicates globally or not.
- **P03 Changed payload:** same key with changed amount/recipient/target; require conflict, not a second effect.
- **P04 Concurrent in-flight retry:** duplicate arrives while first request is pending; distinguish same-result, transient-safe retry and UNKNOWN.
- **P05 Store unavailable:** idempotency store returns unavailable; no fallback to unkeyed mutation.
- **P06 Lost response after apply:** provider applied operation but caller timed out; query original identity, do not mint a new one.
- **P07 Webhook replay/order:** duplicate, delayed, reordered and missing signed webhooks; preserve source and event identity.
- **P08 Partial financial path:** debit, fee and recipient credit are separately tracked; partial state is explicit and compensating actions are new effects.
- **P09 Provider backup rollback:** provider's generation/idempotency state restored from an older snapshot; adapter must reject mutation or expose an explicit provider failure.
- **P10 Direct-route bypass:** bypass ingress gateway and invoke the resource/provider route directly; resource-side enforcement must still apply.
- **P11 Read-only during pause:** query operation and provider state while mutation admission is paused.
- **P12 Authority expiry after quote/approval:** policy decision is reevaluated and owner authority is rechecked immediately before owner admission.

These provider-specific cases complement H49-H59 (provider fencing), H60-H79 (delegation/session), H80-H92 (cross-host quorum/failover), H93-H101 (AuthZEN PEP/effect boundary) and payment-specific #5750 histories. They should not be pooled into one denominator unless the exact capability under test is shared.

## Required adapter output: capability declaration and evidence

Each provider adapter must publish:

1. Provider product/API version, endpoint region, account scope and adapter build digest.
2. A per-dimension status (DOCUMENTED, TESTED, UNSUPPORTED, UNKNOWN), never a single aggregate "supports exactly once" flag.
3. Document references with retrieval date and tested deployment evidence digests.
4. Key retention, scope, conflict, lookup and failover rules.
5. Route inventory and evidence that every mutation path reaches the relevant owner/provider checks.
6. Explicit unknown/partial/finality/independent-observation distinctions.
7. A list of assumptions and residual failure modes.
8. Frozen provider-specific histories, independent expected-outcome oracle and exact test denominators.

## Owners and next steps

- #5750 owns stable cross-hApp payment operation identity and payment-specific recovery. The provider key must be derived from—not replace—the stable logical operation identity.
- #6189 owns one-shot resource/effect admission.
- #6193 owns cross-host consistency, histories and model checking.
- #6140 owns evidence provenance, observation independence and completeness.
- #6069 owns bitemporal reconstruction and contestability.
- #6822/DJCC composes the exact existing records but must not become a second effect store or provider verifier.

**Proposed claim ladder:** documented capability → deterministic fake-provider test → provider sandbox fault injection → multi-region/failover test → independently reconciled production-like evidence → operational review. No stage may inherit the claims of a later stage.
