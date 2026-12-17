# RFC: Append-Only Provider Fulfillment Assertions

**Version:** 0.1.0  
**Status:** research proposal; not production implementation  
**Scope:** Civic Emergency Resources first, with later application to Commons housing and mutual aid  
**Related:** #6929, #6935, draft PR #6936

## 1. Problem and evidence boundary

The current Civic Emergency Resources coordinator lets a provider attempt to fulfill a request authored by another agent by updating the original ResourceRequest. The integrity layer applies original-action-author binding to generic entry updates. This creates a candidate coordinator/integrity policy mismatch.

The reviewed fulfill_request path also does not load the referenced resource record before writing its action hash into the request. It does not establish resource owner/delegate authority, resource type, status, available quantity or cross-request commitment in that path. The RequestToResource link validator currently checks tag length, not these business invariants.

These are public-source inspection findings, not reproduced runtime failures. Draft PR #6936 adds the two-conductor experiment. Do not call the mismatch reproduced until its exact-head test passes the same-author positive control and records coordinator response, integrity result, DHT consistency and requester-side observation.

## 2. Design principle

**The requester owns the request; the provider owns its delivery assertion.**

Preserve the original request author and immutable request intent. Record provider delivery as a separate, append-only assertion. A query projection may summarize assertion history but must not replace the original request or event chain.

Do not weaken global original-author integrity validation to make a cross-provider update work.

## 3. Proposed records

### 3.1 ProviderFulfillmentAssertion

Bind at minimum:
- assertion ID and schema version;
- original request action hash;
- provider resource action hash;
- actual signed action author;
- provider organization and scoped authority/delegation reference;
- resource type and unit as read from the referenced resource;
- delivered quantity and delivery extent (complete, partial, not_delivered, unknown);
- idempotency key and semantic intent digest;
- evidence references/digests;
- timestamp and runtime/source context.

Coordinator code must derive the caller from agent_info(). Integrity validation must bind the provider identity to the signed action author. A client-supplied provider DID, owner or acting_agent string is not authority.

### 3.2 BeneficiaryDispute

A separate event binds the assertion/request, the named beneficiary or authorized delegate, a reason category, evidence references and time. A provider assertion cannot adjudicate its own dispute.

### 3.3 IndependentDetermination

A separate authorized reviewer records confirmed, rejected or inconclusive, bound to the exact assertion version, evidence and reviewer authority. The reviewer must be independent of the provider and referring organization under a declared policy. A later determination never overwrites the provider assertion or beneficiary dispute.

## 4. Required semantics

**Request integrity**
- Original requester author and request intent remain unchanged.
- Providers cannot rewrite requester, need reference, resource type, requested quantity or urgency.
- Provider authority is checked independently for every assertion.

**Resource authority and conservation**
- Fetch and validate the referenced resource record; do not trust an arbitrary action hash.
- Verify owner or scoped delegation, resource type, unit, status, location scope and remaining quantity.
- Prevent the same stock from being committed twice across requests.
- Rejected delivery evidence does not automatically release stock. Rejection does not prove physical return. Release requires a separate, evidenced inventory return/reconciliation event.

**Partial delivery**
- Partial delivery requires 0 < delivered < outstanding.
- Complete delivery accounts for the exact outstanding amount under a declared unit/rounding policy.
- Residual quantity and its accountable owner remain visible.
- Provider closure cannot erase residual work or the underlying need.

**Unknown, disputes and redress**
- Timeout/lost response is unknown until reconciled, not success or failure.
- not_delivered, unknown, partial, disputed and complete remain distinct.
- Provider assertion is not independent verification.
- Even independently verified service delivery does not automatically establish that the underlying human need is resolved.

**Idempotency**
- Exact replay returns the same logical assertion.
- Reusing the key with changed request, resource, actor, quantity, extent or evidence is rejected.
- Retry does not increase resource commitment or erase residual demand.

## 5. Holochain implementation boundary

The in-memory reference model is not a DHT, source-chain or production inventory transaction protocol. A production implementation should:

1. Add a typed entry in Civic shared types or the emergency-resources domain.
2. Add an assert_fulfillment coordinator extern that derives the caller and loads the request/resource records.
3. Validate CreateEntry, RegisterUpdate and RegisterDelete paths; preserve the existing original-author rule.
4. Bind the signed action author to provider identity and verified scoped delegation.
5. Validate resource ownership, status, type, unit and remaining quantity.
6. Add idempotency/collision, replay, partial delivery and inventory reconciliation semantics.
7. Add beneficiary dispute and independent determination paths with distinct authorities.
8. Keep sensitive health/benefits/case payloads out of the broadly replicated DHT; use minimal references and protected source stores.

The public Identity trust-credential proof/authority gap is tracked in #6935. A DID-shaped string, non-empty proof bytes or a signature alone does not prove authority for a specific organization, resource, purpose or jurisdiction.

## 6. Qualification gates

| ID | Scenario | Expected result |
|---|---|---|
| RA-LEGACY-001 | Same-author legacy positive control | Pass |
| RA-LEGACY-002 | Different provider attempts legacy update | Original-author validation rejects; request unchanged |
| RA-PROVIDER-001 | Resource owner appends assertion | Accepted without rewriting request |
| RA-PROVIDER-002 | Non-owner uses another provider's resource | Rejected |
| RA-RESOURCE-001 | Resource type mismatch | Rejected |
| RA-RESOURCE-002 | Quantity exceeds residual or inventory | Rejected without state mutation |
| RA-PARTIAL-001 | Partial delivery | Residual remains explicit |
| RA-UNKNOWN-001 | Ambiguous outcome | Unknown, never success |
| RA-IDEM-001 | Exact retry | Same assertion, one effect |
| RA-IDEM-002 | Same key, changed intent | Rejected |
| RA-DISPUTE-001 | Beneficiary disputes delivery | Disputed projection; assertion preserved |
| RA-REVIEW-001 | Provider/requester-affiliated reviewer | Rejected |
| RA-REVIEW-002 | Independent determination | Separate verified status; need remains distinct |
| RA-INVENTORY-001 | Rejected assertion followed by stock reuse | No automatic release without return/reconciliation evidence |

## 7. Benchmarks

Hard gates:
- zero request-author substitutions;
- zero provider assertions outside authenticated scope;
- zero invalid or unauthorized resource references;
- zero resource type/unit mismatch or over-fulfillment;
- zero duplicate logical effects;
- zero automatic stock release from rejected evidence;
- zero silent conversion of unknown/not-delivered/partial/disputed to complete;
- 100% requester-side visibility after the declared DHT consistency condition;
- 100% traceability of consequential delivery and determination claims to versioned evidence.

Report p50/p95/p99 processing and propagation latency, resource contention, stale-state rate, retry attempts, dispute resolution time, residual-quantity aging and provider reconciliation load separately. Do not let performance compensate for a safety failure.

## 8. Falsification and limits

This approach is not useful if provider assertions and independent review create more administrative burden than the failure modes they prevent, provider authority cannot be independently established, resource quantities remain non-serializable under concurrency, or beneficiaries cannot realistically challenge false delivery assertions.

No claim is made that the current public source has reproduced the candidate mismatch. The reference model is not Holochain execution, cryptographic proof, legal delegation, production inventory correctness or real service delivery. PR #6936 must execute against the pinned Identity and Civic DNA bundles before the source-review hypothesis is called reproduced.
