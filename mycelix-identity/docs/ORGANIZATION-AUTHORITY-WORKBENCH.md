# Identity Organization Authority Workbench

## Purpose

The Identity app route /organization-authority is a review surface for the organization-scoped authority contract in PR #7045. It loads the frozen 29-case fixture from contracts/organization_authority_grants_v1.json at compile time and evaluates each case with mycelix-org-authority-core::evaluate_case.

The UI shows the linked organization principal, controller-proof status, membership, actor key and key state, role, scoped grant, delegation and delegator key binding, requested action/resource, payload digest, idempotency key, sequence, source status and prior-receipt context. It reports the reference evaluator's disposition alongside the fixture expectation. Case selection is local and does not make a zome call.

## Critical boundary

This is a **synthetic reference workbench**. The core consumes structured verification statuses; it does not verify signatures, establish legal-entity status, query a live organization registry, or mutate Identity state. The page does not issue grants, change membership, approve a WIL offer, or authorize a Holochain call.

The 29 vectors are marked SYNTHETIC_TEST_ONLY. An “Authorized” result means only that the pure reference evaluator returns the fixture's expected disposition for those synthetic inputs. It is not a production authorization, legal employer verification or permission receipt.

## Architecture: separate decision from enforcement

The intended production seam is:

1. **Evidence adapters** owned by Identity resolve organization control, controller-key status, membership, member signing-key status, grant/delegation revisions and revocations. Cryptographic proof verification must return exact bytes/digest, verification profile, key ID and fingerprint.
2. **Reference policy evaluator** checks normalized source-owned evidence at a declared receipt time. Unknown, stale, conflicting or unavailable evidence remains indeterminate.
3. **Policy Decision Point (PDP)** exposes an interoperable decision interface and structured reason/obligation context.
4. **Policy Enforcement Point (PEP)** is the destination coordinator/integrity boundary. It derives the actual caller from Holochain call provenance/agent identity and independently validates the action before authoring a consequential record.
5. **Authorization receipt** binds organization, actor/key, membership/grant/delegation revisions, action, resource scope, canonical payload digest, decision, policy version, sequence and idempotency key.

The browser is not a PEP and must never be trusted to enforce the decision. PR #7045 supplies a reference contract/core; no organization authority zome or production source-of-truth endpoint is introduced here.

## Current product capabilities

- Fixture selection across 29 frozen synthetic vectors.
- Direct rendering of actual evaluate_case output.
- Explicit expected-versus-actual disposition.
- Organization-controller, membership, membership-key, grant, delegation/delegator-key and replay evidence panels.
- Scope visibility across programme, task scope, qualification route, site and region.
- Source status and evaluation instant.
- Explicit synthetic/non-mutating boundary.

## Standards and industry comparison

The design should integrate rather than compete with established authorization interfaces:

- **OpenID AuthZEN Authorization API 1.0** is a final, transport-agnostic interface between a Policy Enforcement Point and a Policy Decision Point. Mycelix should map its organization/actor/action/resource/context tuple to AuthZEN rather than inventing a new remote PDP protocol. Decision context can carry reasons, obligations, step-up authentication and UI hints.
- **AuthZEN Access Request and Approval Profile (AARP)** is a Working Group Draft for requestable denials whose prerequisites include approval, consent, attestation, risk assessment or additional justification. This is the natural direction for the reference core's Indeterminate cases: preserve a typed missing-prerequisite state, gather the necessary evidence/approval, then re-evaluate while the PDP remains authoritative.
- **Cedar** provides a policy language and schema validation, plus analysis tooling. Its principal/action/resource/context model is a strong comparator for action and scope policy correctness.
- **OPA/Rego** is a general policy engine with declarative evaluation and its own policy-testing framework. It is a useful adapter and differential-testing comparator.
- **Zanzibar-style relationship authorization** is a strong reference for large-scale relationship checks and causal ordering of authorization changes. It is not by itself an organization-control proof or legal-entity verification mechanism.

Mycelix's differentiation should not be “another RBAC engine.” It is the source-owned relationship among organization control, membership, member key status, role, action, resource scope, delegated authority, signer identity, replay identity, sequence and evidence provenance—plus the ability to defer when prerequisite evidence is not yet established.

## Required benchmark programme

All measurements must be run on the same host and dataset for Mycelix, Cedar, OPA/Rego and a Zanzibar-style relationship engine. Report engine-only and end-to-end adapter costs separately.

### Correctness and safety gates

| Measure | Release target |
|---|---:|
| Cross-organization authority escalations accepted | 0 |
| Action or resource-scope widening accepted | 0 |
| Delegation wider/longer than parent grant accepted | 0 |
| Revoked/suspended/expired member key accepted | 0 |
| Revoked/suspended/expired grant/controller key accepted | 0 |
| Unbound delegation signer key accepted | 0 |
| Conflicting grant ID contents resolved as authorized | 0 |
| Same idempotency key with different payload accepted | 0 |
| Stale sequence accepted | 0 |
| Unknown/unavailable/conflicting proof treated as authorized | 0 |
| Caller identity taken from UI/request payload instead of trusted provenance | 0 |

The 21 current cases are a seed fixture, not sufficient coverage for release. Add property-based and mutation testing over organizations, actors, keys, role sets, action subsets, scope dimensions, date boundaries, sequence values, replay records and delegation depth.

### Performance and scaling profile

Run at 1, 10, 100, 1,000 and 10,000 grants per organization; scope cardinality 1–1,000; 0–5 delegation hops; warm and cold caches; and 1, 10, 50 and 100 concurrent evaluators.

Report p50/p95/p99 decision latency, throughput, allocations, memory, policy load/compile time, adapter lookup time, proof-verification time and source-frontier freshness separately. Candidate initial target: local normalized reference evaluation p95 below 5 ms at 1,000 grants, excluding signature verification and remote source reads. This is a proposed target, not an observed result. Do not optimize by caching away revocation/currentness requirements.

### Usability and operations

Measure time to author a least-privilege grant, rate of overbroad grants, comprehension of action/scope/expiry, time to diagnose an indeterminate decision, time to revoke and propagate a revocation, false-denial rate, and accessibility. Test HR/employer administrators, organization stewards, delegated supervisors and destination-domain developers separately.

### Differential and adversarial testing

- Translate equivalent fixture policy cases into Cedar and OPA/Rego.
- Compare permit/deny results for fully observed cases and compare unknown/unavailable handling separately.
- Keep engine-specific errors distinct from authorization denials.
- Fuzz policy and scope permutations; shrink counterexamples and retain them as frozen fixtures.
- Inject stale membership, revoked and unknown member keys, delayed revocation, duplicate grant IDs, controller-key rotation, mismatched delegation signer, request retries and delegatee departure.
- Run race schedules where revocation and a consequential mutation are authored concurrently. Record authored source-chain actions, validation outcomes and per-agent frontiers.
- Verify that the PEP rejects a forged client-side Authorized result and re-checks the actual caller/resource/action.

No comparative benchmark result is published until raw runs, engine versions, policy translations, host profile and seeds are retained.

## Next integration slices

1. Add source-owned organization principal, membership, grant and revocation records only after the Identity authority/control-proof model is reviewed.
2. Implement trusted evidence adapters, including explicit member-key and delegation-signer verification, plus typed prerequisite states.
3. Define an AuthZEN API 1.0 mapping with AARP-style requestable prerequisites; preserve re-evaluation at enforcement time rather than issuing a long-lived token by default.
4. Implement coordinator + integrity zome enforcement, binding actual caller provenance and exact payload digest.
5. Add append-only authorization receipts and idempotent replay checks.
6. Add multi-agent Sweettest for membership/grant revocation, member-key changes, delegation signer mismatch, replay, concurrent sequence and cross-organization attempts.
7. Only then change the workbench from fixture mode to a read-only live evidence view. No browser-side mutation controls should be added as a shortcut.

## Sources

- OpenID Foundation, [Authorization API 1.0 Final](https://openid.net/specs/authorization-api-1_0-final.html).
- OpenID Foundation, [AuthZEN specifications and AARP](https://openid.net/wg/authzen/specifications/).
- Cedar, [policy validation against schema](https://docs.cedarpolicy.com/validation.html).
- Open Policy Agent, [Rego policy language](https://www.openpolicyagent.org/docs/policy-language) and [policy testing](https://www.openpolicyagent.org/docs/policy-testing).
- USENIX, [Zanzibar: Google's Consistent, Global Authorization System](https://www.usenix.org/conference/atc19/presentation/pang).


## OA-27 — signature signer key binding

The 27th frozen vector demonstrates why `signature_status = verified` is not sufficient on its own: the observed signature signer key ID must match the organization-authorized issuer key. The workbench displays both identifiers side by side and shows the core's `Denied` disposition for this synthetic case. The reference core consumes verification observations; it does not perform signature verification itself.


## OA-28 — delegation signature signer binding

OA-28 presents a delegation whose signature status is reported as verified while its `signature_signer_key_id` differs from the named `delegator_key_id`. The reference evaluator must return `InvalidDelegation`. The workbench shows both identifiers so a verified signature cannot be confused with a correctly authorized delegator. The page consumes the reference evaluator; it does not perform cryptographic verification.


## OA-29 — duplicate idempotency receipts

OA-29 contains two prior receipts with the same idempotency key but different effective resource scopes. A replay must inspect the complete receipt set and return `ReplayConflict`; accepting the first matching receipt while ignoring a contradictory later record would make authorization depend on storage/iteration order. The workbench exposes both receipt bindings so the collision is inspectable. The Python differential oracle includes a corresponding duplicate-idempotency-receipt metamorphic control.
