# Identity Organization Authority Workbench

## Purpose

The Identity app route /organization-authority is a review surface for the organization-scoped authority contract in PR #7045. It loads the frozen 30-case fixture from contracts/organization_authority_grants_v1.json at compile time and evaluates each case with mycelix-org-authority-core::evaluate_case.

The UI shows the linked organization principal, controller-proof status, membership, actor key and key state, role, scoped grant, delegation and delegator key binding, requested action/resource, payload digest, idempotency key, sequence, source status and prior-receipt context. It reports the reference evaluator's disposition alongside the fixture expectation. Its aggregate census separately reports actual authorized, blocked, indeterminate and idempotent-replay outcomes, plus whole-fixture expectation mismatches. An idempotent replay returns a durable prior result and must never repeat the consequential effect. Case selection is local and does not make a zome call.

## Critical boundary

This is a **synthetic reference workbench**. The core consumes structured verification statuses; it does not verify signatures, establish legal-entity status, query a live organization registry, or mutate Identity state. The page does not issue grants, change membership, approve a WIL offer, or authorize a Holochain call.

The 30 vectors are marked SYNTHETIC_TEST_ONLY. An “Authorized” result means only that the pure reference evaluator returns the fixture's expected disposition for those synthetic inputs. It is not a production authorization, legal employer verification or permission receipt.

**Fixture/schema discipline:** the case schema remains closed-world (`additionalProperties: false`) and is aligned with the Rust `AuthorityCase` type's `deny_unknown_fields`. Do not add descriptive or presentation-only properties to fixture records. Put narrative explanations in these docs; when a new semantic field is required, update the Rust type, Draft 2020-12 schema, fixture, strict validator and independent oracle together.

**Lockfile/CI discipline:** the UI PR is stacked on Identity PR #7045 and must test against the same parent Rust core and `mycelix-identity/Cargo.lock`. The parent lockfile had a stale local-package ordering and a source-less `sovereign-profile 0.1.2` record; the parent branch now pins the registry source/checksum and restores Cargo's package ordering. Keep `cargo test --locked`; do not work around lock drift by removing the flag.

## Architecture: separate decision from enforcement

The intended production seam is:

1. **Evidence adapters** owned by Identity resolve organization control, controller-key status, membership, member signing-key status, grant/delegation revisions and revocations. Cryptographic proof verification must return exact bytes/digest, verification profile, key ID and fingerprint.
2. **Reference policy evaluator** checks normalized source-owned evidence at a declared receipt time. Unknown, stale, conflicting or unavailable evidence remains indeterminate.
3. **Policy Decision Point (PDP)** exposes an interoperable decision interface and structured reason/obligation context.
4. **Policy Enforcement Point (PEP)** is the destination coordinator/integrity boundary. It derives the actual caller from Holochain call provenance/agent identity and independently validates the action before authoring a consequential record.
5. **Authorization receipt** binds organization, actor/key, membership/grant/delegation revisions, action, resource scope, canonical payload digest, decision, policy version, sequence and idempotency key.

The browser is not a PEP and must never be trusted to enforce the decision. PR #7045 supplies a reference contract/core; no organization authority zome or production source-of-truth endpoint is introduced here.

## Current product capabilities

- Fixture selection across 30 frozen synthetic vectors.
- Direct rendering of actual evaluate_case output.
- Explicit expected-versus-actual disposition.
- Organization-controller, membership, membership-key, grant, delegation/delegator-key and replay evidence panels.
- Side-by-side current organization authority epoch and issuer-proof epoch, with an explicit match/mismatch indicator and OA-30 remediation.
- Scope visibility across programme, task scope, qualification route, site and region.
- Source status and evaluation instant.
- Explicit synthetic/non-mutating boundary.

## Standards and industry comparison

The design should integrate rather than compete with established authorization interfaces:

- **OpenID AuthZEN Authorization API 1.0** is a final, transport-agnostic interface between a Policy Enforcement Point and a Policy Decision Point. Mycelix should map its organization/actor/action/resource/context tuple to AuthZEN rather than inventing a new remote PDP protocol. Decision context can carry reasons, obligations, step-up authentication and UI hints.
- **AuthZEN Access Request and Approval Profile (ARAP)** is a Working Group Draft for requestable denials whose prerequisites include approval, consent, attestation, risk assessment or additional justification. Use ARAP only for explicitly requestable denials where an approval or other defined prerequisite can resolve the denial. The reference core's Indeterminate evidence states remain indeterminate by default: resolve unavailable, stale, unknown or conflicting source evidence, then re-evaluate; do not convert missing evidence into an access request.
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

Report p50/p95/p99 decision latency, throughput, allocations, memory, policy load/compile time, adapter lookup time, proof-verification time and source-frontier freshness separately. Candidate stretch target: warm, in-memory normalized reference evaluation p95 ≤1 ms and p99 ≤5 ms at 1,000 grants, excluding signature verification and remote source reads. This is a proposed target, not an observed result. OPA's performance guidance cites an approximately 1 ms authorization budget as an example use case and documents a near-constant-time linear Rego fragment; this is an engineering comparator, not a universal observed industry result. Do not optimize by caching away revocation/currentness requirements.

### Protocol conformance versus policy/effect qualification

The OpenID Foundation's current AuthZEN 1.0 conformance suite is an important interoperability baseline, but its own documentation says the production test set is early-stage. The published certification fixture checks a small fixed set of decision values; for other requests, it checks response structure/status rather than the implementer's arbitrary policy logic. Therefore:
- run AuthZEN conformance to test PDP transport, request/response shape, batch behavior and advertised profile support;
- separately run the frozen organization-authority corpus and the independent policy oracle;
- separately run PEP-bypass, revocation-race, commit-time evidence and independent-effect tests.

An AuthZEN conformance pass must never be reported as proof that the organization policy is correct or that a destination mutation is safe.

### Relationship-store consistency baseline

Include SpiceDB as a concrete Zanzibar-inspired relationship-authorization comparator. Its API exposes `minimize_latency`, `at_least_as_fresh` using ZedTokens, `at_exact_snapshot` and `fully_consistent` choices. Its documentation notes that `minimize_latency` can expose a stale-cache/New Enemy window, whereas `at_least_as_fresh` reads from at least the causal point represented by the token. These are documented product semantics, not Mycelix measurements.

Run the same membership/grant/revocation/commit schedules against:
1. latency-optimized cached checks;
2. at-least-as-fresh checks using the write/revocation token;
3. fully consistent checks;
4. Mycelix's proposed authority-epoch + commit-time revalidation.

Record p50/p95/p99 latency, stale-allow incidence, revocation-to-enforcement delay, read/write frontiers, timeout/retry behavior and duplicate effects. For a consequential mutation, the desired invariant is not merely “the authorization database eventually converged”; it is “the participant did not commit using authority older than the required revocation/evidence frontier.”

Sources:
- OpenID Foundation, [AuthZEN 1.0 conformance testing](https://openid.net/certification/authzen_testing/).
- AuthZEN, [Authorization API 1.0 certification scenario](https://openid.github.io/authzen/authorization-api-1_0-certification-scenario.html).
- Authzed, [SpiceDB consistency modes](https://authzed.com/docs/spicedb/concepts/consistency).
- OPA, [policy performance guidance](https://www.openpolicyagent.org/docs/policy-performance).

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
3. Define an AuthZEN API 1.0 mapping with ARAP-style requestable prerequisites; preserve re-evaluation at enforcement time rather than issuing a long-lived token by default.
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


## Requestable denials versus indeterminate evidence (AuthZEN ARAP)

The OpenID AuthZEN Authorization API 1.0 Final (11 January 2026) defines the PDP/PEP evaluation interface and retains a boolean authorization decision. The AuthZEN Access Request and Approval Profile (ARAP) Draft 1 (16 December 2026) adds a requestable-denial handoff. ARAP is a Working Group Draft, not a final standard.

The distinction is critical for Mycelix:

- **Missing authority** may be requestable when policy says a new grant/approval can resolve the denial. The PDP returns decision=false with an explicit context.access_request signal, expiry and denial-binding material (evaluation_id resolved server-side or an integrity-protected binding_token). A PEP MUST NOT infer requestability from a denial alone.
- **Missing information** is not, by default, a request for authority. If the caller can supply attributes/context it already holds, supply them and re-evaluate. If upstream evidence is unknown or stale, resolve the source proof/frontier. If the source is unavailable, defer/retry under explicit availability policy. If two signed records conflict, preserve the conflict and route it to the correct evidence-resolution/adjudication process.
- **Indeterminate is not requestable by default.** The current Identity reference core returns an internal Indeterminate disposition for unknown evidence, unavailable sources and conflicting records. The fixture has no AuthZEN context.access_request field, and the browser has no Access Request Service. Do not map these cases to requestable denials just to display an approval button.
- **Approval is not permission.** Under ARAP's base reevaluate completion mode, an approved task result is carried back by the PEP as context.approval in a new AuthZEN evaluation. The PDP rechecks current policy/state and remains authoritative. Only a fresh allow decision may be enforced.
- **Binding is non-negotiable.** Bind the original and re-evaluation to subject, resource, action and authorization-relevant context. Check approval expiry, revocation/cancellation/supersession, exact scope, approver eligibility, separation of duties and task-handle authorization. Unknown task status is not approval.

The local workbench now displays a per-case remediation classification. For the fixture's Indeterminate cases:
- OA-14: unavailable authority source → keep the operation uncommitted; retry/re-evaluate after source recovery.
- OA-16: conflicting grant-ID content → resolve the conflicting evidence; do not let an approver choose which signed record is authoritative.
- OA-13, OA-19, OA-21 and OA-24: missing organization-control/member/issuer-key evidence → resolve or verify the evidence and re-evaluate; do not request additional authority by default.
- OA-30: stale issuer-control authority epoch → deny the proof binding and obtain a current source-owned control snapshot; do not rewrite the epoch at the UI or silently retry with a caller-supplied value.

For the other denied outcomes, the fixture contains no requestable-denial signal. A future PDP adapter may mark a particular denied operation requestable only when policy and an Access Request Service are configured, and it must supply the required expiry/binding. The UI intentionally provides no submit, approve, task polling, or mutation action because none of those services exists in this PR.

### AuthZEN/ARAP workflow contract

1. PEP sends an AuthZEN Access Evaluation for the actual subject, resource, action and authorization-relevant context.
2. PDP either returns an ordinary denial, or an explicitly requestable denial with context.access_request, expiry and binding.
3. PEP authenticates to the Access Request Service and submits the request bound to that denial; service authorizes the PEP for that exact subject/resource/action.
4. Service returns an opaque task handle. Pending status can be polled or delivered by callback. Denied, expired, cancelled, failed and unknown statuses are never treated as approval.
5. An approved task returns an Approval Result, not an access grant.
6. PEP performs a new AuthZEN evaluation with the bound approval; PDP checks current approval status/scope and current policy/state.
7. PEP enforces only a fresh allow decision. If the grant has not yet propagated, re-evaluation may remain denied; a new request or retry follows the PDP's explicit reason/next-action policy.

ARAP deliberately does not define the approval workflow engine or approver-facing inbox. It standardizes the handoff from PEP to the Access Request Service. Mycelix should keep approval workflow and community governance local while adopting the interoperable handoff.

### Additional ARAP benchmark gates

| Failure mode | Target |
|---|---:|
| Indeterminate evidence mapped to a requestable denial | 0 |
| Denial treated as requestable without explicit context.access_request | 0 |
| Requestable denial missing expiry or binding | 0 |
| Access request not bound to subject/resource/action/context | 0 |
| Approval result enforced without new PDP evaluation | 0 |
| Expired, revoked, cancelled or superseded approval accepted | 0 |
| Approval scope widened at re-evaluation | 0 |
| Unknown task status treated as approved | 0 |
| Unauthorized PEP can submit/read/cancel another task | 0 |
| Self-approval or separation-of-duties violation accepted | 0 |

Measure time-to-resolution and false-denial separately from decision latency. Never lower an evidence requirement to improve approval completion metrics.

### Sources

- OpenID Foundation, [Authorization API 1.0 Final](https://openid.net/specs/authorization-api-1_0-final.html), published 11 January 2026.
- OpenID AuthZEN, [Access Request and Approval Profile — Draft 1](https://openid.github.io/authzen/authzen-access-request-approval-profile-1_0.html), published 16 December 2026.


## OA-30 — stale authority epoch binding

OA-30 presents an otherwise verified issuer-control proof whose `authority_epoch` is 7 while the current organization control snapshot is at epoch 8. The reference evaluator returns `Denied`. The workbench displays both epoch values and an explicit stale/mismatch indicator, then advises obtaining a fresh source-owned control proof. The UI must not synthesize, increment or rewrite authority epochs. The evaluator only checks equality; trusted Identity source issuance and destination-side commit fencing remain separate responsibilities.

This vector is synthetic and does not demonstrate monotonic epoch generation, cryptographic proof verification or atomic participant enforcement.
