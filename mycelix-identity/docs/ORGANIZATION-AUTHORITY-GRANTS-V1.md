# IDENTITY-ORG-AUTH-001 — Organization-scoped membership and delegated action grants v1

**Owner:** Mycelix Identity.  
**Tracking:** [#7042](https://github.com/Luminous-Dynamics/mycelix/issues/7042).  
**Consumers:** [Craft WIL contract #7032 / PR #7033](https://github.com/Luminous-Dynamics/mycelix/pull/7033), [Craft Holochain adapter #7043](https://github.com/Luminous-Dynamics/mycelix/issues/7043).  
**Status:** proposed reference contract and synthetic vectors; no organization registry or live authorization endpoint is claimed.

## 1. The missing primitive

A human DID answers which actor/key signed a statement. It does not, by itself, establish which organization that actor represents or which actions they may perform for it.

A source audit of Identity main found:

- DID Registry binds a DID document to the committing agent's DID and controller key. The inspected model is individual-controlled; it is not an organization principal.
- Verifiable Credential issuance derives the issuer DID from the current agent key. Its `issuer_type: ["Organization"]` field is metadata, not proof of organization control or the agent's authority to bind that organization.
- The revocation coordinator authorizes revoke/suspend by comparing the caller's personal DID with the credential issuer DID.
- No canonical organization membership + per-organization role + delegated action + resource-scope contract was found in the inspected Identity tree.

These are source-level findings for the inspected paths, not claims about every branch or deployment.

Mycelix DeSci has a useful signed receipt-time pattern that binds an action to an actor key, organization, roles, policy, payload digest and registry revision. It is a domain-specific resolver, not a generic employer authorization service. The general model must bind **organization, actor, role, actions, scope and validity in one relation**. Separate sets of organizations and roles risk accidental cross-products.

## 2. Paradigm shift: identity attributes → verifiable organizational authority

The authorization question is not merely “is this credential signed?” It is:

- which organization controls this principal;
- which actor is a current member of that exact organization;
- which role was granted to the actor within that organization;
- which actions the role permits;
- which programmes, task scopes, qualification routes, sites and regions are allowed;
- whether the key, membership, grant and delegation remain active at receipt time;
- whether this exact payload has already been accepted.

A valid cryptographic signature proves a key signed bytes. It does not prove legal employer status, real worksite safety, adequate funding or truthful capacity. Those require separate evidence owners.

## 3. Proposed records

### 3.1 OrganizationPrincipalV1

A stable ecosystem organization identifier with an explicit control policy. It is not an automatic declaration that a legal business or employer has been verified.

Minimum claims:
- organization ID and namespace;
- non-authoritative display metadata;
- control-policy ID and revision;
- controller key references, key-status evidence, proof reference, thresholds and validity intervals;
- bootstrap evidence reference, issuer and trust basis;
- active / suspended / revoked / disputed state and append-only history.

Genesis/bootstrap must be explicit and independently reviewed. A person cannot create an authoritative organization simply by setting a VC type label.

### 3.2 OrganizationMembershipV1

Membership is a relation, not a global role attribute:
- membership ID;
- exact organization ID;
- actor DID and authorized signing-key ID;
- current actor signing-key status (active / expired / revoked / unknown), independently resolved from Identity key state;
- role ID within that organization;
- active / suspended / revoked / unknown status;
- validity interval;
- evidence status, issuer and source revision.

A membership in Organization A must not imply membership in Organization B. A role in one organization must not be joined with membership in another.

### 3.3 OrganizationAuthorityGrantV1

A grant binds:
- grant ID and revision;
- exact organization principal;
- exact membership ID, actor DID and key ID;
- role ID within that organization;
- explicit action set (e.g. `wil.offer.create`, `wil.offer.amend`, `wil.capacity.commit`, `wil.offer.suspend`, `wil.offer.revoke`);
- explicit resource scope: programme IDs, task/occupation scopes, qualification routes, site IDs and regions;
- validity interval and active / suspended / revoked / superseded state;
- organization-control proof, explicit issuer signing-key ID, explicit grant-signature signer key ID, control-policy ID/revision, signature status and issuer-key validity/revocation; the verified grant signer key must equal the issuer key authorized by the current organization control snapshot;
- monotonic organization sequence, policy revision and source digest.

An empty scope must not silently mean “all”. Use an explicit `all_in_organization` mode or enumerate the allowed scope. Default to least privilege.

### 3.4 DelegatedAuthorityGrantV1

A delegation binds parent grant, delegator DID **and key ID**, delegatee, same organization, actions, resource scope, validity interval, status and proof. The verifier must return the actual `signature_signer_key_id`; the evaluator requires it to equal `delegator_key_id`, which must in turn equal the parent grant actor key. A generic `signature_status: verified` is insufficient without signer identity/key binding.

A delegation must not:
- add actions absent from the parent;
- broaden programme/task/qualification/site/region scope;
- outlive the parent;
- change the organization;
- survive parent suspension/revocation;
- grant sub-delegation unless the parent explicitly allows it.

Delegated actions also require a separate current membership record for the delegatee in the same organization. A delegation does not create membership or confer a role by itself.

### 3.5 OrganizationAuthorizationReceiptV1

Every consequential mutation should produce an append-only receipt binding:
- organization, actor DID/key and the membership/grant/delegation revisions used;
- exact action and resource scope;
- canonical payload digest, offer revision and/or commitment ID;
- complete replay binding across organization, actor DID, actor key, action, all resource-scope dimensions, digest and idempotency key;
- authorized / denied / indeterminate / idempotent replay / conflict decision and reason;
- policy ID/version and source-currentness snapshot;
- effective time, server-observed receipt time and monotonic organization sequence;
- idempotency key and previous receipt digest;
- receipt signature or verifiable issuer reference.

The receipt proves which policy and authority snapshot evaluated the submitted bytes. It does not prove real-world employer capacity or safety.

## 4. Verification and conservative outcomes

Cryptographic verification and canonicalization are adapter responsibilities, not behaviors of this host-independent policy crate. Identity must verify the exact canonical grant/delegation bytes and return the actual `signature_signer_key_id`, current key status and signature result. These are trusted verifier outputs, not request fields or self-attested booleans. The policy evaluator checks the signer-to-authority binding and current policy snapshot. The adapter must compute the payload digest using a pinned canonicalization profile and bind it to the exact action and resource payload; this crate does not hash arbitrary caller-provided payload bytes.

At receipt time:
1. Validate canonical payload, schema, digest and action/resource binding.
2. Resolve organization principal and its current control-policy revision.
3. Verify actor key validity and signature.
4. Verify membership in the exact organization and active state.
5. Verify the role/action relation and every requested scope dimension.
6. Verify delegation parentage, action/scope/time non-broadening, and parent status.
7. Verify grant/key/credential expiry, revocation, suspension and source currentness.
8. Enforce idempotency: a repeat is idempotent only when key, digest, organization, actor DID, actor key, action and complete resource scope match; any mismatch is a conflict.
9. Enforce a monotonic organization sequence and append the authorization receipt.

Keep distinct outcomes:
- `authorized`;
- `denied` for known policy violations;
- `expired`, `revoked`, `suspended`, `scope_mismatch`, `invalid_delegation`;
- `idempotent_replay`;
- `replay_conflict`, `sequence_conflict`;
- `indeterminate` when the source, revocation state, control proof or currentness is missing, stale, unavailable or conflicting.

Unknown never becomes “active”, “not revoked” or an automatic denial/zero. Consequential mutation requires an explicit current authorization result. A cached snapshot needs a declared freshness policy and cannot be presented as receipt-time truth.

## 5. Standards status checked 17 December 2026

- W3C Verifiable Credentials Data Model 2.0 is the stable Recommendation baseline.
- VC Data Model 2.1 remains a Working Draft (latest publication 13 December 2026).
- Recognized Entities 1.0 is a Working Draft (9 December 2026) describing recognition of persons/organizations for ecosystem actions. It is a promising interoperability vocabulary, not a complete organization-membership/delegation policy.
- Verifiable Credential Data Integrity 1.1 was an Editor's Draft on 16 December 2026.

Use the Recommendation for stable baseline semantics; track drafts as non-normative design inputs only.

References:
- https://www.w3.org/TR/vc-data-model/
- https://www.w3.org/standards/history/vc-data-model-2.1/
- https://www.w3.org/TR/2026/WD-vc-recognized-entities-1.0-20261209/
- https://w3c.github.io/vc-data-integrity/

## 6. Frozen synthetic adversarial corpus

`contracts/organization_authority_grants_v1.json` contains 28 cases:
1. active controller/member with exact scoped offer-create authority;
2. actor belongs to Organization A but submits for Organization B;
3. offer-create role attempts capacity-commit action;
4. grant expired before receipt time;
5. signing key revoked;
6. grant suspended;
7. requested task scope outside grant;
8. requested site outside grant;
9. delegation broadens actions, scope or validity beyond parent;
10. same idempotency key + same digest (idempotent);
11. same idempotency key + altered digest (conflict);
12. non-monotonic organization sequence;
13. Organization issuer label without control proof (indeterminate);
14. authority/revocation source unavailable (indeterminate);
15. revoked membership while old grant remains present;
16. duplicate grant ID with conflicting contents (indeterminate);
17. narrower, membership-backed delegation that stays within its parent (authorized);
18. revoked delegatee signing key despite active membership and grant (revoked);
19. unknown delegatee signing-key state (indeterminate);
20. delegation signature under a key not bound to the parent grant (invalid delegation);
21. unknown direct-member key state despite an active grant-key snapshot (indeterminate);
22. grant issuer key differs from current organization control key (denied);
23. grant issuer proof cites a superseded control-policy revision (denied);
24. grant issuer-key status is unknown (indeterminate);
25. prior receipt has the same idempotency key and digest but a different actor signing key (replay conflict);
26. prior receipt has the same idempotency key and digest but a different effective resource scope (replay conflict);
27. grant signature is marked verified but names a signer key different from the organization-authorized issuer key (denied);
28. delegation signature is marked verified but names a signer key different from the parent-authorized delegator key (invalid delegation).

All identities and values are synthetic.

## 7. Benchmarks and acceptance targets

- 0 unauthorized actions admitted in the frozen negative corpus.
- 0 cross-organization, cross-role or cross-action escalation.
- 0 out-of-scope or expired grants accepted.
- 0 revoked/suspended keys, memberships or parent grants treated as active.
- 0 replayed state mutations under concurrent identical requests.
- 100% correct replay/idempotency decision on frozen vectors.
- 100% exact organization / actor / role / action / scope / revision traceability in receipts.
- 100% deterministic replay for identical canonical inputs and state.
- 100% agreement with an independent tiny-vector oracle.
- Report p50/p95 verification and receipt latency on named hardware; do not set a target before a reproducible baseline.
- No reputation, wealth, founder rank or token balance in authority decisions.

Do not benchmark only signature verification throughput. Measure authorization correctness, revocation freshness, delegation depth, source outage behavior, replay resistance and cross-organization isolation.

## 8. Owner boundaries and consumers

- **Identity:** organization principal/control policy, membership, scoped grants, key validity, VC verification and revocation.
- **Craft:** employer offer/commitment/agreement state; asks Identity to verify exact action/scope at receipt time.
- **Finance:** payment settlement and journal effects only.
- **Praxis / competent authorities:** learner records/progress and qualification decisions.
- **DeSci:** scientific credential/governance authority; reuse generic receipt patterns only after a genuinely domain-neutral extraction.
- **Sol Atlas:** read-only minimized aggregates; no authority to create or change an employer offer.

## 9. Reference evaluator and verification

A standalone Rust reference core is under `crates/org-authority-core`. It consumes verifier outputs rather than authenticating signatures itself, and evaluates direct versus delegated authority, scope containment, membership, expiry, revocation, replay and sequence semantics. The 28-case fixture is included in its unit tests. A separate standard-library-only Python oracle independently reimplements the decision relation and cross-checks all 28 expected dispositions plus ten metamorphic controls; it does not import the Rust evaluator and uses the fixture's expected field only for comparison after computing each decision. The dedicated GitHub Actions workflow runs Draft 2020-12 schema validation, the Python differential oracle, Rust formatting and frozen Rust tests. The new Python oracle has not yet been run on the GitHub runner at the time of this update.

## 10. Claim ceiling

This is a proposed reference contract and synthetic corpus. It does not establish that an organization registry or employer-authority service already exists, that legal business status has been validated, or that any WIL offer is real. Production authorization requires a reviewed bootstrap policy, cryptographic proof verification, revocation/currentness semantics, exact-head zome tests, adversarial replay tests and privacy review.

## Leptos organization authority workbench

The Identity Leptos app exposes `/organization-authority`, a read-only inspector of the 28-case synthetic fixture and `mycelix-org-authority-core::evaluate_case` reference evaluator. It shows organization control, membership/member-key status, grant scope and signer-key binding, delegation/delegator-key binding, request envelope and complete prior-receipt replay context.

The workbench is not an enforcement point. It does not verify signatures, query a live organization registry, issue grants, change membership or authorize a WIL mutation. Consequential authorization remains the responsibility of the destination coordinator/integrity boundary, which must validate actual caller provenance and current source-owned evidence.

OA-27 and OA-28 specifically distinguish a cryptographically verified signature from an authorized signer: the grant signature signer must bind to the organization-authorized issuer key; the delegation signer must bind to the named delegator key. The UI displays both sides of each comparison.
