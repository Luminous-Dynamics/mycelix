# AgeWell owner-authoritative availability permits v0.1

**Status:** draft implementation; integration tests authored but not yet executed.  
**Date:** 17 December 2026  
**Related:** [AgeWell architecture](https://github.com/Luminous-Dynamics/mycelix-health/pull/382) · [stale-availability hardening](https://github.com/Luminous-Dynamics/mycelix/pull/7020) · [assistive-technology lifecycle issue](https://github.com/Luminous-Dynamics/mycelix/issues/6996)

## Scope

This slice adds a capability-controlled, owner-cell API for issuing a short-lived record attesting that a resource's current Commons listing state is available.

It does **not** yet implement the full product-instance repair/recall hold ledger. It checks the existing \`SharedResource.currently_available\` flag and writes an owner-authored permit to the product owner's source chain.

This permit is an availability attestation for one requester, one resource, one purpose and one service-case reference. It is **not** resident consent, task/credential eligibility, clinical fit, fitting/training evidence, recall clearance, product certification, physical-device safety or a general authorization to act on a person.

## API

| Function | Intended caller | Behavior |
|---|---|---|
| \`grant_owner_availability_permit_access\` | Resource owner | Creates an \`Assigned\` capability for one requester, exposing only \`issue_owner_availability_permit\`; returns the capability secret to the owner for private delivery. |
| \`request_owner_availability_permit\` | Delegated requester | Calls the resource owner's cell with the assigned secret. |
| \`issue_owner_availability_permit\` | Owner cell, through capability-controlled remote call | Derives requester from remote call provenance, checks the exact resource delegation/revocation and latest currently-available state, then writes an owner-authored permit. |
| \`revoke_owner_availability_permit_access\` | Resource owner | Deletes the native capability grant and writes an immutable, resource-scoped revocation record. Repeated revocation is idempotent. |

The source structs and validators live in the existing \`mutualaid-resources\` zome. No new zome or marketplace is introduced.

## Integrity and authorization

- The delegation is created only by the current resource owner.
- The permit is authored by the resource owner, not the requester.
- The remote requester is derived from \`call_info()?.provenance\`; it is not supplied in the request payload.
- The native assigned capability restricts who may call the one remote function.
- The owner-side coordinator additionally checks that the requester has a non-revoked delegation for the exact requested resource. A function-level capability for resource B cannot be replayed against resource A.
- Integrity validation binds delegation, permit and revocation link endpoints to the corresponding immutable records and resource references.
- Permit entries are immutable, bound to the exact resource and resource revision, have a versioned policy label, and must expire within 1–60 seconds. Coordinator default TTL is 30 seconds. The permit's revision must have been available when the owner authored it.
- Exact request retries return the same live permit. A mismatched request ID is rejected as a collision; an expired exact request may be renewed.
- A capability secret is returned only to the resource owner, who must deliver it through a private authenticated channel. Do not put it in a public resource listing, log, issue body, or ordinary telemetry. Coordinator and test DTO debug formatting redacts it.

## Concurrency model and limits

The requester performs a remote call to the resource owner's cell. Permit issuance is a source-chain write on that owner's cell. The owner-side availability update is also a source-chain write on that cell.

This is intended to make the hold/update and permit operation contend on the same source-chain head. Holochain's source-chain transaction semantics can reject a stale concurrent write with a chain-head-moved error; they do not establish global consensus or provide a lock across different owner cells. A remote call that is unauthorized, offline, timed out, or otherwise fails is not converted into an allow decision.

References:
- [Holochain capabilities](https://developer.holochain.org/build/capabilities/)
- [Calling zome functions, including remote calls](https://developer.holochain.org/build/calling-zome-functions/)
- [Holochain source chain](https://developer.holochain.org/concepts/3_source_chain/)

## Important safety boundary: permit consumption is not implemented

A permit can be valid when issued and then become stale if the owner places the resource on hold afterward. The permit is short-lived, but it is **not a one-time consumable token** in this slice, and \`start_usage\` does not yet require owner-side permit consumption.

Therefore consumers must not treat this v0.1 record as sufficient authority to start physical use. The next slice must:
1. add an owner-authoritative consume-on-use operation that checks current availability and permit expiry/replay;
2. record consumption on the same owner cell, bound to resource, requester, purpose and service case;
3. integrate a fail-closed receipt check into \`start_usage\` before creating a Usage record;
4. test hold-versus-consume races, duplicate consume, expired permit, requester mismatch, capability revocation, owner offline and retry after chain-head-moved.

Even after that work, physical device control needs its own safe-state/interlock appropriate to the device. The permit is not a clinical or safety certification.

The full product-instance repair, recall, overlapping hold and continuity model remains in [AgeWell's Commons hold integration design](https://github.com/Luminous-Dynamics/mycelix-health/blob/research/agewell-capability-infrastructure-2026-12-17/docs/agewell/COMMONS_RESOURCE_HOLD_INTEGRATION_V0_1.md). This v0.1 API currently checks only the legacy listing availability boolean; it does not query recall authorities or enforce that larger hold ledger.

## Sweettest

A three-agent Holochain Sweettest is registered in both mirrored Commons test workspaces:

- \`mycelix-commons/tests/sweettest_resources_authority.rs\`
- \`mycelix-workspace/mycelix-commons/tests/sweettest_resources_authority.rs\`

It covers owner-only grant, assigned requester success, wrong-agent capability rejection, exact-resource scoping, idempotent revoke, revocation despite another function-scoped grant, live request idempotency, unavailable-resource denial, and a multi-agent hold-versus-permit race followed by a fresh-request denial.

Run after building and packing the Commons DNA:

~~~sh
cd mycelix-commons/tests
cargo test --release --test sweettest_resources_authority -- --ignored --test-threads=1
~~~

The test is ignored by default because it requires a packed Commons DNA and Holochain conductor. It has **not** been executed in this work session. No Rust compilation, WASM build, Sweettest pass, CI pass, production deployment or physical-device qualification is claimed.
