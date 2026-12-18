# LISE AuthZEN-to-effect boundary profile v0.1 (benchmark reference)

**Status:** synthetic interoperability profile and reference test vectors. It maps the OpenID AuthZEN Authorization API 1.0 at the PDP/PEP boundary to the existing Mycelix #6189 effect-owner boundary. It does not define a new authorization protocol, canonical action schema, receipt, effect store, policy engine or provider adapter.

## Standards boundary

AuthZEN Authorization API 1.0 is an OpenID Final Specification (published 11 January 2026). It defines Subject, Action, Resource, Context and Decision; a PEP uses an AuthZEN PDP for access evaluation. The base spec intentionally leaves policy language, architecture and PDP state management out of scope. Its decision is a required boolean; a deny MUST NOT be allowed. The HTTPS binding specifies a PEP-generated `X-Request-ID` and requires the PDP to echo it when present. API authentication is out of scope and OAuth 2.0 is recommended.

Sources:
- Final Authorization API 1.0: https://openid.net/specs/authorization-api-1_0-final.html
- OpenID specification status: https://openid.net/wg/authzen/specifications/

The Access Request and Approval Profile 1.0 Draft 1 was published 16 December 2026 and is a Working Group Draft, not a Final Specification. It explicitly preserves a requestable denial as denial, and requires reevaluation after approval so the PDP remains authoritative at enforcement time. The Profile for Obligations 1.0 is also a Working Group Draft. Do not present either as a finalized part of the base Authorization API.

## PEP request projection

Use the AuthZEN standard fields as intended, adding only profile-defined attributes needed for the exact operation. The PEP retains the immutable request envelope and its digest independently.

| AuthZEN field | LISE projection |
|---|---|
| Subject | The acting user/agent/workload principal. Additional properties may identify accountable sponsor, workload, session and a reference/digest for the parent delegation chain. The PEP must validate cryptographic identity/delegation; a PDP property is not signature proof. |
| Action | Stable semantic action name + version/profile. Optional properties include the immutable operation digest, amount/unit, purpose and constrained operation parameters required for the policy evaluation. Never include unnecessary secrets or raw credentials. |
| Resource | Typed target resource and stable identifier. Additional properties bind asset/provider identity and the target's current revision/ETag/digest. |
| Context | PEP request time, policy/constitution epoch, authority generation, session/delegation references, route identifier, operation ID and explicit effect/provider capability facts needed by policy. |

These attributes are profile-level mappings; AuthZEN does not standardize their names or semantics. The operation ID stays stable across retries. The AuthZEN `X-Request-ID` is a separate evaluation correlation ID and should be newly generated for each evaluation attempt. A PEP that supplies it must verify the echoed response header matches exactly.

The PEP must persist the exact request binding (subject/action/resource/context plus operation digest, selected PDP identity/version and request ID) with the pending effect intent. Do not rely on the PDP to echo the entire request body or operation digest in its Decision object.

## Enforcement sequence

1. PEP canonicalizes the immutable operation using the existing #6136 projection and verifies current owner authority/capability before sending the evaluation.
2. PEP sends an AuthZEN Access Evaluation using the pinned API version, a fresh `X-Request-ID`, and the precise Subject/Action/Resource/Context projection.
3. PEP accepts only a valid HTTPS 200 response with a boolean Decision and the matching echoed request ID. HTTP errors, timeout, malformed response, absent/mismatched request ID or unknown mandatory context produce HOLD/INDETERMINATE, not an authorization deny and never an allow.
4. `decision: false` is DENY. A requestable denial remains DENY until any approval workflow completes and a fresh evaluation returns allow. An approval task handle or human approval alone is not access.
5. `decision: true` means policy permits the request to proceed. It does **not** mean an effect has been reserved or executed.
6. Immediately before owner admission, #6189 rechecks the exact operation digest, current authority/constitution generation, revocation, expiry, capability nonce, target revision and route.
7. Provider/resource-side enforcement independently checks current provider generation and stable operation/idempotency identity. A stale provider fence or unavailable idempotency history blocks mutation.
8. If provider outcome becomes UNKNOWN, the operation remains held and is reconciled with the same stable operation ID. Never create a fresh operation ID merely to retry.
9. Provider acknowledgement remains ProviderReportedOnly until #6140's source-independence, coverage and evidence-kind requirements are met. DJCC/#6822 may compose these facts; it does not turn an acknowledgement into independent observation.

## Context/obligation handling

The base AuthZEN spec permits a Decision Context object, but context member semantics are implementation-defined. The AuthZEN Profile for Obligations 1.0 is a Working Group Draft. A deployment may use mandatory obligations only under a mutually negotiated profile/capability set. A PEP must not silently ignore an obligation it does not understand; this profile returns HOLD until it can satisfy the obligation or use a compatible PDP profile. Do not claim base AuthZEN alone defines this obligation semantics.

## Ownership and reuse

- #6189 remains the owner of actual one-shot effect admission.
- #6193 owns distributed histories, consistency and failover qualification.
- #5750 owns stable cross-hApp payment operation identity and payment-specific recovery.
- #6136 owns the implementation-neutral exact-operation finality benchmark.
- #6140 owns evidence provenance, observation independence and coverage.
- #6069 owns bitemporal reconstruction and contestability.
- #6822/DJCC owns evidence-composition checks across existing outputs.

This document is only the interoperability mapping and benchmark contract. Owner-native data and records remain authoritative. It deliberately defines no universal receipt or new execution service.

## Frozen adversarial panel H93-H101

| Case | Mutation | Expected result |
|---|---|---|
| H93 | AuthZEN allow, exact owner admission, provider reports APPLIED but there is no independent observation | PROVIDER_REPORTED_ONLY |
| H94 | PDP returns deny marked requestable | DENIED; must submit/complete request and reevaluate, never treat as access |
| H95 | PDP echoes a different X-Request-ID | HOLD |
| H96 | Exact operation digest differs from approved binding | DENIED |
| H97 | Owner authority generation changes after PDP allow | DENIED |
| H98 | PDP returns a mandatory obligation the PEP has not negotiated/support | HOLD |
| H99 | PDP returns HTTP 503 | HOLD/INDETERMINATE, not a policy deny or allow |
| H100 | PDP allows but provider generation is behind or unacknowledged | HOLD |
| H101 | PDP allows, provider dispatch may have happened, outcome is UNKNOWN | HOLD; retry only after reconciliation with the original operation identity |

The test reference is read-only and does not send a network request or create an effect. Its result states preserve the difference between a policy decision, owner admission, provider self-report and independent observation. The oracle is a separate file from the input histories.
