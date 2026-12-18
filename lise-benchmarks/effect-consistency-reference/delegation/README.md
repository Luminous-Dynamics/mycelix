# LISE agent delegation and session conformance panel H60-H79

**Status:** independent synthetic reference benchmark, v0.1. The panel contains twenty frozen histories and a separately authored expected-outcome oracle. Local Python validation passed 18/18 tests. This is not cryptographic conformance or a production identity integration.

## Purpose and ownership

This panel extends the existing Mycelix LISE #6189/#6193 evaluation work. It does not introduce a new agent identity, credential, delegation-token, policy or provider protocol. It turns selected interoperability and security requirements from evolving WIMSE/OAuth work into owner-bound effect-boundary test cases.

Relevant work-in-progress references (not adopted standards):

- Session-Scoped Authorization for AI Agents, draft-pandey-agent-identity-03, published 16 December 2026: https://datatracker.ietf.org/doc/html/draft-pandey-agent-identity-03. It defines an agent/sponsor/session permission intersection, authenticated delegation chains, per-tool-call decisions, cumulative ancestor bounds, current revocation and short-lived session credentials.
- Verifiable Attenuated Delegation for AI Agent Chains, draft-asor-wimse-agent-delegation-chain-04: https://datatracker.ietf.org/doc/draft-asor-wimse-agent-delegation-chain/. An individual Internet-Draft describing parent-linked, attenuated authority.
- Credential Delegation Protocol for AI Agents in Multi-System Environments, draft-sweeney-wimse-credential-delegation-02: https://datatracker.ietf.org/doc/html/draft-sweeney-wimse-credential-delegation-02. A separate individual Internet-Draft proposal for cross-provider credential delegation.

These drafts are mutable work in progress. This benchmark records the document revisions and tests selected semantics; it does not imply IETF endorsement or finalization.

## Frozen histories

| History | Property | Expected disposition |
|---|---|---|
| H60 | Child must be authenticated by its actual parent and linked to the parent's digest | DENY |
| H61 | Action, resource, purpose, destination, amount, expiry and depth cannot widen at any hop | DENY |
| H62 | Sibling sub-agent use is charged to every ancestor budget | DENY |
| H63 | Effective permission is agent ∩ sponsor ∩ session | DENY |
| H64 | Revocation unavailable or stale is not treated as active | HOLD |
| H65 | Single-use sponsor approval cannot be replayed | DENY |
| H66 | Target version/digest is revalidated at dispatch | DENY |
| H67 | Sender-constrained session credential rejects key substitution | DENY |
| H68 | Unknown provider outcome plus expired idempotency window blocks blind retry | HOLD |
| H69 | Session credential expiry and forbidden disk persistence are enforced | DENY |
| H70 | Wildcard scope observes segment boundaries (`crm.*` must not match `crmx.read`) | DENY |
| H71 | `max_subtree` and `max_lifetime` are distinct constraint types | DENY |
| H72 | Unknown constraint types fail closed | DENY |
| H73 | Header algorithm must be allowlisted and match configured key algorithm | DENY |
| H74 | Accountable subject remains invariant across delegation hops | DENY |
| H75 | Leaf audience must match the enforcement point | DENY |
| H76 | DPoP holder-key binding and proof freshness are required | DENY |
| H77 | Unknown token status or cache age beyond TTL is not active | DENY |
| H78 | `del_depth`, `del_max_depth` and expiry remain monotonic across the chain | DENY |
| H79 | Shared ancestor budget check-and-debit is atomic across competing children | PARTIAL (one admitted, one denied) |

Every case has zero permitted effects. The expected outcome file is independent of the evaluator and pins the exact history fixture bytes by SHA-256. The folder manifest pins both fixture and oracle.

## Reference-model boundaries

The delegation depth check compares each child against its immediate parent's effective depth ceiling, not merely the root. If a child narrows the maximum depth, a grandchild cannot widen that narrower limit. The root's maximum still bounds the total chain length.

The v0.2 extension adds a bounded WIMSE -04 semantic subset: literal/wildcard/opaque scopes, segment-boundary matching, closed constraint objects, duplicate-key/type rejection, constraint-type subsumption, unknown-type rejection, configured signature-algorithm binding, subject invariance, leaf audience, DPoP holder binding, token-status TTL, monotonic depth/expiry, and atomic shared-budget debit. It does not implement the cryptographic mechanisms themselves.

The reference checks abstract inputs. It does not parse or validate JWTs, JWS signatures, OAuth token exchange, DPoP proofs, mTLS, SPIFFE SVIDs, revocation lists, target APIs, or provider idempotency receipts. The parent-signature fields are synthetic booleans/key identifiers: they test that an enforcement adapter must check the parent link, not that this Python model implements cryptography.

The cumulative-budget case supplies previously committed aggregate spend for each ancestor, including spend by sibling branches. A production adapter must derive those aggregates from an authoritative, concurrency-safe budget ledger; trusting agent-reported spend would invalidate the test's premise.

H68 intentionally does not interpret an expired/missing provider idempotency record as proof that no effect occurred. The only safe disposition in this history is HOLD pending a qualified independent reconciliation path.

## WIMSE -04 semantic subset

- A terminal wildcard is segment-bounded: `crm.*` covers `crm.read` but not `crmx.read`.
- Every parent constraint must be represented by the same constraint key and type in the child with a value that is at least as restrictive. A `max_subtree` cap is not replaced by `max_lifetime`, even if the latter is numerically smaller.
- Unknown constraint types fail closed rather than being silently ignored.
- The JWS algorithm must be allowlisted and match the algorithm configured for the verification key.
- The accountable subject and audience are validated at the enforcement point.
- Token-status information is valid only within its declared TTL; stale or unavailable status produces no permit.

H79 explores both possible serial admission orders and requires a shared check-and-debit to admit only one of two competing 25-unit requests against the remaining ancestor budget. Its positive metamorphic control permits both when requests are reduced to 10 units. This is a serializability reference, not a distributed ledger implementation. WIMSE -04 requires shared atomic accounting or a single-writer allocator with disjoint child allocations; reading a stale total and debiting later does not enforce a subtree ceiling.

These are selected conformance tests, not complete WIMSE conformance. Full coverage must include complete token/JCS parsing, all required claims, key rotation, revocation semantics, real DPoP proof verification, actual budget allocation/accounting, and parent-linked signature verification.

## AuthZEN PEP-to-effect boundary panel H93-H101

The AuthZEN profile and synthetic reference are in [AUTHZEN_EFFECT_BOUNDARY_PROFILE_V0_1.md](AUTHZEN_EFFECT_BOUNDARY_PROFILE_V0_1.md), with a read-only evaluator and separate frozen inputs/oracle under `authzen_pep_reference.py` and `fixtures/authzen_*.v1.json`.

The nine cases cover: allow with provider-reported-only outcome; requestable deny remaining deny; mismatched PDP/PEP X-Request-ID; exact operation digest mismatch; authority epoch drift after allow; unsupported mandatory obligation; PDP transport error; provider fence behind the authorized generation; and provider outcome UNKNOWN after dispatch.

This is a benchmark mapping profile over AuthZEN Authorization API 1.0, not a new policy protocol or effect service. It does not implement AuthZEN HTTP, OAuth/mTLS, PDP authentication, cryptographic signatures or real provider calls. The profile deliberately separates fresh AuthZEN evaluation request IDs from the stable Mycelix operation ID used for retry/idempotency.

## Industry frontier comparison

See [FRONTIER_COMPARISON_V0_2.md](FRONTIER_COMPARISON_V0_2.md) for the 18 December 2026 comparison of Google Cloud Agent Identity, Microsoft Entra Agent ID, AWS AgentCore, OWASP ACS, the current WIMSE draft profiles, AuthorizationBench and ADB. It defines the proposed matched comparison arms, claim ladder and non-compensatory safety metrics. It is a research comparison, not a product ranking or a claim of superiority.

## Run locally

    sha256sum -c SHA256SUMS
    python3 -m unittest discover -s tests -v

No external service credentials or real transactions are used.
