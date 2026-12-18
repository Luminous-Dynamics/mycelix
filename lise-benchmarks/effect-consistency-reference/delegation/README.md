# LISE agent delegation and session conformance panel H60-H77

**Status:** independent synthetic reference benchmark, v0.1. The panel contains eighteen frozen histories and a separately authored expected-outcome oracle. Local Python validation passed 11/11 tests. This is not cryptographic conformance or a production identity integration.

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

Every case has zero permitted effects. The expected outcome file is independent of the evaluator and pins the exact history fixture bytes by SHA-256. The folder manifest pins both fixture and oracle.

## Reference-model boundaries

The v0.2 extension adds a bounded WIMSE -04 semantic subset: literal/wildcard/opaque scopes, segment-boundary matching, constraint-type subsumption, unknown-type rejection, configured signature-algorithm binding, subject invariance, leaf audience, DPoP holder binding, and token-status TTL. It does not implement the cryptographic mechanisms themselves.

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

These are selected conformance tests, not complete WIMSE conformance. Full coverage still needs the entire registered constraint vocabulary, real parent-linked signature verification, key rotation, and production revocation semantics.

## Run locally

    sha256sum -c SHA256SUMS
    python3 -m unittest discover -s tests -v

No external service credentials or real transactions are used.
