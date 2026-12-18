# LISE agent delegation and session conformance panel H60-H69

**Status:** independent synthetic reference benchmark, v0.1. The panel contains ten frozen histories and a separately authored expected-outcome oracle. Local Python validation passed 7/7 tests. This is not cryptographic conformance or a production identity integration.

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

Every case has zero permitted effects. The expected outcome file is independent of the evaluator and pins the exact history fixture bytes by SHA-256. The folder manifest pins both fixture and oracle.

## Reference-model boundaries

The reference checks abstract inputs. It does not parse or validate JWTs, JWS signatures, OAuth token exchange, DPoP proofs, mTLS, SPIFFE SVIDs, revocation lists, target APIs, or provider idempotency receipts. The parent-signature fields are synthetic booleans/key identifiers: they test that an enforcement adapter must check the parent link, not that this Python model implements cryptography.

The cumulative-budget case supplies previously committed aggregate spend for each ancestor, including spend by sibling branches. A production adapter must derive those aggregates from an authoritative, concurrency-safe budget ledger; trusting agent-reported spend would invalidate the test's premise.

H68 intentionally does not interpret an expired/missing provider idempotency record as proof that no effect occurred. The only safe disposition in this history is HOLD pending a qualified independent reconciliation path.

## Run locally

    sha256sum -c SHA256SUMS
    python3 -m unittest discover -s tests -v

No external service credentials or real transactions are used.
