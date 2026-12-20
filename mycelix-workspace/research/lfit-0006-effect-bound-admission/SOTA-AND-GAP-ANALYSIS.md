# SOTA and industry comparison — 2026-12-17

## Assessment

Agent identity and authorization are rapidly becoming platform capabilities. LFIT should compose with them, not compete by inventing another identity-provider protocol. The research contribution to test is the layer connecting exact agent-instance identity and one-use tool admission to a conserved quantitative reservation and provider-effect settlement.

No performance superiority claim is made. Product feature pages, protocol drafts and a local reference model are not directly comparable throughput/safety measurements.

## Relevant protocol work

### WIMSE AIMS

The WIMSE AI Identity Management System composes workload identity, short-lived credentials, transport/application authentication and OAuth delegation for AI agents. It is the appropriate direction for workload authentication and delegation, but it is not a cross-provider economic effect ledger.

- Working-group document list: https://datatracker.ietf.org/wg/wimse/documents/
- AIMS: https://datatracker.ietf.org/doc/draft-ietf-wimse-aims/

### Agent-instance lifecycle

The December 2026 individual Internet-Draft for ephemeral agent instance identifiers separates Agent ID from Agent Instance ID, defines issuer-controlled lineage, non-reuse and retirement, and requires at most one runtime to hold valid private keys for one instance ID. Forked concurrent copies get new IDs. Resume/migration may retain the old ID only if the earlier runtime cannot still use valid credentials; otherwise treat it as a fork.

- https://datatracker.ietf.org/doc/draft-mishra-wimse-agent-instance-lifecycle/
- Status: individual Internet-Draft, not an adopted standard.

### Delegation chain

The December 2026 individual WIMSE delegation-chain draft binds a child to a parent-token hash, keeps the principal invariant, binds the holder key and enforces monotonic scope/constraint/expiry/depth attenuation. Unknown constraint types fail closed. This is strong token-chain semantics, but a chain alone is not a transactional ledger conserving a finite amount across simultaneous spends.

- https://datatracker.ietf.org/doc/draft-asor-wimse-agent-delegation-chain/
- Status: individual Internet-Draft.

### Per-call proof

The per-call proof draft published 2026-12-15 binds a short-lived, single-use proof to a target tool server, method, tool and exact argument digest. The Call Authority consumes proofs and records the case where authorization succeeded but invocation start was not observed. It does not settle remote provider effects or bound invocation duration.

- https://datatracker.ietf.org/doc/draft-lee-wimse-local-tool-call-proof/
- Status: individual Internet-Draft, not endorsed by IETF as a standard.

## Industry products

### Microsoft Entra Agent ID

Microsoft documents Agent ID as generally available, with agent identity blueprints and instances, parent-child relationships, lifecycle governance, Conditional Access, risk protection, authentication/authorization and audit. Local agent authentication is separately listed as preview in the current docs.

LFIT should integrate with this identity plane where appropriate. Its distinct research goal is the provider-neutral effect journal: quantitative delegated balances, reservation-before-proof, exact per-call admission, provider idempotency scope and evidence-based settlement.

- https://learn.microsoft.com/en-us/entra/agent-id
- https://learn.microsoft.com/en-us/entra/agent-id/whats-new-agent-id

### Google Cloud Agent Identity

Google documents dedicated per-agent SPIFFE identities and certificate-bound tokens, brokered delegated OAuth credentials, and dual attribution for agent and delegating user in audit. It is a strong identity isolation, credential brokering and cloud IAM baseline.

LFIT should compose with these identities rather than duplicate attestation or token brokerage. The research difference is conserved cross-provider effects and explicit unknown-cost accounting.

- https://docs.cloud.google.com/iam/docs/agent-identity-overview
- https://docs.cloud.google.com/iam/docs/compare-agent-identity-service-accounts

## Existing Mycelix reuse

| Existing component | Reuse | Gap for LFIT |
|---|---|---|
| Mycelix-DeSci write lease / DB epoch | Signed scope, generation, DB identity/timeline and epoch fencing | Must be deployed with independent lease issuer and real primary isolation; local snapshot state is not globally unique |
| Mycelix authority signer | Canonical signing boundary and remote signer | Add call-proof / effect domain separation and test HSM/TPM properties |
| DeSci event/receipt/outbox | Durable provenance and delivery | Add effect reservation, dispatch, provider operation and settlement |
| Supply Chain attempt/permit/lease | Existing execution authority chain | Bind provider cost and outcome to exact effect |
| Symthaea / Xenia / Platform | Planning; crypto/runtime trust; adapter enforcement | No self-authorization; no offline spend without non-forking proof |

## Where LFIT could be better — hypotheses

1. Zero over-allocation under concurrent nested delegation.
2. Zero false success when only provider acceptance or LRO submission is known.
3. Exact provider retry semantics instead of a generic idempotent boolean.
4. Traceability from principal and instance through grant reservation, call, provider operation and settlement.
5. Explicit safe denial under partition when global authority is unavailable.
6. One state machine across providers without pretending their API semantics are identical.

## Fair baselines

- B0: provider/enterprise identity and IAM only.
- B1: WIMSE-like per-call proof and replay state.
- B2: application budget reservation plus provider idempotency token.
- B3: LFIT full path.
- B4: experimental offline pre-allocation, only after non-forkable hardware/runtime evidence.

Run the same providers, API versions, request distributions, tenants, regions, database topology, concurrency and fault schedule. Report false accepts, duplicate effects, amount overshoot, unknown amount/count, availability lost during partitions, p50/p95/p99, throughput and recovery time. Do not average away a hard-gate failure.

## Open questions

- Can a cloned PostgreSQL authority snapshot consume the same valid lease/proof on two independently restored primaries before expiry?
- Can a transaction validate a lease then commit after expiry? This is an unconfirmed hypothesis; PostgreSQL testing is required.
- How do we prove provider postconditions with eventual consistency, partial failure and delayed billing?
- Which commodity NixOS hardware actually provides rollback-resistant, runtime-bound offline authority?
- Can Rust, Python and TLA+/Apalache independently verify the same canonical vectors and invariants?
