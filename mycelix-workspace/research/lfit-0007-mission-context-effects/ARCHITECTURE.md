# LFIT-0007 — Mission-grounded, context-aware effect control

**Status:** research/reference model. No production security claim.

## Thesis

Identity answers who authenticated. A delegated credential answers which authority was delegated. A per-call proof can bind one invocation. None of these alone proves that the call serves the approved mission, that untrusted context did not induce a privileged action, or that downstream provider effects remain within the approved consequence envelope.

LFIT-0007 composes six objects:

1. **Mission contract:** accountable principal, outcome contract, permitted tools/targets/destinations/effect classes, data ceilings, lifetime and non-fungible budget vector.
2. **Context inventory:** collector-attested DAG of source artifacts, origin classifications, transformation ancestry, policy/system prompt digests, parent roots and exact mission/policy versions.
3. **Effect plan:** immutable call, action/request digests, destination, data class, direct and downstream consequence graph.
4. **Independent step-up:** exact approval of the mission, context root, effect plan, target, recipient, consequence and resource vector.
5. **Effect admission:** LFIT-0006 durable reservation and single-use proof extended with mission/context/effect-cone bindings.
6. **Outcome evidence:** provider terminal evidence, independent readback and per-dimension settlement.

Chain: Mission -> context/provenance -> plan -> independent policy decision -> reservation -> one-use admission -> provider effects -> readback -> settlement.

## Mission is a typed contract, not a prompt

Natural-language intent is an input to planning, not an executable capability. A governed mission compiler must convert it into a versioned contract. A broader scope requires a new version and approval. A changed prompt or summary cannot expand authority. A machine-readable digest proves which contract was reviewed, not that the contract correctly captured intent.

The reference model checks contract fields. It does not solve natural-language intent interpretation. Evaluate semantic compilation against an independent adversarial corpus; require human approval for high-impact missions.

## Context provenance

The active-context collector inventories system/developer prompt digests, user content, retrieval, emails/documents, tool outputs, cache, memory, summaries, embeddings and transformations. Each derived artifact has explicit parents. The collector—not the model—attests the inventory.

A Merkle root commits to a declared inventory; it does not prove that an item causally influenced the model, nor that an uninstrumented channel was absent. Completeness is a runtime instrumentation property, not a Boolean the model can self-award.

Origin taint and attestation integrity are separate axes:
- origin: TRUSTED_ONLY, UNTRUSTED_INGESTED, MIXED_TAINT;
- attestation: VERIFIED, MISSING, INVALID.

A verified context can contain untrusted text. A trusted-origin context can still lack attestation. Taint propagates monotonically through derived artifacts. Missing/invalid inventory evidence independently blocks admission. A reset does not cleanse summaries, embeddings or credentials derived from a tainted context.

The inventory root and signed collector payload separately bind exact mission and policy versions, preventing stale context reuse after policy changes. Root source artifacts require opaque, non-secret origin references; derived artifacts inherit origin through parent edges.

## Read-only can disclose

A read-only provider call may put confidential material into an untrusted reasoning context. Data classification and destination trust are therefore first-class effect fields. Confidential/restricted reads into tainted contexts or untrusted destinations require explicit step-up unless a narrow signed exception applies.

Prism Reflex keyword scans and Mycelix trust scores are defense-in-depth signals. They cannot downgrade origin taint, establish complete provenance or create authority.

## Consequence envelope

The authorized unit is the bounded consequence cone, not only the first API call. Providers/adapters must declare all downstream effects or a tested upper bound. Unknown or unbounded mutation cones are denied by default. Compensation creates a new immutable effect record; it never erases the original or proves no effect occurred.

Budgets are non-fungible: money by currency/account, compute by type/project/time, egress by destination/bytes, storage, writes, invocation count, privacy accountant state, physical actuation and delegation limits. No scalar score or cross-dimension netting is permitted. Missing dimensions are not unlimited.

A privacy-accountant invocation count is not epsilon, delta or RDP. Production privacy accounting needs mechanism-, dataset-, adjacency- and accountant-specific state and independently validated mathematics.

## Integration boundary

Reuse Mycelix SDK's provenance DAG, Prism Reflex, Mycelix-DeSci authority journal/signer, LFIT-0006 effect ledger, Xenia verification and Platform adapter enforcement. Symthaea may propose plans but cannot self-authorize. This is composition, not a duplicate identity provider or second trust graph.

Related drafts: WIMSE AIMS, Agent Instance Lifecycle, Delegation Chain, Context Taint Isolation and Local Tool Call Proof. They are individual I-Drafts, not adopted standards:
- https://datatracker.ietf.org/wg/wimse/documents/
- https://datatracker.ietf.org/doc/draft-ietf-wimse-aims/
- https://datatracker.ietf.org/doc/draft-mishra-wimse-agent-instance-lifecycle/
- https://datatracker.ietf.org/doc/draft-asor-wimse-agent-delegation-chain/
- https://datatracker.ietf.org/doc/draft-lee-wimse-context-taint-isolation/
- https://datatracker.ietf.org/doc/draft-lee-wimse-local-tool-call-proof/

This proposal does not claim superiority to industry systems until matched evaluations demonstrate it.
