# LFIT-0007 Rust integration plan

**Status:** proposed architecture; no Rust changes or builds in this tranche.

## Reuse the existing systems

Do not create a second provenance DAG, signing framework, authority database or identity provider.

| Existing subsystem | Reuse | Required extension |
|---|---|---|
| `mycelix-workspace/sdk/src/agentic/provenance.rs` | SHA3 content-addressed provenance nodes, parent links, derivation graph and epistemic floor | Collector-observed active-context inventory, source-origin trust, transformation-channel coverage and context epoch |
| `mycelix-workspace/sdk/src/agentic/trust_pipeline.rs` | Evidence/provenance analysis only | Never use Phi/K-Vector reputation or simulation-mode defaults as authorization |
| `mycelix-workspace/mycelix-prism/prism-reflex` | Fast threat signal and escalation hint | Clean scan cannot lower taint; source/attestation policy remains authoritative |
| Mycelix-DeSci authority journal | Durable write authority, generation/epoch binding, signed receipts and outbox | Store mission/context/effect commitments and exact step-up records within the same authority boundary |
| LFIT-0006 effect ledger | One-use effect admission, non-fungible resource reservations and provider reconciliation | Require approved mission and fresh context roots at effect reservation/admission |
| Xenia | Canonicalization, key trust, hardware-backed signing and runtime evidence | Sign context inventory and step-up payloads using separated key domains |
| Platform adapters | Final invocation boundary and route coverage | Enforce exact target AND data destination; block direct gateway bypasses |
| Symtropy | Deterministic simulation | Model mission compiler false grants, context poisoning, downstream effects and reset/expiry faults |

## Proposed Rust module boundaries

- `mission_contract.rs`: typed contract, parent-child attenuation, issuer approval, versioning, valid-from/expiry, exact allowlists and resource envelope.
- `context_inventory.rs`: collector API for source/artifact nodes, transformation ancestry, origin trust, data classification, active-context root and attestation-payload digest.
- `context_taint.rs`: monotonic origin-taint join separate from attestation-integrity status.
- `step_up_receipt.rs`: exact independent approval binding mission/policy/outcome version, principal, context root, action/effect digest, target, destination, data class and exact resource vector.
- `mission_effect.rs`: exact effect plan, consequence graph closure and resource footprint.
- `mission_effect_store.rs`: serializable mission/effect reservation and durable receipt/outbox.
- `provider_consequence_profile.rs`: versioned, operation-specific downstream effects, idempotency, terminal status, postcondition and compensation.

## Collector integration points

Instrumentation must live outside the model's discretionary control. Register every path that can contribute information to active model state:

1. system/developer instructions and runtime/policy configuration digests;
2. user text, files, retrieved web/email/docs and connected-app records;
3. tool/provider responses and error payloads;
4. summaries, extracted facts, OCR, transcripts, translations and transformed artifacts;
5. embeddings, caches, memory retrieval, agent-to-agent messages and cross-session persistence;
6. multimodal/image/audio/video payload references and their transformation records;
7. hidden framework prompts, templates, planner state and other injected runtime context sources.

Each artifact uses a content digest and stable artifact ID. Derived artifacts must identify all parent artifact IDs and derivation operations. Origin trust is metadata established by policy, not inferred from the content scan. The collector attests inventory completeness, collector identity, context epoch, attested-at time and expiry. Missing or unverifiable channels make the attestation `MISSING` or `INVALID`; they do not get rewritten as a trusted source.

The active-context Merkle root commits to content/artifact identity, lineage, origin trust, transformations, context ID/epoch, parent context roots and prompt/config digests. A separate signed envelope binds collector identity, issue time, expiry, completeness and root. This authenticates a declared inventory, not causal attention by the model.

## Authorization sequence

1. User intent is compiled into a typed mission proposal. Symthaea may propose; the approved policy/human authority signs. Mission contract binds objective/outcome digest, principal, tools, exact targets and destinations, effect classes, data classification, resource vector and validity interval.
2. Context collector emits the current active-context inventory and freshness receipt. Xenia verifies its signature, collector trust and epoch. Platform does not accept caller-supplied taint or attestation fields.
3. Symthaea proposes an effect graph and estimated footprint. A trusted provider profile or policy computes the approved bound; an agent-provided graph cannot claim its own completeness.
4. Mission/effect admission validates mission approval, mission and context expiry containment, context integrity and origin-taint policy, target/destination allowlists, consequence closure, canonical action/request digests and every resource dimension.
5. Tainted high-impact effects and sensitive reads/egress require an independent step-up receipt with exact mission version, policy version, outcome contract, context root, target, destination, effect digest/class, data class and exact reservation vector.
6. LFIT-0006 commits the reservation and one-use admission proof in the durable authority journal before provider dispatch.
7. Platform enforces the proof at every MCP, A2A, SDK, internal API and provider route. Direct invocation paths bypassing the gate must be unreachable or independently enforced.
8. Provider result is reconciled using operation-specific semantics. Terminal provider evidence plus independent postcondition settles the effect. Ambiguity remains encumbered.

## SQL design sketch

Extend the existing DeSci authority store rather than creating a parallel authority database. Candidate append-only records:

- `mission_contracts`: mission ID/version, principal, parent contract, canonical contract digest, approver/issuer, validity, signature and policy epoch.
- `context_attestations`: context ID/epoch, active-context root, parent roots, collector/key, validity, completeness status and signature envelope.
- `context_artifacts`: source/artifact IDs, content digest, origin-trust classification, data class, derivation type and parent edges. Large artifact bytes remain outside the journal; the ledger stores commitments and governed references.
- `step_up_receipts`: unique decision ID, exact mission/policy/context/effect/target/destination/resource bindings, issuer/approver, issue/expiry and signature.
- `mission_effects`: immutable effect ID, plan digest, mission and context roots, target, destination, action/request digests, provider-profile digest, maximum footprint and lifecycle state.

Use the same transaction/authority fence when writing mission effect and reservation events. No proof is emitted before the reservation commits. `effect_id`, mission version, decision ID and one-use call proof have durable uniqueness constraints. Do not allow a context reset to delete parent evidence; it creates a new context epoch/root with explicit boundary evidence.

## Non-negotiable gates

- Rust unit/property tests and canonical cross-language vectors.
- Integration tests with the live PostgreSQL authority store and serializable concurrent writes.
- Source omission tests for every collector integration point, including memory/cache and multimodal paths.
- Taint join matrix across all origin and attestation states.
- Mission compiler evaluation on independently adjudicated benign and adversarial intent sets.
- Step-up substitution tests for every bound field, plus expired/future receipts.
- Exact direct-route bypass tests for each transport/provider adapter.
- TLA+/Apalache properties for mission/resource/context invariants.
- Real key-provider tests for Xenia/HSM and collector workload identity.
- Provider sandbox reconciliation for each versioned consequence profile.

Until these gates are implemented and exercised, LFIT-0007 remains a reference design and should not be used to gate production autonomous actions.