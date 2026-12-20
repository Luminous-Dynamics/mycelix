# LFIT-0007 source integration audit

**Repository inspected:** `Luminous-Dynamics/mycelix`  
**Source head inspected:** `b5d1dc5d6f2c24b519ccdca65daadbf086a5dc08` (`main`)  
**Audit type:** read-only source inspection; no repository source files changed by this audit.

## 1. Existing provenance subsystem — reuse the DAG, add the security profile

Source: `mycelix-workspace/sdk/src/agentic/provenance.rs`

Existing capabilities:
- content-addressed provenance nodes using SHA3-256;
- parent hashes and derivation types (citation, synthesis, transform, inference, aggregation, verification, translation);
- chain-depth and epistemic-floor propagation;
- derivation confidence decay;
- commitment checks and chain validation for missing parents / epistemic-floor violations;
- registry and chain builder.

LFIT should reuse this graph and avoid inventing a competing Mycelix provenance DAG. However, the module's current types are epistemic provenance, not a complete active-context security attestation. A `ProvenanceNode` records a creator agent and derivation, but it does not itself encode source-origin trust, an independently attested collector inventory, mission version, active model/runtime context, destination policy, or the separate `VERIFIED / MISSING / INVALID` integrity state introduced here. `verify_commitment()` is not a signer identity check or proof that the runtime observed every context channel.

Implementation direction:
1. add a context-collector adapter that emits Mycelix provenance nodes for every input/output/transform and preserves parent roots;
2. add origin-trust and attestation-integrity as separate typed metadata, never inferred from epistemic level or confidence;
3. sign a context snapshot commitment using Xenia's authority-signing boundary;
4. make the Platform tool adapter require the collector receipt and policy decision before admission;
5. add negative tests for omitted sources, cross-mission ancestry, hidden cache/embedding paths and stale collector snapshots.

## 2. Existing unified trust pipeline — not an authorization service

Source: `mycelix-workspace/sdk/src/agentic/trust_pipeline.rs`

The pipeline already registers outputs with provenance, optionally runs Phi-weighted consensus, updates K-Vector trust, and can create a ZK attestation/provenance chain. This is useful for evidence analysis and epistemic trust, but it should not authorize tool effects.

Important current defaults from the inspected source:
- `PipelineConfig::default()` has `require_attestation: false` while `track_provenance: true`;
- `TrustPipeline::new()` constructs `ProverConfig` with `simulation_mode: true`;
- trust updates derive from consensus values and configured weights.

Therefore, the trust pipeline must not be treated as a production context attester or admission gate by default. Trust/reputation/consensus values remain advisory signals. A high trust score cannot override a failed mission scope, invalid attestation, missing budget, or missing independent step-up.

## 3. Existing Prism Reflex — useful detection signal, not a security boundary

Sources:
- `mycelix-workspace/mycelix-prism/prism-reflex/src/patterns.rs`
- `mycelix-workspace/mycelix-prism/prism-reflex/src/lib.rs`

Prism Reflex currently combines URL/domain pre-fetch classification with a post-parse Aho-Corasick scan over extracted visible DOM text. The pattern set includes multi-word phrases for prompt injection/overrides, harmful instructions, deception and credential/privacy probing. The scanner returns threat matches, severity and an escalation hint.

Reuse it as a **defense-in-depth signal** to trigger additional review, quarantine, provenance collection or step-up. Do not make it the authorization decision and do not allow a clean scan to remove context taint. Its current visible-text phrase scan cannot establish safety for hidden Unicode, image/audio/video payloads, encoded instructions, persistent memory poisoning, multi-step tool chains or previously unseen attacks. A known-safe domain also does not make arbitrary page content an approved instruction source.

Required composition: source-origin and collector-attestation policy must remain conservative even when Reflex reports no threat. A threat match may raise risk; absence of a match must never lower trust or expand mission authority.

## 4. Existing differential-privacy code — reuse only after accountant-specific review

Source: `mycelix-workspace/mycelix-core/libs/differential-privacy/src/composition.rs`

The module exposes Advanced Composition, a Moments Accountant, a Rényi Accountant and zCDP composition. This provides a starting point for the privacy dimension of the mission budget, but it is not safe to treat its APIs as a generic additive `epsilon` counter.

Source-level caveats:
- the Moments Accountant implementation describes its subsampled-Gaussian moment calculation as a simplified bound;
- `RenyiAccountant::add_subsampled_gaussian` labels its `q²` multiplication a simplified/loose bound;
- public `RenyiAccountant` update methods do not all validate finite positive sensitivity/noise or a valid sampling probability before arithmetic;
- RDP-to-(epsilon,delta) conversion is parameter- and order-dependent.

LFIT must not copy the Python reference model's integer privacy counter as a production DP accountant. The reference counter only demonstrates non-fungible ledger bookkeeping. Production requires a versioned accountant profile that binds dataset, adjacency relation, sampling scheme, mechanism, clipping/sensitivity, noise, delta, order grid and implementation version. It should use independently reviewed composition bounds and cross-check golden vectors against a trusted implementation. Until then, privacy effects are blocked or handled by a separately approved privacy service; a caller-supplied `epsilon` number is not proof.

## 5. Existing authority and cryptographic infrastructure — use as the enforcement spine

Reuse the components already identified in LFIT-0006:
- Mycelix-DeSci signed authority-write leases and database epochs;
- `AuthoritySigner` and existing Unix-domain remote-signer adapter;
- durable PostgreSQL authority journal and transactional outbox;
- Supply Chain permit / lease / prepared-actuation chain.

LFIT-0007 adds mission/context/consequence commitments to those records. It must not create a second signing framework, a parallel canonical authority database, or a second agent identity protocol.

The known Mycelix-DeSci limitations remain: the lease issuer and infrastructure-level split-brain isolation are deployment responsibilities, and cloned database snapshots require explicit tests. Context attestation should use Xenia's signing boundary, not a private signing key owned by the agent/model.

## 6. Standards and industry composition

- WIMSE AIMS and OAuth transaction tokens: identity, workload authentication, delegation and transaction downscoping.
- WIMSE delegation-chain draft: parent/child token attenuation and principal continuity.
- WIMSE context-taint draft: provenance-binding concept, still an individual Internet-Draft.
- MCP authorization: audience/resource binding; do not pass a token through to an arbitrary downstream service.
- Microsoft Entra Agent ID / Google Cloud Agent Identity / AWS AgentCore: use their managed identity, credential, lifecycle, runtime, gateway and policy capabilities where available.
- OWASP 2026 LLM and Agentic Top 10: use as a threat taxonomy and red-team corpus, not as an implementation specification.

LFIT's gap remains: mission compilation, separate origin-taint and attestation-integrity state, exact destination binding, vector resource reservation, downstream-consequence closure and evidence-based settlement.

## 7. Ownership boundaries

| Concern | Owner | LFIT role |
|---|---|---|
| Workload identity and credentials | SPIFFE / WIMSE / cloud identity | Bind exact workload identity into effect admission |
| Agent lineage and delegated authority | WIMSE / Mycelix identity-governance | Bind lineage and attenuated grants; preserve budget conservation |
| Content provenance | Mycelix SDK provenance | Extend with source trust, collector attestation and context lineage |
| Threat detection | Prism Reflex / model-specific defenses | Raise risk and trigger controls; never grant authority |
| Mission approval and policy | Mycelix governance / separate policy engine | Consume signed, versioned approved contract |
| Cryptographic proof and host trust | Xenia | Verify/sign context, admission and evidence receipts |
| Tool route enforcement | Platform / MCP / A2A / provider adapters | Deny bypass; enforce exact target and destination |
| Consequence simulation | Symtropy | Fault-inject graphs, retries, cascade and budget dynamics |
| DP composition | Validated privacy accountant | Provide typed accountant state; do not use generic integer epsilon |

## Non-claims

This is an audit of public source at the stated main SHA, not a Rust build, benchmark, independent security review or production attestation. Code defaults and implementation details may change after that commit. No performance or security superiority is claimed from this audit.