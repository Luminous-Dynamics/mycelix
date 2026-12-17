# Mycelix Federated Learning — Secure Data Plane Design v0.1

**Date:** 2026-12-16  
**Status:** Research design; not implemented or security-reviewed.  
**Scope:** Replacement architecture for the disabled legacy HyperFeel/proof submission paths.

## 1. Design decision

Separate the federation into two planes:

- **Mycelix control plane:** institutional identity, authority, purpose, consent, membership, key epochs, round lifecycle, commitments, policy receipts, evidence and release qualification.
- **Secure-aggregation data plane:** client-to-runtime transport, encrypted/masked update exchange, dropout handling and computation of an aggregate under an explicit cryptographic threat model.

The public Holochain DHT is the control/evidence plane. It must not store raw per-client gradients, HyperFeel vectors, masking seeds, secret shares, per-client DP noise, private keys, or other update payloads. A hash commitment is metadata, not confidentiality and not proof that a claimed computation was honest.

## 2. Why the legacy path is disabled

The legacy zome path attempted to place participant ID + separator + a 2,048-byte HV16 payload inside a Holochain link tag. Holochain documents a 1,000-byte limit and link tags are shared DHT metadata. The former feature-gated proof check was an unkeyed SHA-256 construction, did not bind its Merkle leaf to the submitted update, and did not verify a pinned RISC Zero receipt. The other proof endpoint treated proof-record existence as verification.

Containment is in [PR #6923](https://github.com/Luminous-Dynamics/mycelix/pull/6923). This document specifies the replacement; it does not re-enable the legacy functions.

## 3. Control-plane records

Use compact, schema-versioned records only. Candidate record types:

### FederationCharter

- federation ID and charter version/hash
- purpose, permitted task/model family and deployment scope
- participant admission requirements and delegated authorities
- privacy unit, adjacency, DP policy and cumulative budget ceiling (where applicable)
- allowed secure-aggregation protocol and threat profile
- minimum cohort/quorum and dropout requirements
- output/redistribution permissions, expiry, withdrawal and dispute policy
- responsible governance authorities and independent verifier requirements

### RoundManifest

- federation ID, monotonically increasing round ID and unpredictable round nonce
- model digest and model-family identifier
- charter hash and policy version
- data-plane runtime/protocol identifier and exact version
- secure-aggregation configuration digest and key epoch
- cohort commitment or privacy-preserving membership proof reference
- start/deadline/expiry and expected dropout/quorum bounds

### UpdateCommitment

- round manifest hash
- participant pseudonymous commitment (avoid a public stable identity unless necessary)
- commitment to canonical update bytes, model digest and training configuration
- proof/attestation reference and verifier/image identifier if used
- timestamp, expiry and replay-protection nonce
- privacy-accounting event reference (not a bare epsilon number)

### AggregateReleaseReceipt

- round and aggregate/model artifact digest
- secure-aggregation transcript commitment
- participating cohort/quorum and dropout summary
- aggregation method and version
- privacy accountant profile, protected unit, adjacency, delta and composed budget
- independent evaluation, group applicability and cluster-aware uncertainty report digests
- release authorization, distribution rights, limitations and rollback reference

Do not expose small cohort membership, timing, exact client counts or other operational metadata by default. Privacy review must include metadata inference, not only payload confidentiality.

## 4. Data-plane candidates and roles

| Candidate | Strengths to benchmark | Limits / questions for Mycelix |
|---|---|---|
| Flower SecAgg+ | Maintained research runtime, built-in secure aggregation workflow, dropout/reconstruction threshold controls and reproducible simulation/deployment modes | Validate its threat assumptions, dropout recovery, transcript binding, metadata leakage and interaction with robust aggregation; it does not itself establish DP or honest training |
| NVIDIA FLARE | Enterprise site policies, PKI/RBAC, audit, TLS/mTLS, DP/HE filters and confidential-computing support | Verify which controls are used in the selected deployment; TEE trust, attestation, hardware supply chain and operator assumptions remain part of the threat model |
| PRoVeFL (research comparator) | Multi-server, multi-key FHE design targeting privacy-preserving robust and verifiable aggregation | Treat as a research comparator, not a drop-in production dependency; reproduce security assumptions, implementation availability, scale, proof soundness and cost |

Initial recommendation: implement an adapter around Flower SecAgg+ for reproducible research, then compare the same Mycelix charter and release contract against NVIDIA FLARE as an enterprise runtime. Do not write a bespoke threshold-cryptography or masking protocol inside a Holochain zome.

## 5. Round protocol

1. **Authorize:** Mycelix validates a signed charter, participant role/capability, purpose, model family, privacy profile, round window and allowed runtime.
2. **Admit:** the data-plane runtime authenticates sites and establishes a key epoch. The DHT records only the charter/round/member commitment necessary for later verification.
3. **Train locally:** participant trains against locally held data. Data handling, clipping and optional local DP occur in the participant environment. The protocol names the protected unit (record, patient, device, site, or organization).
4. **Commit:** participant submits a commitment to the update and training context. The actual update travels only through the secure-aggregation transport.
5. **Aggregate:** secure aggregation reveals only the authorized aggregate, subject to its threshold/dropout assumptions. Mycelix stores transcript and aggregate commitments, not individual update payloads.
6. **Qualify:** independent evaluators test utility, adversarial integrity, privacy leakage, group/site applicability, calibration, selective risk and cluster-aware uncertainty.
7. **Release:** model distribution is authorized only when required receipts are present, current, correctly bound and within policy. Missing or stale evidence blocks release.
8. **Withdraw/revoke:** revoke future participation and rotate keys. Treat removal of learned influence from an existing model as a separate unlearning/retraining workflow with its own evidence; key revocation does not erase prior training influence.

## 6. Privacy and integrity are separate properties

- **Secure aggregation** aims to prevent the aggregator from inspecting individual updates; it does not, by itself, provide differential privacy for the released aggregate or prevent all inference from the final model.
- **Differential privacy** requires a declared protected unit, adjacency relation, clipping/sensitivity, noise mechanism, sampling model and correct composition accountant. A displayed epsilon without those facts is not a privacy guarantee.
- **Encryption in transit/at rest** protects channels/storage against some observers; it is not equivalent to secure aggregation if one server can decrypt each update.
- **Proof of execution** verifies a specific program execution against a pinned image/method identity and journal. It does not prove the dataset is truthful, representative, consented, unbiased, or clinically/operationally suitable.
- **Byzantine robustness** and **secure aggregation** can conflict: coordinate median, Krum and similar methods generally need per-client update visibility. A private robust protocol must compute its checks through MPC/FHE/TEE or an explicitly accepted multi-server trust assumption.
- **Reputation** is not proof of honest updates. New, rare, or outlier-but-honest participants must not be automatically excluded merely because their distributions differ from the majority.

## 7. Proof binding requirements

If RISC Zero is selected, the zome must verify a real receipt against a pinned Image ID/method ID. The public journal must bind:

- federation and round nonce
- model digest and model version
- exact canonical update commitment
- participant pseudonymous identity and key epoch
- training code/configuration digest and protocol version
- clipping/DP mechanism parameters and privacy event ID (where applicable)
- policy/charter hash and allowed purpose

Negative controls must reject wrong image, wrong model, wrong update, wrong participant, wrong round, wrong nonce, changed configuration, truncated receipt and malformed journal. Positive controls must accept independently generated valid receipts. Hash consistency alone is not proof of honest training.

## 8. Benchmark programme

### Matched systems baselines

- Local-only training
- Centralized training on a controlled benchmark copy (upper-bound reference, not an equal privacy comparator)
- FedAvg, FedProx, SCAFFOLD and the existing Mycelix aggregation pipeline
- coordinate median, trimmed mean, Krum/Multi-Krum, FLTrust and other selected robust baselines
- Flower SecAgg+ and NVIDIA FLARE secure-aggregation configurations
- PRoVeFL as a private/robust/verifiable research comparator
- FCPJS and GC-FCP for client-shift and overlapping-group uncertainty calibration

### Threat and heterogeneity matrix

- IID and non-IID label, feature, quantity and temporal skew
- held-out site, dataset, geography, time window and attack family
- honest outliers and rare-concept/minority cohorts
- sign-flip, model replacement, backdoor, adaptive poisoning, Sybil, collusion and replay
- coordinator equivocation, malicious server, client dropout, malformed shares, duplicate/overlapping unmask lists and key-epoch replay
- metadata inference, gradient reconstruction, membership inference and property inference
- client selection bias and participation/resource burden

Test attacker fractions as a sweep (for example 0–45%), not as an implied universal tolerance. Report the exact aggregation rule, dimension, heterogeneity, adversary coordination, quorum, dropout and sampling assumptions for every point.

### Required metrics

- mean, median, P10 and worst-site utility; macro-F1, AUPRC and false-positive rate at operational recall constraints for IDS
- group-conditional coverage, predictive set size, selective risk at matched action rates, calibration error and abstention rate
- honest-client false exclusion, minority-cohort degradation and convergence instability
- privacy epsilon/delta by protected unit, accountant/profile, attack success for reconstruction/membership/property inference
- secure aggregation success under dropout/collusion, transcripts verified, malformed-share rejection, and zero unauthorized DHT payload disclosures
- bytes/round, client/server CPU/GPU/memory, latency, energy, proof generation/verification cost and recovery time
- reproducibility: fixed seeds, split manifests, dataset/license digests, model/code/runtime hashes, protocol transcript commitments and independent reproduction

### Non-compensatory gates

1. Zero plaintext individual updates in public DHT records or link tags.
2. Zero accepted forged or mis-bound proof fixtures.
3. Zero unauthorized participant/purpose/model/output transitions in negative controls.
4. No privacy release without a verified accountant event and cumulative budget check.
5. No release for a cohort with stale, underpowered or failed applicability evidence; abstention/local review is a valid outcome.
6. Report clean-data cost and honest-outlier exclusion separately from adversarial robustness.

## 9. Initial implementation sequence

1. Keep the legacy submission paths fail-closed.
2. Define and validate the Rust control-plane manifest types and canonical serialization in a pure library before adding zome entry types.
3. Implement a Flower adapter with an explicit SecAgg+ transcript bridge and a conformance suite for charter/purpose/model/round/key-epoch binding.
4. Run the same charter and release conformance tests against an NVIDIA FLARE pilot adapter.
5. Add real RISC Zero receipt verification only after pinning the guest Image ID and producing positive/negative fixtures.
6. Reproduce FCPJS and GC-FCP on held-out sites and overlapping groups; preserve local calibration and abstention as safety fallbacks.
7. Integrate only when matched tests pass; no blanket Byzantine percentage or compliance claim should be inferred from synthetic/unit tests.

## 10. Current status and references

Current code containment: [PR #6923](https://github.com/Luminous-Dynamics/mycelix/pull/6923). Implementation tracking: [FL-DP-001](https://github.com/Luminous-Dynamics/mycelix/issues/6925).

- Flower SecAgg+ example, 1.46.0: https://flower.ai/docs/examples/flower-secure-aggregation.html
- Flower protocol explanation: https://flower.ai/docs/framework/1.46/en/explanation-ref-secure-aggregation-protocols.html
- NVIDIA FLARE security overview: https://nvflare.readthedocs.io/en/main/system_architecture/security_overview.html
- PRoVeFL preprint: https://arxiv.org/abs/2607.06612
- FCPJS, UAI/PMLR 337 (2026): https://proceedings.mlr.press/v337/shi26a.html
- GC-FCP, UAI/PMLR 337 (2026): https://proceedings.mlr.press/v337/wen26a.html

**Claim boundary:** This document is a proposed architecture and benchmark protocol. It is not an implementation, security certification, privacy guarantee, compliance determination, or SOTA result.

## 11. Public aggregate release is a separate security boundary

The legacy `reveal_aggregation` and convenience `run_and_reveal` paths published `AggregationReveal.result_data` and per-participant Shapley values to the shared DHT. A hash commitment proves byte consistency only. It does not establish a valid secure-aggregation transcript, minimum cohort size, correct DP composition, independent utility/applicability evaluation, or output distribution authority.

Both writers are disabled fail-closed in PR #6923, and the integrity zome rejects all new `AggregationReveal` entries until the release-receipt mechanism exists. The future `AggregateReleaseReceipt` must bind the round/model digest, transcript commitment, cohort/quorum evidence, privacy-accountant event and cumulative budget, independent evaluation/applicability evidence, distribution policy, expiry and rollback reference. Historical DHT reveals are not retroactively erased.


## 12. Competitive research baseline — checked 2026-12-16

### Flower 1.46.0 (stable, 2026-12-09)

The official release notes identify two relevant security changes: SecAgg+ clients reject reconstruction thresholds below two and reject duplicate/overlapping unmask lists before releasing shares; adaptive DP clipping was corrected so the clipping norm moves in the correct direction toward its configured target quantile. Mycelix's Flower adapter benchmark must include both conditions as regression cases rather than assume secure aggregation is safe by virtue of being enabled.

Source: https://preview.flower.ai/blog/2026-12-09-announcing-flower-1-46-release

### NVIDIA FLARE 2.9 security architecture

FLARE documents PKI/RBAC and per-site policies, TLS/mTLS, DP and homomorphic-encryption filter chains, correlated audit logging, unsafe-component detection, and confidential-computing integrations. Its confidential-computing documentation labels the feature a technical preview and makes guarantees deployment-/hardware-specific. We should benchmark site-local policy and audit interoperability, while recording the actual TEE/hardware trust and validation status for a selected deployment.

Sources:
- https://nvflare.readthedocs.io/en/main/system_architecture/security_overview.html
- https://nvflare.readthedocs.io/en/main/user_guide/confidential_computing/index.html

### PRoVeFL (arXiv preprint, 2026-07-07)

PRoVeFL is a research comparator for the privacy–robustness–verifiability problem. It uses multiple servers and multi-key fully homomorphic encryption to support encrypted updates and robust aggregation with a minimal honest-server assumption. The paper reports runtime improvements over prior Prio and ELSA approaches. Treat it as a preprint benchmark candidate—not a production dependency or a result we can claim to reproduce—until its assumptions, artifact, workloads, and measurements are independently checked.

Source: https://arxiv.org/abs/2607.06612

### FCPJS — UAI 2026, PMLR 337

FCPJS addresses joint covariate, label and conditional distribution shift across federated clients. It aggregates privacy-preserving sketches of nonconformity-score distributions and performs client-side importance-weighted calibration. The paper states approximate marginal coverage with finite-sample/sketch error and reports a 12.64% predictive-efficiency improvement over its strongest baseline across four heterogeneous benchmarks. Reproduce the actual algorithm and assumptions before adopting the reported number as a baseline.

Source: https://proceedings.mlr.press/v337/shi26a.html

### GC-FCP — UAI 2026, PMLR 337

GC-FCP targets group-conditional conformal guarantees for potentially overlapping groups using mergeable atom-stratified calibration coresets. This is directly relevant to site × attack-family × device-class and similar intersectional Mycelix applicability scopes. Its guarantees are for specified groups/target mixtures and should not be overstated as arbitrary conditional coverage for every subgroup.

Source: https://proceedings.mlr.press/v337/wen26a.html

### Consequence for Mycelix

The comparative edge cannot be “we have secure aggregation,” “we have a proof,” or “we have robust aggregation.” Current systems and research already address each of those components. Mycelix should demonstrate their composition into an independently verifiable institutional lifecycle: a negotiated charter, executable purpose restrictions, a secure data-plane transcript, verified computation binding, privacy-budget composition, group-/site-specific applicability, a qualified aggregate-release receipt, and auditable withdrawal/dispute semantics.
