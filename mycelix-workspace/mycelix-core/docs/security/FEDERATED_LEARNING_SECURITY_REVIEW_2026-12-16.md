# Federated Learning Security Review — 2026-12-16

**Scope:** Holochain FL coordinator, integrity zome, proof submission path, HyperFeel update publication, aggregate release/reveal paths, and current API claims.  
**Repository base:** `main` at `85e00d2a225169e878032b14357f43b723dd4657`.  
**Status:** Source-level security review with fail-closed containment. The final synchronized source-code head `810e2ced0efccd796015de6798a56b9f5308ed5c` passed the read-only GitHub Actions run on 2026-12-16: changed-hunk Rustfmt (12 Rust files), native FL workspace tests (coordinator 62/62; integrity 24/24), `--features zkstark` coordinator tests (62/62), release `wasm32-unknown-unknown` build, and committed-lockfile cleanliness. Run: https://github.com/Luminous-Dynamics/mycelix/actions/runs/49712580441. Later updates to this review document do not modify Rust source or workflow. Holochain multi-agent runtime tests, secure-aggregation deployment, and independent external audit remain outstanding.

## Executive finding

The current compressed-gradient/proof paths do not establish the privacy or proof guarantees described in some older status material. The risky paths are now disabled fail-closed in this branch. This is a containment change, not a completed secure-aggregation implementation.

## Findings

### FL-SEC-001 — Feature-gated “proof” is forgeable

In `coordinator/src/hyperfeel.rs`, the former `verify_gradient_commitment` implementation:

- Called `SHA256(root || node_id || round || epochs)` an HMAC, but uses no secret key. It is an unkeyed public hash.
- Verifies Merkle membership of a caller-supplied leaf against a caller-supplied root, but does not bind that leaf to the submitted `input.hypervector`.
- Does not verify a RISC Zero receipt, pin an Image ID, or validate a proof journal against the update being submitted.

A concrete negative-control construction is 97 bytes: choose any 32-byte value for both root and leaf, compute the public digest over root + participant + round + epochs, and set the Merkle path length to zero. The former feature-gated implementation accepts this shape. The new regression test recreates the construction and requires rejection.

**Containment:** `verify_gradient_commitment` now always returns false. The `zkstark` cargo feature is explicitly documented as reserved and does not enable proof acceptance.

### FL-SEC-002 — Proof-record existence is treated as verification

The former `submit_gradient_with_proof` path searched for a `GradientProof` entry/link and delegated to gradient submission when a matching record existed. It did not cryptographically verify the receipt. The integrity validator checks structural fields; an entry's existence or a caller-supplied `verified` field is not proof validity.

**Containment:** this endpoint now rejects until an actual verifier checks a receipt against a pinned program/image identity and exact public inputs.

### FL-SEC-003 — Raw HyperFeel bytes are placed in a public link tag

The former `store_hypervector` encoded participant ID + separator + HV16 bytes in a Holochain link tag. HV16 is 2,048 bytes before the identifier. Holochain's current documented link-tag limit is 1,000 bytes. This is both a size error and an unsafe data-classification choice.

Holochain documentation distinguishes private source-chain entries from public entries replicated through the shared DHT; links and their tags are DHT metadata. Compression is not encryption.

**Containment:** plaintext HyperFeel publication through this legacy path is disabled. The read APIs may still encounter historical data; this patch does not retroactively erase prior public records.

## Required architecture before re-enabling learning submissions

1. **Separate control plane from data plane.** Mycelix DHT should contain authorization, round/model identifiers, compact commitments, protocol version, policy receipts, and aggregate release evidence—not per-participant plaintext updates.
2. **Use an established secure-aggregation protocol.** Select and benchmark a maintained implementation (e.g. Flower SecAgg+ or a FLARE secure-aggregation path) under an explicit dropout, collusion, and adversary model. Do not invent encryption or threshold cryptography inside a zome.
3. **Define payload confidentiality precisely.** Specify who can decrypt what, when, under which quorum, and what happens after participant withdrawal or key revocation. “Encrypted at rest” is not equivalent to secure aggregation.
4. **Verify real computation receipts.** Integrate RISC Zero (or another selected proof system) only when the verifier is linked and checks a pinned Image ID / method ID. The public journal must bind the exact model digest, update commitment, participant identity, round, training configuration, and protocol version. A hash commitment alone proves consistency, not honest training.
5. **Make release qualification independent.** A model release must include privacy accounting, adversarial evaluation, cohort applicability, cluster-aware uncertainty, lineage, and explicit limitations. Missing evidence blocks release.

## Benchmark gates

| Track | Minimum evidence |
|---|---|
| Proof soundness | 0 accepted forged, truncated, wrong-image, wrong-round, wrong-model, wrong-update, or wrong-participant proof fixtures; independent verifier implementation |
| Proof completeness | All valid receipts in pinned positive fixtures accepted; record false-rejection rate |
| Data publication | 0 plaintext individual updates in public DHT; every public link tag <= 1,000 bytes |
| Privacy | State privacy unit and adjacency; publish epsilon/delta/accountant profile; test reconstruction and membership inference |
| Secure aggregation | Test dropout, collusion, malformed shares, replay, coordinator equivocation, and malicious clients under stated protocol assumptions |
| Robust learning | 0–45% adversary sweep only as an experiment; report method-specific valid tolerance, false exclusion of honest outliers, and clean-data cost |
| Generalization | Held-out sites, datasets, time windows, and attack families; mean/P10/worst-site risk |
| Reproducibility | Fixed seeds, exact data manifests, pinned code/model/runtime digests, independent rerun |

No universal Byzantine threshold is claimed. Any stated tolerance must be bound to the aggregation method, data heterogeneity, attack class, participant-selection model, and quorum assumptions.

## References

- Holochain, *Working With Data*: https://developer.holochain.org/build/working-with-data/
- Holochain, *The DHT*: https://developer.holochain.org/concepts/4_dht/
- Holochain source, `MAX_TAG_SIZE = 1000`: https://docs.rs/holochain/latest/src/holochain/core/sys_validate.rs.html
- RISC Zero, receipt verification: https://dev.risczero.com/proof-system/
- Flower, secure aggregation: https://flower.ai/docs/framework/

## Claim boundary

This PR is a fail-closed security correction. It does **not** implement encrypted gradient transport, secure aggregation, a RISC Zero receipt verifier in the zome, formal privacy accounting for this coordinator, or a production deployment. The legacy endpoints will reject submissions until those capabilities are implemented and tested.


### FL-SEC-004 — Aggregate output is published without a release-privacy gate

The legacy `reveal_aggregation` coordinator endpoint stored `AggregationReveal.result_data` and `shapley_values_json` as public DHT entry content after checking validator membership, a prior byte commitment, and the round window. The convenience `run_and_reveal` pipeline path created the same public entry directly, bypassing the explicit commit/reveal validation.

A byte commitment proves that revealed bytes match a prior commitment; it does not prove that those bytes are the output of a valid secure-aggregation transcript, that the participant cohort is large enough, that differential privacy was correctly applied/accounted, that the aggregation was performed correctly, or that the output is authorized for public distribution. Aggregate output can still disclose sensitive information for small or manipulated cohorts, and per-participant Shapley values are themselves attribution metadata.

**Containment:** both public writers, `reveal_aggregation` and `run_and_reveal`, now reject until an independently qualified `AggregateReleaseReceipt` exists. The integrity-zome validator also rejects all new `AggregationReveal` entries as a defense-in-depth invariant, so a future coordinator writer cannot bypass the release gate. Historical reveals remain readable; this change does not erase previously published DHT records.
