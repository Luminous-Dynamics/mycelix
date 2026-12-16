// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Legacy HyperFeel gradient submission boundary.
//! Submission is fail-closed pending real proof verification and secure aggregation.

use federated_learning_integrity::*;
use hdk::prelude::*;

use sha2::Digest;

use mycelix_sdk::hyperfeel::HV16_BYTES;
use mycelix_sdk::matl::ProofOfGradientQuality;

use super::ensure_path;
use crate::auth::*;
use crate::config::*;
use crate::detection::*;
use crate::pipeline::get_or_create_reputation;
use crate::signals::Signal;

/// Legacy input shape. This endpoint rejects submissions until real proof verification and secure aggregation are integrated.
#[derive(Serialize, Deserialize, Debug)]
pub struct SubmitCompressedGradientInput {
    /// Node identifier
    pub node_id: String,
    /// Training round
    pub round: u32,
    /// HyperFeel compressed hypervector (2KB)
    pub hypervector: Vec<u8>,
    /// Untrusted legacy proof envelope; not a zkSTARK receipt.
    pub proof_bytes: Vec<u8>,
    /// Original gradient size (for verification)
    pub original_size: usize,
    /// Quality score from local training
    pub quality_score: f32,
    /// Number of training epochs
    pub epochs: u32,
    /// Learning rate used
    pub learning_rate: f32,
    /// Resource metrics
    pub cpu_usage: f32,
    pub memory_mb: f32,
    pub network_latency_ms: f32,
    /// Optional model architecture hash for version validation
    #[serde(default)]
    pub architecture_hash: Option<String>,
}

/// Response from compressed gradient submission
#[derive(Serialize, Deserialize, Debug)]
pub struct CompressedGradientResult {
    /// Action hash of stored gradient
    pub action_hash: ActionHash,
    /// Always false while this legacy endpoint is disabled.
    pub proof_verified: bool,
    /// Computed trust score
    pub trust_score: f32,
    /// Compression ratio achieved
    pub compression_ratio: f32,
}

/// Legacy HyperFeel-compressed gradient submission (disabled fail-closed).
///
/// This path does not currently provide a valid zkSTARK proof or secure-aggregation
/// confidentiality. It is retained for API compatibility and rejects before storing
/// participant updates in the public DHT.
#[hdk_extern]
pub fn submit_compressed_gradient(
    input: SubmitCompressedGradientInput,
) -> ExternResult<CompressedGradientResult> {
    // F-01: Validate node_id
    validate_node_id(&input.node_id)?;

    // H-02: Bind node_id to caller's AgentPubKey
    // This prevents impersonation: only the actual caller can submit gradients under their own ID
    let agent = agent_info()?.agent_initial_pubkey;
    let caller_id = agent.to_string();
    if input.node_id != caller_id {
        // H-02: node_id must match caller's AgentPubKey
        return Err(wasm_error!(WasmErrorInner::Guest(format!(
            "node_id must match caller's agent pubkey. Expected: {}, got: {}",
            caller_id, input.node_id
        ))));
    }

    // F-06: Check rate limit
    check_rate_limit("submit_gradient")?;

    // Validate hypervector size
    if input.hypervector.len() != HV16_BYTES {
        return Err(wasm_error!(WasmErrorInner::Guest(format!(
            "Invalid hypervector size: expected {} bytes, got {}",
            HV16_BYTES,
            input.hypervector.len()
        ))));
    }

    // Fail closed: the legacy envelope is not cryptographic proof verification.
    let proof_verified = verify_gradient_commitment(
        &input.proof_bytes,
        &input.node_id,
        input.round,
        input.epochs,
    );

    if !proof_verified {
        return Err(wasm_error!(WasmErrorInner::Guest(
            "Gradient proof verification is unavailable. The legacy Merkle/SHA-256 envelope is not a zkSTARK proof and is forgeable; submissions are rejected until a pinned receipt verifier is integrated and binds the proof to the exact submitted update.".to_string()
        )));
    }

    // ==========================================================================
    // BYZANTINE DETECTION: Run before storing gradient
    // ==========================================================================

    // Extract features for Byzantine detection
    let gradient_features = extract_compressed_gradient_features(&input)?;

    // Run hierarchical detection
    let (is_byzantine, detection_confidence) = run_byzantine_detection(&gradient_features);

    // Also check zkSTARK proof failure as Byzantine indicator
    let proof_byzantine = !proof_verified;
    let combined_is_byzantine = is_byzantine || proof_byzantine;
    let combined_confidence = if proof_byzantine {
        // Failed proof is high confidence Byzantine
        0.9_f32.max(detection_confidence)
    } else {
        detection_confidence
    };

    // If Byzantine detected with sufficient confidence, REJECT the gradient
    if combined_is_byzantine && combined_confidence >= BYZANTINE_REJECTION_THRESHOLD {
        // Compute evidence hash for audit trail
        let evidence_hash = compute_evidence_hash(&gradient_features, combined_confidence);

        // Record Byzantine behavior
        let detection_method = if proof_byzantine {
            "commitment_proof_failed"
        } else {
            "hierarchical_compressed"
        };

        record_byzantine_internal(
            &input.node_id,
            input.round,
            detection_method,
            combined_confidence,
            &evidence_hash,
        )?;

        // REJECT: Do not store the gradient
        return Err(wasm_error!(WasmErrorInner::Guest(format!(
            "Byzantine gradient detected and rejected: node={}, round={}, confidence={:.2}, proof_valid={}",
            input.node_id, input.round, combined_confidence, proof_verified
        ))));
    }

    // ==========================================================================
    // GRADIENT ACCEPTED: Store as normal
    // ==========================================================================

    // Compute trust score using PoGQ (use with_timestamp since SystemTime::now is unavailable in WASM)
    let pogq_ts = sys_time()?.0 as u64 / 1_000_000;
    let pogq = ProofOfGradientQuality::with_timestamp(
        input.quality_score as f64,
        0.9, // Default consistency (would come from temporal tracking)
        0.1, // Default entropy
        pogq_ts,
    );
    let reputation = get_or_create_reputation(&input.node_id)?;
    let trust_score = pogq.composite_score(reputation.reputation_score as f64) as f32;

    // Compute compression ratio
    let compression_ratio = input.original_size as f32 / HV16_BYTES as f32;

    // Create gradient hash from hypervector
    let mut hasher = sha2::Sha256::new();
    hasher.update(&input.hypervector);
    let gradient_hash = format!("{:x}", hasher.finalize());

    let timestamp = sys_time()?;
    let gradient = ModelGradient {
        node_id: input.node_id.clone(),
        round: input.round,
        gradient_hash,
        timestamp: timestamp.0 as i64 / 1_000_000,
        cpu_usage: input.cpu_usage,
        memory_mb: input.memory_mb,
        network_latency_ms: input.network_latency_ms,
        trust_score: Some(trust_score),
    };

    // Store gradient entry
    let action_hash = create_entry(&EntryTypes::ModelGradient(gradient.clone()))?;

    // Create links for indexing
    let round_path = Path::from(format!("round.{}", input.round));
    let round_entry_hash = ensure_path(round_path, LinkTypes::RoundToGradients)?;
    create_link(
        round_entry_hash,
        action_hash.clone(),
        LinkTypes::RoundToGradients,
        vec![],
    )?;

    let node_path = Path::from(format!("node.{}", input.node_id.clone()));
    let node_entry_hash = ensure_path(node_path, LinkTypes::NodeToGradients)?;
    create_link(
        node_entry_hash,
        action_hash.clone(),
        LinkTypes::NodeToGradients,
        vec![],
    )?;

    // Store hypervector as separate entry for aggregation
    store_hypervector(&input.node_id, input.round, &input.hypervector)?;

    // Emit signal
    emit_signal(Signal::GradientSubmitted {
        node_id: input.node_id,
        round: input.round,
        action_hash: action_hash.clone(),
        source: None,
        signature: None,
    })?;

    Ok(CompressedGradientResult {
        action_hash,
        proof_verified,
        trust_score,
        compression_ratio,
    })
}

/// Verify a gradient proof.
///
/// SECURITY: This Holochain zome does not currently link a cryptographic RISC Zero
/// receipt verifier or pin the guest Image ID. The previous "Merkle + HMAC" envelope
/// was not an HMAC (it was an unkeyed SHA-256 digest), did not bind the leaf to the
/// submitted HyperFeel bytes, and could be forged with a zero-length Merkle path.
///
/// Fail closed until a verifier checks a real receipt against a pinned Image ID and
/// the receipt journal binds at least the exact participant, round, model digest,
/// update commitment, training configuration, and protocol version.
///
/// C-03: unconditional fail-closed proof boundary; no feature flag accepts legacy envelopes.
///
/// C-03: unconditional fail-closed proof boundary; no feature flag accepts legacy envelopes.
pub(crate) fn verify_gradient_commitment(
    _proof_bytes: &[u8],
    _node_id: &str,
    _round: u32,
    _epochs: u32,
) -> bool {
    false
}

/// Holochain currently enforces a 1,000-byte maximum link tag.
///
/// HV16 is 2,048 bytes before the participant identifier is added, so it cannot
/// fit in a link tag. More importantly, link tags are public DHT metadata: raw
/// gradients must not be published there, even if a future representation fits.
///
/// This legacy plaintext path is deliberately disabled. The future data plane must
/// use an explicitly authorized secure-aggregation transport and publish only a
/// small, non-sensitive commitment/manifest to the DHT.
const MAX_HOLOCHAIN_LINK_TAG_BYTES: usize = 1_000;

fn hypervector_link_tag_size(node_id: &str, hypervector_size: usize) -> usize {
    node_id
        .as_bytes()
        .len()
        .saturating_add(1)
        .saturating_add(hypervector_size)
}

pub(crate) fn store_hypervector(node_id: &str, round: u32, hypervector: &[u8]) -> ExternResult<()> {
    let tag_size = hypervector_link_tag_size(node_id, hypervector.len());
    if tag_size > MAX_HOLOCHAIN_LINK_TAG_BYTES {
        return Err(wasm_error!(WasmErrorInner::Guest(format!(
            "HyperFeel payload cannot be stored in a Holochain link tag: {} bytes exceeds the {}-byte limit",
            tag_size, MAX_HOLOCHAIN_LINK_TAG_BYTES
        ))));
    }

    Err(wasm_error!(WasmErrorInner::Guest(format!(
        "Plaintext HyperFeel publication is disabled for round {}. Use an authorized secure-aggregation data plane and publish only a metadata commitment.",
        round
    ))))
}

/// Get all hypervectors for a round (for aggregation)
#[hdk_extern]
pub fn get_round_hypervectors(round: u32) -> ExternResult<Vec<(String, Vec<u8>)>> {
    let hv_path = Path::from(format!("hypervectors.{}", round));
    let hv_entry_hash = ensure_path(hv_path, LinkTypes::RoundToGradients)?;

    let links = get_links(
        LinkQuery::new(
            hv_entry_hash,
            LinkTypeFilter::single_type(0.into(), (LinkTypes::RoundToGradients as u8).into()),
        ),
        GetStrategy::default(),
    )?;

    let mut hypervectors = Vec::new();
    for link in links {
        let tag = link.tag.as_ref();
        if let Some(separator_pos) = tag.iter().position(|&b| b == 0) {
            let node_id = String::from_utf8_lossy(&tag[..separator_pos]).to_string();
            let hypervector = tag[separator_pos + 1..].to_vec();
            if hypervector.len() == HV16_BYTES {
                hypervectors.push((node_id, hypervector));
            }
        }
    }

    Ok(hypervectors)
}

/// Aggregate hypervectors for a round using majority voting
#[hdk_extern]
pub fn aggregate_round_hypervectors(round: u32) -> ExternResult<Vec<u8>> {
    let hypervectors = get_round_hypervectors(round)?;

    if hypervectors.is_empty() {
        return Err(wasm_error!(WasmErrorInner::Guest(
            "No hypervectors to aggregate".to_string()
        )));
    }

    if hypervectors.len() == 1 {
        return Ok(hypervectors[0].1.clone());
    }

    // Majority voting aggregation
    let n = hypervectors.len();
    let threshold = n / 2;

    let mut result = vec![0u8; HV16_BYTES];
    for byte_idx in 0..HV16_BYTES {
        let mut result_byte = 0u8;
        for bit_idx in 0..8 {
            let mask = 1u8 << (7 - bit_idx);
            let ones: usize = hypervectors
                .iter()
                .map(|(_, hv)| {
                    if hv.get(byte_idx).map_or(false, |&b| b & mask != 0) {
                        1
                    } else {
                        0
                    }
                })
                .sum();

            if ones > threshold {
                result_byte |= mask;
            }
        }
        result[byte_idx] = result_byte;
    }

    Ok(result)
}

/// Get per-agent semantic resonance score [0.0, 1.0].
///
/// Computes Hamming similarity between the agent's latest submitted
/// hypervector and the aggregated community hypervector for the most
/// recent round. High similarity = strong alignment with community consensus.
///
/// Used by the 8D Sovereign Profile (D6: Semantic Resonance).
#[hdk_extern]
pub fn get_agent_semantic_resonance(round: u32) -> ExternResult<f64> {
    let agent = agent_info()?.agent_initial_pubkey;
    let agent_id = agent.to_string();

    // Get all HVs for this round
    let all_hvs = get_round_hypervectors(round)?;
    if all_hvs.len() < 2 {
        return Ok(0.0); // Need at least 2 participants for resonance
    }

    // Find the agent's HV
    let agent_hv = all_hvs
        .iter()
        .find(|(id, _)| id == &agent_id)
        .map(|(_, hv)| hv.clone());

    let agent_hv = match agent_hv {
        Some(hv) => hv,
        None => return Ok(0.0), // Agent didn't participate
    };

    // Aggregate community HV (majority vote of all participants)
    let community_hv = aggregate_round_hypervectors(round)?;

    // Hamming similarity: matching bits / total bits
    let total_bits = (HV16_BYTES * 8) as f64;
    let matching_bits: u32 = agent_hv
        .iter()
        .zip(community_hv.iter())
        .map(|(a, b)| (!(a ^ b)).count_ones())
        .sum();

    let similarity = matching_bits as f64 / total_bits;

    // Map from [0.5, 1.0] range to [0.0, 1.0] (random = 0.5 → 0.0 score)
    let normalized = ((similarity - 0.5) * 2.0).clamp(0.0, 1.0);
    Ok(normalized)
}

#[cfg(test)]
mod fl_security_regression_tests {
    use super::*;
    use sha2::{Digest, Sha256};

    /// Reconstructs a proof accepted by the former feature-gated verifier:
    /// root == leaf, an empty Merkle path, and the public unkeyed SHA-256 binding.
    #[test]
    fn rejects_forgeable_legacy_merkle_envelope() {
        let node_id = "uhCAk-regression-participant";
        let round = 7u32;
        let epochs = 3u32;
        let root = [0x42u8; 32];

        let mut binder = Sha256::new();
        binder.update(root);
        binder.update(node_id.as_bytes());
        binder.update(round.to_le_bytes());
        binder.update(epochs.to_le_bytes());
        let public_binding = binder.finalize();

        let mut proof = Vec::with_capacity(97);
        proof.extend_from_slice(&root);
        proof.extend_from_slice(&public_binding);
        proof.extend_from_slice(&root);
        proof.push(0);

        assert!(!verify_gradient_commitment(&proof, node_id, round, epochs));
    }

    #[test]
    fn hv16_payload_cannot_fit_in_a_holochain_link_tag() {
        assert_eq!(HV16_BYTES, 2_048);
        let node_id = "uhCAk-regression-participant";
        let tag_size = hypervector_link_tag_size(node_id, HV16_BYTES);
        assert!(tag_size > MAX_HOLOCHAIN_LINK_TAG_BYTES);
    }

    #[test]
    fn malformed_or_empty_proofs_fail_closed() {
        assert!(!verify_gradient_commitment(&[], "participant", 1, 1));
        assert!(!verify_gradient_commitment(&[0u8; 96], "participant", 1, 1));
    }
}
