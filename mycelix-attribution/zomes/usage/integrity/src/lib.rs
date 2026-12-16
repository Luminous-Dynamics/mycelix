// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
use hdi::prelude::*;
use serde::{Deserialize, Serialize};

// ── Entry Types ──────────────────────────────────────────────────────

#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct Anchor(pub String);

#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum UsageType {
    DirectDependency,
    Transitive,
    InternalTooling,
    Production,
    Research,
}

#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum UsageScale {
    Small,
    Medium,
    Large,
    Enterprise,
}

/// Voluntary attestation that an entity uses a dependency.
/// Immutable — updates rejected in validation.
#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct UsageReceipt {
    pub id: String,
    pub dependency_id: String,
    pub user_did: String,
    pub organization: Option<String>,
    pub usage_type: UsageType,
    pub scale: Option<UsageScale>,
    pub version_range: Option<String>,
    pub context: Option<String>,
    pub attested_at: Timestamp,
}

/// ZK-STARK proof of usage without revealing scale.
/// Immutable — updates only allowed to set verified/verifier fields.
#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct UsageAttestation {
    pub id: String,
    pub dependency_id: String,
    pub user_did: String,
    pub witness_commitment: Vec<u8>,
    pub proof_bytes: Vec<u8>,
    pub verified: bool,
    pub generated_at: Timestamp,
    pub expires_at: Option<Timestamp>,
    pub verifier_pubkey: Option<Vec<u8>>,
    pub verifier_signature: Option<Vec<u8>>,
}

impl UsageAttestation {
    pub const MAX_PROOF_SIZE: usize = 500_000; // 500KB
}

// ── Entry & Link Enums ───────────────────────────────────────────────

#[hdk_entry_types]
#[unit_enum(UnitEntryTypes)]
pub enum EntryTypes {
    Anchor(Anchor),
    UsageReceipt(UsageReceipt),
    UsageAttestation(UsageAttestation),
}

#[hdk_link_types]
pub enum LinkTypes {
    DependencyToUsageReceipts,
    UserToUsageReceipts,
    DependencyToAttestations,
    UserToAttestations,
    PredecessorToAttestation,
    AllAttestations,
    UsageRateLimit,
}

// ── Pure Validation Functions ────────────────────────────────────────

/// Enforce that a `user_did` field is the committing agent's own DID. Pure
/// so it can be unit-tested without a full action. Applies to CREATE for
/// both UsageReceipt and UsageAttestation: both are always submitted by the
/// user about their own usage (no on-behalf-of path in the coordinator), so
/// binding unconditionally never rejects a legitimate creation.
///
/// NOTE (found, not yet fixed here): `validate_update_usage_attestation`'s
/// dispatch in `validate()` below unconditionally returns `Valid` for ANY
/// UsageAttestation update -- not just author, but ANY field, including
/// `verified`/`verifier_pubkey`/`verifier_signature` (the coordinator's own
/// `verify_usage_attestation` comment admits this: "the coordinator enforces
/// that only verified/verifier fields change", i.e. the real check lives
/// only in the bypassable coordinator). A correct fix needs
/// `must_get_action(original_action_hash)` to compare the update's author
/// against the ORIGINAL create's author, which needs a live DHT/conductor
/// to unit-test properly (a sweettest, not a pure fn) -- left as a flagged
/// follow-up rather than landing an unverified must_get-based change.
fn require_user_is_author(user_did: &str, author_did: &str) -> ValidateCallbackResult {
    if user_did != author_did {
        return ValidateCallbackResult::Invalid(format!(
            "user_did must be the committing agent (usage forgery). \
             Expected '{author_did}', got '{user_did}'"
        ));
    }
    ValidateCallbackResult::Valid
}

pub fn validate_create_usage_receipt(
    action: Create,
    receipt: UsageReceipt,
) -> ExternResult<ValidateCallbackResult> {
    if receipt.id.is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "Usage receipt id must not be empty".into(),
        ));
    }
    if receipt.dependency_id.is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "dependency_id must not be empty".into(),
        ));
    }
    if !receipt.user_did.starts_with("did:") {
        return Ok(ValidateCallbackResult::Invalid(
            "user_did must start with 'did:'".into(),
        ));
    }
    let author_did = format!("did:mycelix:{}", action.author);
    if let ValidateCallbackResult::Invalid(msg) =
        require_user_is_author(&receipt.user_did, &author_did)
    {
        return Ok(ValidateCallbackResult::Invalid(msg));
    }
    if let Some(ref ctx) = receipt.context {
        if ctx.len() > 1000 {
            return Ok(ValidateCallbackResult::Invalid(
                "context must be at most 1000 characters".into(),
            ));
        }
    }
    Ok(ValidateCallbackResult::Valid)
}

pub fn validate_create_usage_attestation(
    action: Create,
    att: UsageAttestation,
) -> ExternResult<ValidateCallbackResult> {
    if att.id.is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "Attestation id must not be empty".into(),
        ));
    }
    if att.dependency_id.is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "dependency_id must not be empty".into(),
        ));
    }
    if !att.user_did.starts_with("did:") {
        return Ok(ValidateCallbackResult::Invalid(
            "user_did must start with 'did:'".into(),
        ));
    }
    let author_did = format!("did:mycelix:{}", action.author);
    if let ValidateCallbackResult::Invalid(msg) = require_user_is_author(&att.user_did, &author_did)
    {
        return Ok(ValidateCallbackResult::Invalid(msg));
    }
    if att.verified || att.verifier_pubkey.is_some() || att.verifier_signature.is_some() {
        return Ok(ValidateCallbackResult::Invalid(
            "New usage attestations must be unverified and contain no verifier metadata".into(),
        ));
    }
    if att.witness_commitment.len() != 32 {
        return Ok(ValidateCallbackResult::Invalid(
            "witness_commitment must be exactly 32 bytes (Blake3)".into(),
        ));
    }
    if att.proof_bytes.is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "proof_bytes must not be empty".into(),
        ));
    }
    if att.proof_bytes.len() > UsageAttestation::MAX_PROOF_SIZE {
        return Ok(ValidateCallbackResult::Invalid(format!(
            "proof_bytes must be at most {} bytes",
            UsageAttestation::MAX_PROOF_SIZE
        )));
    }
    if let Some(ref pk) = att.verifier_pubkey {
        if pk.len() != 32 {
            return Ok(ValidateCallbackResult::Invalid(
                "verifier_pubkey must be exactly 32 bytes (Ed25519)".into(),
            ));
        }
    }
    if let Some(ref sig) = att.verifier_signature {
        if sig.len() != 64 {
            return Ok(ValidateCallbackResult::Invalid(
                "verifier_signature must be exactly 64 bytes".into(),
            ));
        }
    }
    Ok(ValidateCallbackResult::Valid)
}

/// Validate the only permitted UsageAttestation update transition.
///
/// The source assertion and proof material are immutable. The original author
/// may attach one verifier result to an unverified predecessor. This function
/// deliberately does not establish that the supplied verifier key is trusted
/// or that its signature is cryptographically valid; that verifier-admission
/// contract is a separate outstanding requirement.
fn validate_usage_attestation_update(
    original_author: &AgentPubKey,
    update_author: &AgentPubKey,
    original: &UsageAttestation,
    updated: &UsageAttestation,
) -> ValidateCallbackResult {
    if original_author != update_author {
        return ValidateCallbackResult::Invalid(
            "Only the original attestation author may attach verification metadata".into(),
        );
    }

    if original.verified
        || original.verifier_pubkey.is_some()
        || original.verifier_signature.is_some()
    {
        return ValidateCallbackResult::Invalid(
            "UsageAttestation already has verification metadata".into(),
        );
    }

    if original.id != updated.id
        || original.dependency_id != updated.dependency_id
        || original.user_did != updated.user_did
        || original.witness_commitment != updated.witness_commitment
        || original.proof_bytes != updated.proof_bytes
        || original.generated_at != updated.generated_at
        || original.expires_at != updated.expires_at
    {
        return ValidateCallbackResult::Invalid(
            "UsageAttestation identity, proof, and lifetime fields are immutable".into(),
        );
    }

    if !updated.verified {
        return ValidateCallbackResult::Invalid(
            "UsageAttestation verification transition must set verified=true".into(),
        );
    }

    match (&updated.verifier_pubkey, &updated.verifier_signature) {
        (Some(public_key), Some(signature))
            if public_key.len() == 32 && signature.len() == 64 =>
        {
            ValidateCallbackResult::Valid
        }
        (Some(public_key), Some(signature)) => ValidateCallbackResult::Invalid(format!(
            "Verifier metadata has invalid lengths: public key {} bytes (expected 32), signature {} bytes (expected 64)",
            public_key.len(),
            signature.len()
        )),
        _ => ValidateCallbackResult::Invalid(
            "Verifier public key and signature must be supplied together".into(),
        ),
    }
}

// ── HDI Validation Callback ──────────────────────────────────────────

#[hdk_extern]
pub fn validate(op: Op) -> ExternResult<ValidateCallbackResult> {
    match op.flattened::<EntryTypes, LinkTypes>()? {
        FlatOp::StoreEntry(store_entry) => match store_entry {
            OpEntry::CreateEntry { app_entry, action } => match app_entry {
                EntryTypes::Anchor(_) => Ok(ValidateCallbackResult::Valid),
                EntryTypes::UsageReceipt(receipt) => validate_create_usage_receipt(action, receipt),
                EntryTypes::UsageAttestation(att) => validate_create_usage_attestation(action, att),
            },
            OpEntry::UpdateEntry {
                app_entry,
                action,
                original_action_hash,
                original_entry_hash: _,
            } => match app_entry {
                EntryTypes::Anchor(_) => Ok(ValidateCallbackResult::Valid),
                EntryTypes::UsageReceipt(_) => Ok(ValidateCallbackResult::Invalid(
                    "Usage receipts are immutable and cannot be updated".into(),
                )),
                EntryTypes::UsageAttestation(updated) => {
                    // DHT peers must enforce the transition. Coordinator-only
                    // checks are bypassable by a peer with a different coordinator.
                    let original_record = must_get_valid_record(original_action_hash)?;
                    let original_att: Option<UsageAttestation> =
                        original_record.entry().to_app_option()?;
                    let Some(original_att) = original_att else {
                        return Ok(ValidateCallbackResult::Invalid(
                            "UsageAttestation update must reference an existing UsageAttestation".into(),
                        ));
                    };
                    Ok(validate_usage_attestation_update(
                        original_record.action().author(),
                        &action.author,
                        &original_att,
                        &updated,
                    ))
                }
            },
            _ => Ok(ValidateCallbackResult::Valid),
        },
        FlatOp::RegisterCreateLink {
            link_type,
            base_address: _,
            target_address: _,
            tag: _,
            action: _,
        } => match link_type {
            LinkTypes::DependencyToUsageReceipts
            | LinkTypes::UserToUsageReceipts
            | LinkTypes::DependencyToAttestations
            | LinkTypes::UserToAttestations
            | LinkTypes::PredecessorToAttestation
            | LinkTypes::AllAttestations
            | LinkTypes::UsageRateLimit => Ok(ValidateCallbackResult::Valid),
        },
        FlatOp::RegisterDeleteLink {
            link_type,
            original_action: _,
            base_address: _,
            target_address: _,
            tag: _,
            action: _,
        } => match link_type {
            LinkTypes::DependencyToUsageReceipts
            | LinkTypes::UserToUsageReceipts
            | LinkTypes::DependencyToAttestations
            | LinkTypes::UserToAttestations
            | LinkTypes::PredecessorToAttestation
            | LinkTypes::AllAttestations
            | LinkTypes::UsageRateLimit => Ok(ValidateCallbackResult::Valid),
        },
        FlatOp::StoreRecord(_)
        | FlatOp::RegisterAgentActivity(_)
        | FlatOp::RegisterUpdate(_)
        | FlatOp::RegisterDelete(_) => Ok(ValidateCallbackResult::Valid),
    }
}

// ── Unit Tests ───────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    fn test_action() -> Create {
        Create {
            author: AgentPubKey::from_raw_36(vec![0u8; 36]),
            timestamp: Timestamp::from_micros(0),
            action_seq: 0,
            prev_action: ActionHash::from_raw_36(vec![0u8; 36]),
            entry_type: EntryType::App(AppEntryDef::new(
                EntryDefIndex::from(0),
                0.into(),
                EntryVisibility::Public,
            )),
            entry_hash: EntryHash::from_raw_36(vec![0u8; 36]),
            weight: Default::default(),
        }
    }

    /// The DID that matches `test_action()`'s author -- valid_receipt() and
    /// valid_attestation() use this so the new author-binding check passes
    /// for the "otherwise valid" baseline case; forgery tests explicitly use
    /// a DIFFERENT DID instead.
    fn test_author_did() -> String {
        format!("did:mycelix:{}", test_action().author)
    }

    fn valid_receipt() -> UsageReceipt {
        UsageReceipt {
            id: "usage-001".into(),
            dependency_id: "crate:serde:1.0".into(),
            user_did: test_author_did(),
            organization: Some("Acme Corp".into()),
            usage_type: UsageType::Production,
            scale: Some(UsageScale::Enterprise),
            version_range: Some(">=1.0.200".into()),
            context: Some("Core serialization layer".into()),
            attested_at: Timestamp::from_micros(0),
        }
    }

    fn valid_attestation() -> UsageAttestation {
        UsageAttestation {
            id: "attest-001".into(),
            dependency_id: "crate:serde:1.0".into(),
            user_did: test_author_did(),
            witness_commitment: vec![0xAB; 32],
            proof_bytes: vec![0x01; 128],
            verified: false,
            generated_at: Timestamp::from_micros(0),
            expires_at: None,
            verifier_pubkey: None,
            verifier_signature: None,
        }
    }

    // ── UsageReceipt tests ───────────────────────────────────────────

    #[test]
    fn test_valid_receipt() {
        let result = validate_create_usage_receipt(test_action(), valid_receipt()).unwrap();
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    #[test]
    fn test_empty_receipt_id_rejected() {
        let mut r = valid_receipt();
        r.id = String::new();
        let result = validate_create_usage_receipt(test_action(), r).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_invalid_user_did_rejected() {
        let mut r = valid_receipt();
        r.user_did = "not-did".into();
        let result = validate_create_usage_receipt(test_action(), r).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_context_too_long_rejected() {
        let mut r = valid_receipt();
        r.context = Some("x".repeat(1001));
        let result = validate_create_usage_receipt(test_action(), r).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    // ── UsageAttestation tests ───────────────────────────────────────

    #[test]
    fn test_valid_attestation() {
        let result = validate_create_usage_attestation(test_action(), valid_attestation()).unwrap();
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    #[test]
    fn test_wrong_commitment_size_rejected() {
        let mut a = valid_attestation();
        a.witness_commitment = vec![0xAB; 16]; // not 32
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_empty_proof_rejected() {
        let mut a = valid_attestation();
        a.proof_bytes = vec![];
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_oversized_proof_rejected() {
        let mut a = valid_attestation();
        a.proof_bytes = vec![0x01; 500_001];
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_invalid_verifier_pubkey_size() {
        let mut a = valid_attestation();
        a.verifier_pubkey = Some(vec![0u8; 33]); // not 32
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_invalid_verifier_signature_size() {
        let mut a = valid_attestation();
        a.verifier_signature = Some(vec![0u8; 63]); // not 64
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_proof_boundary_500kb() {
        // Exactly 500KB should be valid
        let mut a = valid_attestation();
        a.proof_bytes = vec![0x01; 500_000];
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    #[test]
    fn test_proof_boundary_500kb_plus_one() {
        // 500KB + 1 byte should be rejected
        let mut a = valid_attestation();
        a.proof_bytes = vec![0x01; 500_001];
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_commitment_31_bytes_rejected() {
        let mut a = valid_attestation();
        a.witness_commitment = vec![0xAB; 31];
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_commitment_33_bytes_rejected() {
        let mut a = valid_attestation();
        a.witness_commitment = vec![0xAB; 33];
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_context_exactly_1000_chars_valid() {
        let mut r = valid_receipt();
        r.context = Some("x".repeat(1000));
        let result = validate_create_usage_receipt(test_action(), r).unwrap();
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    #[test]
    fn test_empty_dependency_id_receipt_rejected() {
        let mut r = valid_receipt();
        r.dependency_id = String::new();
        let result = validate_create_usage_receipt(test_action(), r).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_usage_types_roundtrip() {
        let types = vec![
            UsageType::DirectDependency,
            UsageType::Transitive,
            UsageType::InternalTooling,
            UsageType::Production,
            UsageType::Research,
        ];
        for ut in types {
            let json = serde_json::to_string(&ut).unwrap();
            let back: UsageType = serde_json::from_str(&json).unwrap();
            assert_eq!(ut, back);
        }
    }

    #[test]
    fn test_usage_scale_roundtrip() {
        let scales = vec![
            UsageScale::Small,
            UsageScale::Medium,
            UsageScale::Large,
            UsageScale::Enterprise,
        ];
        for s in scales {
            let json = serde_json::to_string(&s).unwrap();
            let back: UsageScale = serde_json::from_str(&json).unwrap();
            assert_eq!(s, back);
        }
    }

    #[test]
    fn test_max_proof_size_constant() {
        assert_eq!(UsageAttestation::MAX_PROOF_SIZE, 500_000);
    }

    // ── Receipt edge cases ──────────────────────────────────────────

    #[test]
    fn test_receipt_none_context_valid() {
        let mut r = valid_receipt();
        r.context = None;
        let result = validate_create_usage_receipt(test_action(), r).unwrap();
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    #[test]
    fn test_receipt_none_organization_valid() {
        let mut r = valid_receipt();
        r.organization = None;
        r.scale = None;
        r.version_range = None;
        let result = validate_create_usage_receipt(test_action(), r).unwrap();
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    // ── Attestation edge cases ──────────────────────────────────────

    #[test]
    fn test_attestation_empty_dependency_id_rejected() {
        let mut a = valid_attestation();
        a.dependency_id = String::new();
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_attestation_invalid_user_did_rejected() {
        let mut a = valid_attestation();
        a.user_did = "not-a-did".into();
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_attestation_empty_id_rejected() {
        let mut a = valid_attestation();
        a.id = String::new();
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_attestation_valid_verifier_fields() {
        let mut a = valid_attestation();
        a.verifier_pubkey = Some(vec![0u8; 32]);
        a.verifier_signature = Some(vec![0u8; 64]);
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    #[test]
    fn test_attestation_with_expiry_valid() {
        let mut a = valid_attestation();
        a.expires_at = Some(Timestamp::from_micros(0));
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    // ── UsageReceipt serde ──────────────────────────────────────────

    #[test]
    fn test_usage_receipt_serde_roundtrip() {
        let r = valid_receipt();
        let json = serde_json::to_string(&r).unwrap();
        let back: UsageReceipt = serde_json::from_str(&json).unwrap();
        assert_eq!(r.id, back.id);
        assert_eq!(r.dependency_id, back.dependency_id);
        assert_eq!(r.usage_type, back.usage_type);
    }

    #[test]
    fn test_usage_attestation_serde_roundtrip() {
        let a = valid_attestation();
        let json = serde_json::to_string(&a).unwrap();
        let back: UsageAttestation = serde_json::from_str(&json).unwrap();
        assert_eq!(a.id, back.id);
        assert_eq!(a.dependency_id, back.dependency_id);
        assert_eq!(a.witness_commitment, back.witness_commitment);
        assert_eq!(a.verified, back.verified);
    }

    #[test]
    fn test_anchor_serde_roundtrip() {
        let anchor = Anchor("test".into());
        let json = serde_json::to_string(&anchor).unwrap();
        let back: Anchor = serde_json::from_str(&json).unwrap();
        assert_eq!(anchor, back);
    }

    // ── Proof size exactly 1 byte (minimum) ─────────────────────────

    #[test]
    fn test_proof_minimum_1_byte_valid() {
        let mut a = valid_attestation();
        a.proof_bytes = vec![0x01];
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    // ── Author-binding (P0) tests ────────────────────────────────────

    #[test]
    fn test_usage_receipt_forgery_rejected() {
        // The P0 case: an agent commits a usage receipt claiming a
        // DIFFERENT user_did than their own -- must be rejected (usage
        // forgery / false adoption metrics).
        let mut r = valid_receipt();
        r.user_did = "did:mycelix:someone-else-entirely".into();
        let result = validate_create_usage_receipt(test_action(), r).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_usage_attestation_forgery_rejected() {
        // Same forgery check for attestations: user_did must match the
        // committing agent.
        let mut a = valid_attestation();
        a.user_did = "did:mycelix:someone-else-entirely".into();
        let result = validate_create_usage_attestation(test_action(), a).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    fn verified_update(original: &UsageAttestation) -> UsageAttestation {
        let mut updated = original.clone();
        updated.verified = true;
        updated.verifier_pubkey = Some(vec![0x42; 32]);
        updated.verifier_signature = Some(vec![0x99; 64]);
        updated
    }

    #[test]
    fn test_new_attestation_cannot_claim_preverified_state() {
        let mut att = valid_attestation();
        att.verified = true;
        att.verifier_pubkey = Some(vec![0x42; 32]);
        att.verifier_signature = Some(vec![0x99; 64]);
        let result = validate_create_usage_attestation(test_action(), att).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_new_attestation_cannot_include_partial_verifier_metadata() {
        let mut att = valid_attestation();
        att.verifier_pubkey = Some(vec![0x42; 32]);
        let result = validate_create_usage_attestation(test_action(), att).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_valid_verification_transition_is_accepted() {
        let original = valid_attestation();
        let updated = verified_update(&original);
        let author = test_action().author;
        assert_eq!(
            validate_usage_attestation_update(&author, &author, &original, &updated),
            ValidateCallbackResult::Valid
        );
    }

    #[test]
    fn test_usage_attestation_update_requires_original_author() {
        let original = valid_attestation();
        let updated = verified_update(&original);
        let original_author = test_action().author;
        let other_author = AgentPubKey::from_raw_36(vec![1u8; 36]);
        assert!(matches!(
            validate_usage_attestation_update(
                &original_author,
                &other_author,
                &original,
                &updated
            ),
            ValidateCallbackResult::Invalid(_)
        ));
    }

    #[test]
    fn test_update_cannot_change_attestation_id() {
        let original = valid_attestation();
        let mut updated = verified_update(&original);
        updated.id.push_str("-substituted");
        let author = test_action().author;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &updated), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_cannot_change_dependency_id() {
        let original = valid_attestation();
        let mut updated = verified_update(&original);
        updated.dependency_id.push_str("-substituted");
        let author = test_action().author;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &updated), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_cannot_change_user_did() {
        let original = valid_attestation();
        let mut updated = verified_update(&original);
        updated.user_did.push_str("-substituted");
        let author = test_action().author;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &updated), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_cannot_change_witness_commitment() {
        let original = valid_attestation();
        let mut updated = verified_update(&original);
        updated.witness_commitment[0] ^= 0xff;
        let author = test_action().author;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &updated), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_cannot_change_proof_bytes() {
        let original = valid_attestation();
        let mut updated = verified_update(&original);
        updated.proof_bytes[0] ^= 0xff;
        let author = test_action().author;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &updated), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_cannot_change_generated_at() {
        let original = valid_attestation();
        let mut updated = verified_update(&original);
        updated.generated_at = Timestamp::from_micros(1);
        let author = test_action().author;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &updated), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_cannot_change_expires_at() {
        let original = valid_attestation();
        let mut updated = verified_update(&original);
        updated.expires_at = Some(Timestamp::from_micros(1));
        let author = test_action().author;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &updated), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_cannot_leave_verified_false() {
        let original = valid_attestation();
        let mut updated = verified_update(&original);
        updated.verified = false;
        let author = test_action().author;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &updated), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_requires_both_verifier_fields() {
        let original = valid_attestation();
        let author = test_action().author;

        let mut missing_key = verified_update(&original);
        missing_key.verifier_pubkey = None;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &missing_key), ValidateCallbackResult::Invalid(_)));

        let mut missing_signature = verified_update(&original);
        missing_signature.verifier_signature = None;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &missing_signature), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_rejects_invalid_verifier_field_lengths() {
        let original = valid_attestation();
        let author = test_action().author;

        let mut bad_key = verified_update(&original);
        bad_key.verifier_pubkey = Some(vec![0x42; 31]);
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &bad_key), ValidateCallbackResult::Invalid(_)));

        let mut bad_signature = verified_update(&original);
        bad_signature.verifier_signature = Some(vec![0x99; 63]);
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &bad_signature), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_update_rejects_preverified_original() {
        let mut original = valid_attestation();
        original.verified = true;
        original.verifier_pubkey = Some(vec![0x42; 32]);
        original.verifier_signature = Some(vec![0x99; 64]);
        let updated = verified_update(&original);
        let author = test_action().author;
        assert!(matches!(validate_usage_attestation_update(&author, &author, &original, &updated), ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn test_require_user_is_author_helper() {
        let me = "did:mycelix:uhCAkSELF";
        let victim = "did:mycelix:uhCAkVICTIM";
        assert!(matches!(
            require_user_is_author(me, me),
            ValidateCallbackResult::Valid
        ));
        assert!(matches!(
            require_user_is_author(victim, me),
            ValidateCallbackResult::Invalid(_)
        ));
    }
}
