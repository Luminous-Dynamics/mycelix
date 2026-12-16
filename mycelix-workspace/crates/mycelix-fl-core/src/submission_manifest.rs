// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Metadata-only federated-learning submission manifests.
//!
//! A manifest is a public control-plane record. It binds a participant-scoped
//! reference to one federation round, model, update commitment, training
//! configuration, privacy receipt, charter, backend protocol, runtime, and key
//! epoch. It deliberately contains no gradient, hypervector, mask, secret
//! share, encryption key, or transport payload.
//!
//! # Canonical encoding
//!
//! canonical_bytes is a versioned binary encoding, not JSON or a Serde wire
//! format. Fields are written in the exact order documented in that method;
//! integers are unsigned big-endian, digests are exactly 32 bytes, and text
//! fields are ASCII tokens prefixed by a two-byte big-endian length. The
//! domain-separation prefix is part of the encoded bytes. Do not change this
//! layout without incrementing MANIFEST_SCHEMA_VERSION.
//!
//! # Security boundary
//!
//! validate checks structural validity only. It does not authenticate the
//! submitter, prove federation membership or consent, verify a privacy
//! accountant, establish that update_commitment is hiding, validate a
//! secure-aggregation transcript, or authorize model release. Those checks
//! belong to independent authority, protocol, and release-evidence gates.
//!
//! In particular, participant_ref must be a federation-scoped pseudonymous
//! reference, not a raw AgentPubKey or a globally reusable hash. The
//! update_commitment must be a hiding, protocol-defined commitment to the
//! secure-aggregation transcript; an unkeyed hash of a low-entropy plaintext
//! update can enable guessing attacks. A manifest and its digest are not
//! signatures or proof of execution.

use serde::{Deserialize, Serialize};
use sha2::{Digest as ShaDigest, Sha256};
use thiserror::Error;

/// Current metadata manifest schema version.
pub const MANIFEST_SCHEMA_VERSION: u16 = 1;

/// Maximum UTF-8/ASCII token length accepted for each identifier field.
pub const MAX_IDENTIFIER_BYTES: usize = 64;

/// Upper bound for the canonical representation, including the domain prefix.
pub const MAX_CANONICAL_BYTES: usize = 768;

/// Domain separation prevents this digest from being confused with another
/// SHA-256 use elsewhere in Mycelix.
const CANONICAL_DOMAIN_SEPARATOR: &[u8] = b"mycelix.fl.gradient-submission-manifest.v1\0";

/// A fixed-width SHA-256-sized value used for identifiers and commitments.
///
/// This type does not imply that a particular value was produced by SHA-256;
/// callers must follow the documented construction rule for each field.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Digest32(pub [u8; 32]);

impl Digest32 {
    /// Returns true when the value is the all-zero sentinel.
    pub fn is_zero(&self) -> bool {
        self.0.iter().all(|byte| *byte == 0)
    }
}

/// Public, metadata-only binding for one participant's FL update in one round.
///
/// The manifest is suitable for a public DHT entry only after the surrounding
/// application has independently authorized publication and accepted the
/// metadata-leakage trade-off. It must never be serialized into a Holochain
/// link tag, and it must never contain the participant's raw update.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GradientSubmissionManifest {
    /// Schema version for this struct and its canonical encoding.
    pub schema_version: u16,
    /// Stable digest identifying the federation.
    pub federation_id: Digest32,
    /// Monotonic round identifier within the federation.
    pub round_id: u64,
    /// Fresh, unpredictable nonce chosen by the round authority.
    pub round_nonce: Digest32,
    /// Federation-scoped pseudonymous participant reference.
    pub participant_ref: Digest32,
    /// Digest of the exact model state against which the update was produced.
    pub model_digest: Digest32,
    /// Hiding commitment to the backend-defined update/transcript.
    pub update_commitment: Digest32,
    /// Digest of the effective training configuration.
    pub training_config_digest: Digest32,
    /// Digest/reference to the privacy-accounting receipt for this submission.
    ///
    /// This is only a reference. The receipt must be fetched and independently
    /// verified before any release decision.
    pub privacy_receipt_digest: Digest32,
    /// Digest of the governing federation charter/policy snapshot.
    pub charter_digest: Digest32,
    /// Digest of the exact secure-aggregation backend configuration.
    ///
    /// For Flower SecAgg+, this binds share count, reconstruction threshold,
    /// clipping range, quantization range, modulus, max weight, timeout, and
    /// any other protocol-affecting settings.
    pub backend_config_digest: Digest32,
    /// Stable lowercase backend identifier, e.g. flower-secagg-plus.
    pub backend_id: String,
    /// Pinned backend protocol version, not a floating latest label.
    pub backend_protocol_version: String,
    /// Wire/transcript schema version understood by the backend adapter.
    pub protocol_wire_version: u16,
    /// Stable lowercase runtime identifier.
    pub runtime_id: String,
    /// Pinned runtime version.
    pub runtime_version: String,
    /// Federation key epoch used for this protocol session.
    pub key_epoch: u64,
    /// Issuance time in Unix milliseconds.
    pub issued_at_unix_ms: u64,
    /// Expiry time in Unix milliseconds; must be later than issuance.
    pub expires_at_unix_ms: u64,
}

/// Errors produced by structural manifest validation or canonical encoding.
#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum ManifestError {
    /// The caller attempted to encode a schema version this implementation
    /// does not understand.
    #[error("unsupported manifest schema version {found}")]
    UnsupportedSchemaVersion {
        /// Version supplied by the caller.
        found: u16,
    },
    /// A digest field used the all-zero sentinel.
    #[error("{field} must not be the all-zero digest")]
    ZeroDigest {
        /// Name of the invalid field.
        field: &'static str,
    },
    /// A required numeric field used zero.
    #[error("{field} must be greater than zero")]
    ZeroValue {
        /// Name of the invalid field.
        field: &'static str,
    },
    /// An identifier is empty, too long, non-ASCII, uppercase, or contains
    /// characters outside the canonical token alphabet.
    #[error("{field} must be a lowercase ASCII token of 1 to 64 bytes")]
    InvalidIdentifier {
        /// Name of the invalid field.
        field: &'static str,
    },
    /// Expiry must be strictly later than issuance.
    #[error("expires_at_unix_ms must be later than issued_at_unix_ms")]
    InvalidTimeWindow,
    /// The encoded value exceeded the hard size bound.
    #[error("canonical manifest exceeds the 768-byte limit")]
    CanonicalManifestTooLarge,
    /// A text length could not be represented by the canonical u16 prefix.
    #[error("identifier length cannot be represented by the canonical encoding")]
    IdentifierLengthOverflow,
}

impl GradientSubmissionManifest {
    /// Validate field structure without making an authorization or proof claim.
    pub fn validate(&self) -> Result<(), ManifestError> {
        if self.schema_version != MANIFEST_SCHEMA_VERSION {
            return Err(ManifestError::UnsupportedSchemaVersion {
                found: self.schema_version,
            });
        }

        for (field, digest) in [
            ("federation_id", &self.federation_id),
            ("round_nonce", &self.round_nonce),
            ("participant_ref", &self.participant_ref),
            ("model_digest", &self.model_digest),
            ("update_commitment", &self.update_commitment),
            ("training_config_digest", &self.training_config_digest),
            ("privacy_receipt_digest", &self.privacy_receipt_digest),
            ("charter_digest", &self.charter_digest),
            ("backend_config_digest", &self.backend_config_digest),
        ] {
            if digest.is_zero() {
                return Err(ManifestError::ZeroDigest { field });
            }
        }

        for (field, value) in [
            ("round_id", self.round_id),
            (
                "protocol_wire_version",
                u64::from(self.protocol_wire_version),
            ),
            ("key_epoch", self.key_epoch),
            ("issued_at_unix_ms", self.issued_at_unix_ms),
        ] {
            if value == 0 {
                return Err(ManifestError::ZeroValue { field });
            }
        }

        validate_identifier("backend_id", &self.backend_id)?;
        validate_identifier("backend_protocol_version", &self.backend_protocol_version)?;
        validate_identifier("runtime_id", &self.runtime_id)?;
        validate_identifier("runtime_version", &self.runtime_version)?;

        if self.expires_at_unix_ms <= self.issued_at_unix_ms {
            return Err(ManifestError::InvalidTimeWindow);
        }

        Ok(())
    }

    /// Encode a deterministic, versioned representation suitable for hashing.
    ///
    /// Exact field order:
    ///
    /// 1. Domain separator bytes.
    /// 2. schema_version as u16 big-endian.
    /// 3. federation_id as 32 bytes.
    /// 4. round_id as u64 big-endian.
    /// 5. round_nonce, participant_ref, model_digest, update_commitment,
    ///    training_config_digest, privacy_receipt_digest, charter_digest, and
    ///    backend_config_digest, each as 32 bytes.
    /// 6. backend_id and backend_protocol_version, each as u16-length-prefixed
    ///    ASCII bytes.
    /// 7. protocol_wire_version as u16 big-endian.
    /// 8. runtime_id and runtime_version, each as u16-length-prefixed ASCII
    ///    bytes.
    /// 9. key_epoch, issued_at_unix_ms, and expires_at_unix_ms, each as
    ///    u64 big-endian.
    ///
    /// Serde/JSON serialization is intentionally not used as a commitment
    /// format because JSON field ordering and representation are not this
    /// schema's canonical contract.
    pub fn canonical_bytes(&self) -> Result<Vec<u8>, ManifestError> {
        self.validate()?;

        let mut encoded = Vec::with_capacity(512);
        encoded.extend_from_slice(CANONICAL_DOMAIN_SEPARATOR);
        encoded.extend_from_slice(&self.schema_version.to_be_bytes());
        encoded.extend_from_slice(&self.federation_id.0);
        encoded.extend_from_slice(&self.round_id.to_be_bytes());
        encoded.extend_from_slice(&self.round_nonce.0);
        encoded.extend_from_slice(&self.participant_ref.0);
        encoded.extend_from_slice(&self.model_digest.0);
        encoded.extend_from_slice(&self.update_commitment.0);
        encoded.extend_from_slice(&self.training_config_digest.0);
        encoded.extend_from_slice(&self.privacy_receipt_digest.0);
        encoded.extend_from_slice(&self.charter_digest.0);
        encoded.extend_from_slice(&self.backend_config_digest.0);
        append_identifier(&mut encoded, &self.backend_id)?;
        append_identifier(&mut encoded, &self.backend_protocol_version)?;
        encoded.extend_from_slice(&self.protocol_wire_version.to_be_bytes());
        append_identifier(&mut encoded, &self.runtime_id)?;
        append_identifier(&mut encoded, &self.runtime_version)?;
        encoded.extend_from_slice(&self.key_epoch.to_be_bytes());
        encoded.extend_from_slice(&self.issued_at_unix_ms.to_be_bytes());
        encoded.extend_from_slice(&self.expires_at_unix_ms.to_be_bytes());

        if encoded.len() > MAX_CANONICAL_BYTES {
            return Err(ManifestError::CanonicalManifestTooLarge);
        }

        Ok(encoded)
    }

    /// SHA-256 digest of the canonical, domain-separated encoding.
    ///
    /// This digest provides content addressing only; it is not a signature,
    /// submitter authentication, proof of secure aggregation, or release receipt.
    pub fn canonical_digest(&self) -> Result<Digest32, ManifestError> {
        let encoded = self.canonical_bytes()?;
        let digest = Sha256::digest(encoded);
        Ok(Digest32(digest.into()))
    }
}

fn validate_identifier(field: &'static str, value: &str) -> Result<(), ManifestError> {
    let bytes = value.as_bytes();
    let valid = !bytes.is_empty()
        && bytes.len() <= MAX_IDENTIFIER_BYTES
        && bytes[0].is_ascii_alphanumeric()
        && bytes.iter().all(|byte| {
            byte.is_ascii_lowercase()
                || byte.is_ascii_digit()
                || matches!(*byte, b'-' | b'_' | b'.' | b'+')
        });

    if valid {
        Ok(())
    } else {
        Err(ManifestError::InvalidIdentifier { field })
    }
}

fn append_identifier(output: &mut Vec<u8>, value: &str) -> Result<(), ManifestError> {
    let length = u16::try_from(value.len()).map_err(|_| ManifestError::IdentifierLengthOverflow)?;
    output.extend_from_slice(&length.to_be_bytes());
    output.extend_from_slice(value.as_bytes());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn valid_manifest() -> GradientSubmissionManifest {
        GradientSubmissionManifest {
            schema_version: MANIFEST_SCHEMA_VERSION,
            federation_id: Digest32([1; 32]),
            round_id: 7,
            round_nonce: Digest32([2; 32]),
            participant_ref: Digest32([3; 32]),
            model_digest: Digest32([4; 32]),
            update_commitment: Digest32([5; 32]),
            training_config_digest: Digest32([6; 32]),
            privacy_receipt_digest: Digest32([7; 32]),
            charter_digest: Digest32([8; 32]),
            backend_config_digest: Digest32([9; 32]),
            backend_id: "flower-secagg-plus".to_string(),
            backend_protocol_version: "0.0.0-test".to_string(),
            protocol_wire_version: 1,
            runtime_id: "mycelix-fl".to_string(),
            runtime_version: "0.1.0".to_string(),
            key_epoch: 4,
            issued_at_unix_ms: 1_000,
            expires_at_unix_ms: 2_000,
        }
    }

    #[test]
    fn valid_manifest_passes_structural_validation() {
        assert!(valid_manifest().validate().is_ok());
    }

    #[test]
    fn canonical_digest_matches_golden_vector() {
        let digest = valid_manifest().canonical_digest().unwrap();
        let hex = digest
            .0
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect::<String>();

        assert_eq!(
            hex,
            "135f1a3ba9aeab575fd1aa6a6ac9272639e677cd38ea1ffadd7b3a2aa5acf3ce"
        );
    }

    #[test]
    fn canonical_bytes_are_deterministic_and_bounded() {
        let manifest = valid_manifest();
        let first = manifest.canonical_bytes().unwrap();
        let second = manifest.canonical_bytes().unwrap();

        assert_eq!(first, second);
        assert!(first.len() <= MAX_CANONICAL_BYTES);
        assert_eq!(
            &first[..CANONICAL_DOMAIN_SEPARATOR.len()],
            CANONICAL_DOMAIN_SEPARATOR
        );
    }

    #[test]
    fn every_digest_binding_changes_the_manifest_digest() {
        let original = valid_manifest();
        let original_digest = original.canonical_digest().unwrap();

        for index in 0..9 {
            let mut changed = original.clone();
            let digest = match index {
                0 => &mut changed.federation_id,
                1 => &mut changed.round_nonce,
                2 => &mut changed.participant_ref,
                3 => &mut changed.model_digest,
                4 => &mut changed.update_commitment,
                5 => &mut changed.training_config_digest,
                6 => &mut changed.privacy_receipt_digest,
                7 => &mut changed.charter_digest,
                _ => &mut changed.backend_config_digest,
            };
            digest.0[0] ^= 0xff;

            assert_ne!(changed.canonical_digest().unwrap(), original_digest);
        }
    }

    #[test]
    fn round_protocol_runtime_and_epoch_bindings_change_the_digest() {
        let original = valid_manifest();
        let original_digest = original.canonical_digest().unwrap();

        let mut changed = original.clone();
        changed.round_id += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original.clone();
        changed.backend_protocol_version.push_str("-next");
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original.clone();
        changed.protocol_wire_version += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original.clone();
        changed.runtime_version.push_str("-next");
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original.clone();
        changed.key_epoch += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original.clone();
        changed.expires_at_unix_ms += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);
    }

    #[test]
    fn rejects_unsupported_schema_and_zero_required_values() {
        let mut manifest = valid_manifest();
        manifest.schema_version += 1;
        assert!(matches!(
            manifest.validate(),
            Err(ManifestError::UnsupportedSchemaVersion { .. })
        ));

        let mut manifest = valid_manifest();
        manifest.round_id = 0;
        assert!(matches!(
            manifest.validate(),
            Err(ManifestError::ZeroValue { field: "round_id" })
        ));

        let mut manifest = valid_manifest();
        manifest.key_epoch = 0;
        assert!(matches!(
            manifest.validate(),
            Err(ManifestError::ZeroValue { field: "key_epoch" })
        ));

        let mut manifest = valid_manifest();
        manifest.update_commitment = Digest32([0; 32]);
        assert!(matches!(
            manifest.validate(),
            Err(ManifestError::ZeroDigest {
                field: "update_commitment"
            })
        ));
    }

    #[test]
    fn rejects_non_canonical_identifiers() {
        for invalid in ["", "../backend", "contains space", "UpperCase", "é"] {
            let mut manifest = valid_manifest();
            manifest.backend_id = invalid.to_string();
            assert!(matches!(
                manifest.validate(),
                Err(ManifestError::InvalidIdentifier {
                    field: "backend_id"
                })
            ));
        }

        let mut manifest = valid_manifest();
        manifest.runtime_id = "x".repeat(MAX_IDENTIFIER_BYTES + 1);
        assert!(matches!(
            manifest.validate(),
            Err(ManifestError::InvalidIdentifier {
                field: "runtime_id"
            })
        ));
    }

    #[test]
    fn rejects_expired_or_empty_time_windows() {
        let mut manifest = valid_manifest();
        manifest.expires_at_unix_ms = manifest.issued_at_unix_ms;
        assert_eq!(manifest.validate(), Err(ManifestError::InvalidTimeWindow));

        let mut manifest = valid_manifest();
        manifest.expires_at_unix_ms = manifest.issued_at_unix_ms - 1;
        assert_eq!(manifest.validate(), Err(ManifestError::InvalidTimeWindow));
    }
}
