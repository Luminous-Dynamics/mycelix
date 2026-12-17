//! W3C Verifiable Credential Bitstring Status List v1.0 primitives.
//!
//! This crate implements bitstring generation/expansion, Multibase
//! base64url-no-padding + GZIP encoding, status-entry pointers, and the
//! unsigned status-list VC document shape. It does not implement HTTP hosting,
//! DID resolution, VC proof creation/verification, or durable index storage.

use std::io::{Read, Write};

use base64::{engine::general_purpose::URL_SAFE_NO_PAD, Engine as _};
use flate2::{read::MultiGzDecoder, write::GzEncoder, Compression};
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// W3C default minimum: 131,072 bits (16 KiB uncompressed).
pub const MIN_STATUS_LIST_BITS: usize = 131_072;
/// Decoder allocation ceiling: 16 MiB uncompressed.
pub const MAX_STATUS_LIST_BYTES: usize = 16 * 1024 * 1024;
const MAX_ALLOCATION_ATTEMPTS: usize = 128;
const VC_V2_CONTEXT: &str = "https://www.w3.org/ns/credentials/v2";
const STATUS_V1_CONTEXT: &str = "https://www.w3.org/ns/credentials/status/v1";

#[derive(Debug, Error)]
pub enum StatusListError {
    #[error("status-list URL must be an absolute HTTPS URL without a fragment")]
    InvalidListUrl,
    #[error("issuer must be a non-empty DID")]
    InvalidIssuer,
    #[error("validFrom must be non-empty")]
    MissingValidFrom,
    #[error("bit length must be at least 131072 and a multiple of 8")]
    InvalidBitLength,
    #[error("bit length exceeds the configured safety ceiling")]
    BitLengthTooLarge,
    #[error("status index {0} is outside the list")]
    IndexOutOfRange(u32),
    #[error("revocation is irreversible")]
    RevocationIsIrreversible,
    #[error("encodedList must use Multibase base64url-no-padding (prefix 'u')")]
    InvalidMultibasePrefix,
    #[error("encodedList is not valid base64url-no-padding")]
    InvalidBase64(#[from] base64::DecodeError),
    #[error("GZIP status-list decoding failed: {0}")]
    Gzip(#[from] std::io::Error),
    #[error("decoded bitstring is shorter than the W3C minimum")]
    DecodedListTooShort,
    #[error("decoded bitstring exceeds the configured safety ceiling")]
    DecodedListTooLarge,
    #[error("index reservation backend failed: {0}")]
    ReservationBackend(String),
    #[error("could not reserve a unique index after 128 attempts")]
    AllocationExhausted,
    #[error("randomness provider failed: {0}")]
    Entropy(String),
}

/// Status purposes whose meanings are implemented by this crate.
///
/// W3C permits custom purpose strings. This core intentionally supports only
/// the standard reversible suspension and irreversible revocation purposes;
/// an unknown purpose needs its own evaluator and must not be coerced.
#[derive(Clone, Copy, Debug, Deserialize, Eq, Hash, PartialEq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum StatusPurpose {
    Revocation,
    Suspension,
}

impl StatusPurpose {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Revocation => "revocation",
            Self::Suspension => "suspension",
        }
    }
}

/// Durable backend contract for unique index reservation.
///
/// Implementations MUST atomically and durably reserve the composite key
/// (status-list URL, purpose, index) across every writer. Return false when a
/// slot was already reserved. An in-memory set is suitable for tests only.
/// A DHT lookup by itself is not an atomic uniqueness transaction.
pub trait IndexReservationStore {
    fn reserve_index(
        &mut self,
        status_list_credential: &str,
        purpose: StatusPurpose,
        index: u32,
    ) -> Result<bool, String>;
}

/// Public W3C pointer embedded in an issued credential.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CredentialStatusEntry {
    pub id: String,
    #[serde(rename = "type")]
    pub status_type: String,
    #[serde(rename = "statusPurpose")]
    pub status_purpose: String,
    #[serde(rename = "statusListIndex")]
    pub status_list_index: String,
    #[serde(rename = "statusListCredential")]
    pub status_list_credential: String,
}

/// Unsigned W3C status-list VC payload. A caller MUST sign it before publishing.
#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct UnsignedStatusListCredential {
    #[serde(rename = "@context")]
    pub context: Vec<String>,
    pub id: String,
    #[serde(rename = "type")]
    pub credential_type: Vec<String>,
    pub issuer: String,
    #[serde(rename = "validFrom")]
    pub valid_from: String,
    #[serde(rename = "validUntil", skip_serializing_if = "Option::is_none")]
    pub valid_until: Option<String>,
    #[serde(rename = "credentialSubject")]
    pub credential_subject: StatusListSubject,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub struct StatusListSubject {
    pub id: String,
    #[serde(rename = "type")]
    pub subject_type: String,
    #[serde(rename = "statusPurpose")]
    pub status_purpose: String,
    #[serde(rename = "encodedList")]
    pub encoded_list: String,
}

/// One issuer's bitstring for one status purpose.
#[derive(Clone, Debug)]
pub struct BitstringStatusList {
    id: String,
    issuer: String,
    purpose: StatusPurpose,
    valid_from: String,
    valid_until: Option<String>,
    bits: Vec<u8>,
}

impl BitstringStatusList {
    /// Create a zeroed list. bit_len is measured in bits, not bytes.
    pub fn new(
        id: impl Into<String>,
        issuer: impl Into<String>,
        purpose: StatusPurpose,
        valid_from: impl Into<String>,
        valid_until: Option<String>,
        bit_len: usize,
    ) -> Result<Self, StatusListError> {
        let id = id.into();
        let issuer = issuer.into();
        let valid_from = valid_from.into();
        let host = id
            .strip_prefix("https://")
            .unwrap_or_default()
            .split(|c| c == '/' || c == '?' || c == '#')
            .next()
            .unwrap_or_default();

        if !id.starts_with("https://")
            || host.is_empty()
            || host.contains('@')
            || id.chars().any(char::is_whitespace)
            || id.contains('#')
        {
            return Err(StatusListError::InvalidListUrl);
        }
        if !issuer.starts_with("did:") || issuer.len() <= 4 {
            return Err(StatusListError::InvalidIssuer);
        }
        if valid_from.trim().is_empty() {
            return Err(StatusListError::MissingValidFrom);
        }
        if bit_len < MIN_STATUS_LIST_BITS || bit_len % 8 != 0 {
            return Err(StatusListError::InvalidBitLength);
        }
        let byte_len = bit_len / 8;
        if byte_len > MAX_STATUS_LIST_BYTES {
            return Err(StatusListError::BitLengthTooLarge);
        }

        Ok(Self {
            id,
            issuer,
            purpose,
            valid_from,
            valid_until,
            bits: vec![0; byte_len],
        })
    }

    /// Restore a previously persisted list from its uncompressed bitstring.
    ///
    /// Use this when the publisher loads its latest signed-list state from
    /// durable storage. The caller remains responsible for authenticating the
    /// stored signed VC/version before trusting the bytes.
    pub fn from_uncompressed(
        id: impl Into<String>,
        issuer: impl Into<String>,
        purpose: StatusPurpose,
        valid_from: impl Into<String>,
        valid_until: Option<String>,
        bits: Vec<u8>,
    ) -> Result<Self, StatusListError> {
        if bits.len() < MIN_STATUS_LIST_BITS / 8 {
            return Err(StatusListError::DecodedListTooShort);
        }
        if bits.len() > MAX_STATUS_LIST_BYTES {
            return Err(StatusListError::DecodedListTooLarge);
        }
        let bit_len = bits
            .len()
            .checked_mul(8)
            .ok_or(StatusListError::BitLengthTooLarge)?;
        let mut restored = Self::new(id, issuer, purpose, valid_from, valid_until, bit_len)?;
        restored.bits = bits;
        Ok(restored)
    }

    /// Restore a previously persisted list from its W3C encodedList value.
    pub fn from_encoded(
        id: impl Into<String>,
        issuer: impl Into<String>,
        purpose: StatusPurpose,
        valid_from: impl Into<String>,
        valid_until: Option<String>,
        encoded_list: &str,
    ) -> Result<Self, StatusListError> {
        let bits = decode_bitstring(encoded_list)?;
        Self::from_uncompressed(id, issuer, purpose, valid_from, valid_until, bits)
    }

    pub fn id(&self) -> &str {
        &self.id
    }

    pub fn issuer(&self) -> &str {
        &self.issuer
    }

    pub fn purpose(&self) -> StatusPurpose {
        self.purpose
    }

    pub fn bit_len(&self) -> usize {
        self.bits.len() * 8
    }

    pub fn uncompressed_bytes(&self) -> &[u8] {
        &self.bits
    }

    /// W3C index zero is the left-most (most-significant) bit.
    pub fn is_set(&self, index: u32) -> Result<bool, StatusListError> {
        let (byte, mask) = self.byte_and_mask(index)?;
        Ok(self.bits[byte] & mask != 0)
    }

    /// Set a status bit and return its previous value.
    pub fn set(&mut self, index: u32) -> Result<bool, StatusListError> {
        let (byte, mask) = self.byte_and_mask(index)?;
        let previous = self.bits[byte] & mask != 0;
        self.bits[byte] |= mask;
        Ok(previous)
    }

    /// Clear a status bit. Only suspension is reversible under W3C semantics.
    pub fn clear(&mut self, index: u32) -> Result<bool, StatusListError> {
        if self.purpose == StatusPurpose::Revocation {
            return Err(StatusListError::RevocationIsIrreversible);
        }
        let (byte, mask) = self.byte_and_mask(index)?;
        let previous = self.bits[byte] & mask != 0;
        self.bits[byte] &= !mask;
        Ok(previous)
    }

    /// Select a random unused slot through an atomic durable reservation store.
    ///
    /// fill_entropy must fill 16 bytes from a cryptographically secure RNG.
    /// The store must serialize reservations across every writer for this list.
    pub fn allocate_index<S, F>(
        &self,
        store: &mut S,
        mut fill_entropy: F,
    ) -> Result<u32, StatusListError>
    where
        S: IndexReservationStore,
        F: FnMut(&mut [u8; 16]) -> Result<(), String>,
    {
        for _ in 0..MAX_ALLOCATION_ATTEMPTS {
            let mut entropy = [0u8; 16];
            fill_entropy(&mut entropy).map_err(StatusListError::Entropy)?;
            let Some(candidate) =
                sample_below(u128::from_be_bytes(entropy), self.bit_len() as u128)
            else {
                continue;
            };
            let index = candidate as u32;
            let reserved = store
                .reserve_index(&self.id, self.purpose, index)
                .map_err(StatusListError::ReservationBackend)?;
            if reserved {
                return Ok(index);
            }
        }
        Err(StatusListError::AllocationExhausted)
    }

    /// Build the W3C credentialStatus pointer for an allocated index.
    pub fn credential_status_entry(
        &self,
        index: u32,
    ) -> Result<CredentialStatusEntry, StatusListError> {
        self.byte_and_mask(index)?;
        Ok(CredentialStatusEntry {
            id: format!("{}#{}", self.id, index),
            status_type: "BitstringStatusListEntry".to_string(),
            status_purpose: self.purpose.as_str().to_string(),
            status_list_index: index.to_string(),
            status_list_credential: self.id.clone(),
        })
    }

    /// Produce an unsigned BitstringStatusListCredential VC payload.
    pub fn unsigned_credential(
        &self,
    ) -> Result<UnsignedStatusListCredential, StatusListError> {
        let encoded_list = encode_bitstring(&self.bits)?;
        Ok(UnsignedStatusListCredential {
            context: vec![VC_V2_CONTEXT.to_string(), STATUS_V1_CONTEXT.to_string()],
            id: self.id.clone(),
            credential_type: vec![
                "VerifiableCredential".to_string(),
                "BitstringStatusListCredential".to_string(),
            ],
            issuer: self.issuer.clone(),
            valid_from: self.valid_from.clone(),
            valid_until: self.valid_until.clone(),
            credential_subject: StatusListSubject {
                id: format!("{}#list", self.id),
                subject_type: "BitstringStatusList".to_string(),
                status_purpose: self.purpose.as_str().to_string(),
                encoded_list,
            },
        })
    }

    fn byte_and_mask(&self, index: u32) -> Result<(usize, u8), StatusListError> {
        let bit = index as usize;
        if bit >= self.bit_len() {
            return Err(StatusListError::IndexOutOfRange(index));
        }
        let byte = bit / 8;
        let mask = 1u8 << (7 - (bit % 8));
        Ok((byte, mask))
    }
}

/// GZIP-compress and Multibase-encode as u + base64url without padding.
pub fn encode_bitstring(uncompressed: &[u8]) -> Result<String, StatusListError> {
    if uncompressed.len() < MIN_STATUS_LIST_BITS / 8 {
        return Err(StatusListError::DecodedListTooShort);
    }
    if uncompressed.len() > MAX_STATUS_LIST_BYTES {
        return Err(StatusListError::DecodedListTooLarge);
    }
    let mut encoder = GzEncoder::new(Vec::new(), Compression::default());
    encoder.write_all(uncompressed)?;
    let compressed = encoder.finish()?;
    Ok(format!("u{}", URL_SAFE_NO_PAD.encode(compressed)))
}

/// Multibase-decode and GZIP-expand encodedList with a decompression ceiling.
pub fn decode_bitstring(encoded_list: &str) -> Result<Vec<u8>, StatusListError> {
    let encoded = encoded_list
        .strip_prefix('u')
        .ok_or(StatusListError::InvalidMultibasePrefix)?;
    let compressed = URL_SAFE_NO_PAD.decode(encoded)?;
    let decoder = MultiGzDecoder::new(compressed.as_slice());
    let mut limited = decoder.take((MAX_STATUS_LIST_BYTES + 1) as u64);
    let mut uncompressed = Vec::new();
    limited.read_to_end(&mut uncompressed)?;
    if uncompressed.len() > MAX_STATUS_LIST_BYTES {
        return Err(StatusListError::DecodedListTooLarge);
    }
    if uncompressed.len() < MIN_STATUS_LIST_BITS / 8 {
        return Err(StatusListError::DecodedListTooShort);
    }
    Ok(uncompressed)
}

fn sample_below(value: u128, upper_exclusive: u128) -> Option<u128> {
    // Rejection sampling avoids modulo bias for arbitrary permitted list sizes.
    let limit = u128::MAX - (u128::MAX % upper_exclusive);
    (value < limit).then_some(value % upper_exclusive)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    const LIST_URL: &str = "https://issuer.example/status/2026-01";
    const ISSUER: &str = "did:mycelix:issuer-1";
    const NOW: &str = "2026-12-17T00:00:00Z";

    #[derive(Default)]
    struct MemoryReservations(HashSet<(String, StatusPurpose, u32)>);

    impl IndexReservationStore for MemoryReservations {
        fn reserve_index(
            &mut self,
            url: &str,
            purpose: StatusPurpose,
            index: u32,
        ) -> Result<bool, String> {
            Ok(self.0.insert((url.to_string(), purpose, index)))
        }
    }

    fn list(purpose: StatusPurpose) -> BitstringStatusList {
        BitstringStatusList::new(LIST_URL, ISSUER, purpose, NOW, None, MIN_STATUS_LIST_BITS)
            .unwrap()
    }

    #[test]
    fn w3c_recommendation_fixture_decodes_to_16kib_zero_list() {
        let fixture =
            "uH4sIAAAAAAAAA-3BMQEAAADCoPVPbQwfoAAAAAAAAAAAAAAAAAAAAIC3AYbSVKsAQAAA";
        let decoded = decode_bitstring(fixture).unwrap();
        assert_eq!(decoded.len(), 16_384);
        assert!(decoded.iter().all(|byte| *byte == 0));
    }

    #[test]
    fn persisted_list_restores_and_preserves_status_bits() {
        let mut original = list(StatusPurpose::Revocation);
        for index in [0, 42, 131_071] {
            original.set(index).unwrap();
        }
        let encoded = encode_bitstring(original.uncompressed_bytes()).unwrap();
        let restored = BitstringStatusList::from_encoded(
            LIST_URL,
            ISSUER,
            StatusPurpose::Revocation,
            NOW,
            None,
            &encoded,
        )
        .unwrap();
        assert_eq!(restored.uncompressed_bytes(), original.uncompressed_bytes());
        assert!(restored.is_set(0).unwrap());
        assert!(restored.is_set(42).unwrap());
        assert!(restored.is_set(131_071).unwrap());
    }

    #[test]
    fn index_zero_is_leftmost_bit() {
        let mut status = list(StatusPurpose::Revocation);
        status.set(0).unwrap();
        assert_eq!(status.uncompressed_bytes()[0], 0b1000_0000);
    }

    #[test]
    fn index_seven_and_eight_cross_byte_boundary_correctly() {
        let mut status = list(StatusPurpose::Revocation);
        status.set(7).unwrap();
        status.set(8).unwrap();
        assert_eq!(status.uncompressed_bytes()[0], 0b0000_0001);
        assert_eq!(status.uncompressed_bytes()[1], 0b1000_0000);
    }

    #[test]
    fn encode_decode_round_trip() {
        let mut status = list(StatusPurpose::Revocation);
        for index in [0, 7, 8, 42, 65_535, 131_071] {
            status.set(index).unwrap();
        }
        let encoded = encode_bitstring(status.uncompressed_bytes()).unwrap();
        assert!(encoded.starts_with('u'));
        assert!(!encoded.contains('='));
        assert_eq!(decode_bitstring(&encoded).unwrap(), status.uncompressed_bytes());
    }

    #[test]
    fn revocation_cannot_be_cleared() {
        let mut status = list(StatusPurpose::Revocation);
        status.set(42).unwrap();
        assert!(matches!(
            status.clear(42),
            Err(StatusListError::RevocationIsIrreversible)
        ));
    }

    #[test]
    fn suspension_can_be_set_and_cleared() {
        let mut status = list(StatusPurpose::Suspension);
        assert!(!status.set(42).unwrap());
        assert!(status.is_set(42).unwrap());
        assert!(status.clear(42).unwrap());
        assert!(!status.is_set(42).unwrap());
    }

    #[test]
    fn list_rejects_undersized_bitstrings_and_invalid_urls() {
        assert!(matches!(
            BitstringStatusList::new(
                LIST_URL,
                ISSUER,
                StatusPurpose::Revocation,
                NOW,
                None,
                8
            ),
            Err(StatusListError::InvalidBitLength)
        ));
        assert!(matches!(
            BitstringStatusList::new(
                "https://issuer.example/list#fragment",
                ISSUER,
                StatusPurpose::Revocation,
                NOW,
                None,
                MIN_STATUS_LIST_BITS
            ),
            Err(StatusListError::InvalidListUrl)
        ));
    }

    #[test]
    fn out_of_range_indices_are_rejected() {
        let status = list(StatusPurpose::Revocation);
        assert!(matches!(
            status.is_set(131_072),
            Err(StatusListError::IndexOutOfRange(131_072))
        ));
    }

    #[test]
    fn allocator_retries_collisions() {
        let status = list(StatusPurpose::Revocation);
        let mut store = MemoryReservations::default();
        assert!(store.reserve_index(LIST_URL, StatusPurpose::Revocation, 7).unwrap());

        let mut candidates = [7u128, 9u128].into_iter();
        let index = status
            .allocate_index(&mut store, |bytes| {
                let candidate = candidates
                    .next()
                    .ok_or_else(|| "entropy exhausted".to_string())?;
                *bytes = candidate.to_be_bytes();
                Ok(())
            })
            .unwrap();
        assert_eq!(index, 9);
    }

    #[test]
    fn status_pointer_binds_exact_url_purpose_and_decimal_index() {
        let status = list(StatusPurpose::Suspension);
        let pointer = status.credential_status_entry(1234).unwrap();
        assert_eq!(pointer.status_type, "BitstringStatusListEntry");
        assert_eq!(pointer.status_purpose, "suspension");
        assert_eq!(pointer.status_list_index, "1234");
        assert_eq!(pointer.status_list_credential, LIST_URL);
        assert_eq!(pointer.id, format!("{LIST_URL}#1234"));
    }

    #[test]
    fn unsigned_vc_has_w3c_shape_and_does_not_claim_a_proof() {
        let status = list(StatusPurpose::Revocation);
        let document = status.unsigned_credential().unwrap();
        assert_eq!(document.id, LIST_URL);
        assert!(document
            .credential_type
            .contains(&"BitstringStatusListCredential".to_string()));
        assert_eq!(document.credential_subject.subject_type, "BitstringStatusList");
        assert_eq!(document.credential_subject.status_purpose, "revocation");
        let decoded = decode_bitstring(&document.credential_subject.encoded_list).unwrap();
        assert_eq!(decoded.len(), 16_384);
        let json = serde_json::to_value(document).unwrap();
        assert!(json.get("proof").is_none());
    }

    #[test]
    fn oversized_list_is_rejected() {
        let bits = MAX_STATUS_LIST_BYTES * 8 + 8;
        assert!(matches!(
            BitstringStatusList::new(
                LIST_URL,
                ISSUER,
                StatusPurpose::Revocation,
                NOW,
                None,
                bits
            ),
            Err(StatusListError::BitLengthTooLarge)
        ));
    }
}
