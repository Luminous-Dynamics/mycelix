// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
//! Participant-authored restorative consent proof core.
//!
//! This crate defines the protocol boundary only. It does not store consent in
//! Holochain, issue keys, generate random nonces, or implement cryptography.
//! Production callers MUST supply an audited Ed25519 verifier (normally through
//! the existing Mycelix Identity / Holochain crypto boundary) and MUST persist
//! challenge issuance and nonce consumption atomically in a private store.
//!
//! No "decline" event exists. Absence of a valid grant means NotGranted.
//! Withdrawals are participant-signed and take effect in the reducer.

#![forbid(unsafe_code)]

use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fmt;

pub const CONSENT_PROTOCOL_VERSION: &str = "mycelix-restorative-consent/0.1";
pub const MAX_CHALLENGE_TTL_SECONDS: i64 = 900;
const DOMAIN_SEPARATOR: &[u8] = b"MYCELIX-RESTORATIVE-CONSENT\0V0.1\0";

/// The only purpose supported in this protocol version.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum ConsentScope {
    RestorativeCircleParticipation,
}

/// Explicit actions only. Non-participation is represented by absence, never a
/// durable "declined" entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum ConsentAction {
    Grant,
    Withdraw,
}

/// One-time challenge issued to a participant for one circle, one exact
/// version of terms, one purpose, and one recipient key.
///
/// `circle_ref` is an opaque 32-byte digest of the Holochain circle reference.
/// `terms_digest` is the SHA-256 digest of the exact versioned consent notice.
/// `participant_key` SHOULD be a pairwise key for this circle, not a global DID
/// key. `audience_key` binds the proof to the designated circle facilitator.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConsentChallenge {
    pub protocol_version: String,
    pub circle_ref: [u8; 32],
    pub terms_digest: [u8; 32],
    pub audience_key: [u8; 32],
    pub participant_key: [u8; 32],
    pub scope: ConsentScope,
    pub nonce: [u8; 32],
    pub issued_at_unix: i64,
    pub expires_at_unix: i64,
}

/// Participant-signed response to a one-time challenge.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ConsentProof {
    pub challenge: ConsentChallenge,
    pub action: ConsentAction,
    pub signed_at_unix: i64,
    /// Raw Ed25519 signature. The verifier enforces exactly 64 bytes.
    pub signature: Vec<u8>,
}

/// Expected context is resolved by the host from the private circle/member
/// mapping. It must not be copied blindly from the proof being verified.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConsentContext {
    pub circle_ref: [u8; 32],
    pub terms_digest: [u8; 32],
    pub audience_key: [u8; 32],
    pub participant_key: [u8; 32],
    pub scope: ConsentScope,
}

/// Narrow verifier interface so the protocol core reuses Mycelix Identity's
/// existing cryptographic boundary instead of shipping another key system.
pub trait Ed25519SignatureVerifier {
    /// Return true only after strict Ed25519 verification of the exact bytes.
    fn verify_ed25519(
        &self,
        public_key: &[u8; 32],
        message: &[u8],
        signature: &[u8],
    ) -> bool;
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ConsentError {
    UnsupportedProtocolVersion,
    ZeroValueNotAllowed(&'static str),
    InvalidChallengeTimeWindow,
    ChallengeNotYetValid,
    ChallengeExpired,
    ChallengeLifetimeTooLong,
    SignedBeforeChallenge,
    SignedAfterChallenge,
    SignedInFuture,
    ContextMismatch(&'static str),
    InvalidSignatureLength,
    InvalidSignature,
    ChallengeNonceAlreadyIssued,
    UnknownChallenge,
    ChallengePayloadMismatch,
    NonceReplayConflict,
}

impl fmt::Display for ConsentError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsupportedProtocolVersion => write!(f, "unsupported consent protocol version"),
            Self::ZeroValueNotAllowed(field) => write!(f, "{field} must not be all zeroes"),
            Self::InvalidChallengeTimeWindow => write!(f, "invalid challenge time window"),
            Self::ChallengeNotYetValid => write!(f, "challenge is not yet valid"),
            Self::ChallengeExpired => write!(f, "challenge has expired"),
            Self::ChallengeLifetimeTooLong => write!(f, "challenge lifetime exceeds the configured maximum"),
            Self::SignedBeforeChallenge => write!(f, "proof predates its challenge"),
            Self::SignedAfterChallenge => write!(f, "proof was signed after challenge expiry"),
            Self::SignedInFuture => write!(f, "proof timestamp is in the future"),
            Self::ContextMismatch(field) => write!(f, "consent proof context mismatch: {field}"),
            Self::InvalidSignatureLength => write!(f, "Ed25519 signature must contain exactly 64 bytes"),
            Self::InvalidSignature => write!(f, "participant signature verification failed"),
            Self::ChallengeNonceAlreadyIssued => write!(f, "challenge nonce has already been issued"),
            Self::UnknownChallenge => write!(f, "challenge nonce is not in the issued-challenge store"),
            Self::ChallengePayloadMismatch => write!(f, "proof does not match the issued challenge"),
            Self::NonceReplayConflict => write!(f, "challenge nonce was reused with different proof bytes"),
        }
    }
}

impl std::error::Error for ConsentError {}

impl ConsentChallenge {
    /// Validate structure and current validity. Nonces MUST come from a
    /// cryptographically secure RNG supplied by the host.
    pub fn validate_at(&self, now_unix: i64) -> Result<(), ConsentError> {
        if self.protocol_version != CONSENT_PROTOCOL_VERSION {
            return Err(ConsentError::UnsupportedProtocolVersion);
        }
        require_nonzero(&self.circle_ref, "circle_ref")?;
        require_nonzero(&self.terms_digest, "terms_digest")?;
        require_nonzero(&self.audience_key, "audience_key")?;
        require_nonzero(&self.participant_key, "participant_key")?;
        require_nonzero(&self.nonce, "nonce")?;
        if self.issued_at_unix < 0 || self.expires_at_unix <= self.issued_at_unix {
            return Err(ConsentError::InvalidChallengeTimeWindow);
        }
        let lifetime = self
            .expires_at_unix
            .checked_sub(self.issued_at_unix)
            .ok_or(ConsentError::InvalidChallengeTimeWindow)?;
        if lifetime > MAX_CHALLENGE_TTL_SECONDS {
            return Err(ConsentError::ChallengeLifetimeTooLong);
        }
        if now_unix < self.issued_at_unix {
            return Err(ConsentError::ChallengeNotYetValid);
        }
        if now_unix >= self.expires_at_unix {
            return Err(ConsentError::ChallengeExpired);
        }
        Ok(())
    }
}

impl ConsentProof {
    /// Canonical, domain-separated bytes to be signed by the participant key.
    /// Fields are fixed-width except for the protocol-version string, which is
    /// length-prefixed. Do not JSON-serialize this message for signing.
    pub fn signing_bytes(&self) -> Vec<u8> {
        let challenge = &self.challenge;
        let mut out = Vec::with_capacity(256);
        out.extend_from_slice(DOMAIN_SEPARATOR);
        write_len_prefixed(&mut out, challenge.protocol_version.as_bytes());
        out.extend_from_slice(&challenge.circle_ref);
        out.extend_from_slice(&challenge.terms_digest);
        out.extend_from_slice(&challenge.audience_key);
        out.extend_from_slice(&challenge.participant_key);
        out.push(scope_code(challenge.scope));
        out.extend_from_slice(&challenge.nonce);
        out.extend_from_slice(&challenge.issued_at_unix.to_be_bytes());
        out.extend_from_slice(&challenge.expires_at_unix.to_be_bytes());
        out.push(action_code(self.action));
        out.extend_from_slice(&self.signed_at_unix.to_be_bytes());
        out
    }

    fn fingerprint_bytes(&self) -> Vec<u8> {
        let mut out = self.signing_bytes();
        out.extend_from_slice(&self.signature);
        out
    }
}

/// A proof that has passed the configured signature verifier and all context
/// checks. Fields remain private so callers cannot construct one by setting
/// a boolean such as `verified = true`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VerifiedConsentProof {
    proof: ConsentProof,
    fingerprint: Vec<u8>,
}

impl VerifiedConsentProof {
    pub fn action(&self) -> ConsentAction {
        self.proof.action
    }

    pub fn signed_at_unix(&self) -> i64 {
        self.proof.signed_at_unix
    }

    pub fn challenge(&self) -> &ConsentChallenge {
        &self.proof.challenge
    }
}

/// Verify signature, participant key, audience, circle, terms, purpose, nonce
/// shape, and time bounds. This function does NOT check that a challenge was
/// issued or unused; use `ChallengeRegistry` for that stateful check.
pub fn verify_consent_proof<V: Ed25519SignatureVerifier>(
    proof: &ConsentProof,
    expected: &ConsentContext,
    now_unix: i64,
    verifier: &V,
) -> Result<VerifiedConsentProof, ConsentError> {
    proof.challenge.validate_at(now_unix)?;
    if proof.challenge.circle_ref != expected.circle_ref {
        return Err(ConsentError::ContextMismatch("circle_ref"));
    }
    if proof.challenge.terms_digest != expected.terms_digest {
        return Err(ConsentError::ContextMismatch("terms_digest"));
    }
    if proof.challenge.audience_key != expected.audience_key {
        return Err(ConsentError::ContextMismatch("audience_key"));
    }
    if proof.challenge.participant_key != expected.participant_key {
        return Err(ConsentError::ContextMismatch("participant_key"));
    }
    if proof.challenge.scope != expected.scope {
        return Err(ConsentError::ContextMismatch("scope"));
    }
    if proof.signature.len() != 64 {
        return Err(ConsentError::InvalidSignatureLength);
    }
    if proof.signed_at_unix < proof.challenge.issued_at_unix {
        return Err(ConsentError::SignedBeforeChallenge);
    }
    if proof.signed_at_unix >= proof.challenge.expires_at_unix {
        return Err(ConsentError::SignedAfterChallenge);
    }
    if proof.signed_at_unix > now_unix {
        return Err(ConsentError::SignedInFuture);
    }
    let message = proof.signing_bytes();
    if !verifier.verify_ed25519(
        &proof.challenge.participant_key,
        &message,
        &proof.signature,
    ) {
        return Err(ConsentError::InvalidSignature);
    }
    Ok(VerifiedConsentProof {
        fingerprint: proof.fingerprint_bytes(),
        proof: proof.clone(),
    })
}

/// In-memory reference model for one-time challenge issuance and consumption.
///
/// Production must persist issued nonces and consumption atomically in a
/// private store. This type is intentionally not a Holochain DHT entry and
/// must not be treated as durable or safe across process restarts.
#[derive(Default)]
pub struct ChallengeRegistry {
    issued: HashMap<[u8; 32], ConsentChallenge>,
    consumed: HashMap<[u8; 32], Vec<u8>>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ConsumeOutcome {
    Accepted(VerifiedConsentProof),
    DuplicateNoop,
}

impl ChallengeRegistry {
    pub fn register(
        &mut self,
        challenge: ConsentChallenge,
        now_unix: i64,
    ) -> Result<(), ConsentError> {
        challenge.validate_at(now_unix)?;
        if self.issued.contains_key(&challenge.nonce) {
            return Err(ConsentError::ChallengeNonceAlreadyIssued);
        }
        self.issued.insert(challenge.nonce, challenge);
        Ok(())
    }

    /// Verify against the exact issued challenge and consume its nonce.
    /// Re-delivery of identical proof bytes is idempotent; a different proof
    /// reusing the nonce is a replay conflict.
    pub fn verify_and_consume<V: Ed25519SignatureVerifier>(
        &mut self,
        proof: &ConsentProof,
        expected: &ConsentContext,
        now_unix: i64,
        verifier: &V,
    ) -> Result<ConsumeOutcome, ConsentError> {
        let nonce = proof.challenge.nonce;
        let issued = self
            .issued
            .get(&nonce)
            .ok_or(ConsentError::UnknownChallenge)?;
        if issued != &proof.challenge {
            return Err(ConsentError::ChallengePayloadMismatch);
        }
        let verified = verify_consent_proof(proof, expected, now_unix, verifier)?;
        let fingerprint = verified.fingerprint.clone();
        if let Some(previous) = self.consumed.get(&nonce) {
            if previous == &fingerprint {
                return Ok(ConsumeOutcome::DuplicateNoop);
            }
            return Err(ConsentError::NonceReplayConflict);
        }
        self.consumed.insert(nonce, fingerprint);
        Ok(ConsumeOutcome::Accepted(verified))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConsentState {
    /// No valid grant exists for the current terms. This is not a recorded refusal.
    NotGranted,
    Granted,
    Withdrawn,
    /// Conflicting actions share an indistinguishable timestamp or nonce history.
    /// Treat as not granted until a human resolves the record.
    Conflict,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ConsentSnapshot {
    pub state: ConsentState,
    pub last_transition_at_unix: Option<i64>,
}

/// Reduce participant-verified events for one current context.
///
/// Old terms are deliberately ignored: changing the terms digest invalidates
/// previous grants and requires a new explicit grant. Conflicting same-time
/// grant/withdraw events fail closed to Conflict.
pub fn reduce_current_consent(
    expected: &ConsentContext,
    events: &[VerifiedConsentProof],
) -> Result<ConsentSnapshot, ConsentError> {
    let mut seen_nonces: HashMap<[u8; 32], Vec<u8>> = HashMap::new();
    let mut current: Vec<&VerifiedConsentProof> = Vec::new();

    for event in events {
        let challenge = &event.proof.challenge;
        if challenge.circle_ref != expected.circle_ref {
            return Err(ConsentError::ContextMismatch("circle_ref"));
        }
        if challenge.participant_key != expected.participant_key {
            return Err(ConsentError::ContextMismatch("participant_key"));
        }
        if challenge.audience_key != expected.audience_key {
            return Err(ConsentError::ContextMismatch("audience_key"));
        }
        if challenge.scope != expected.scope {
            return Err(ConsentError::ContextMismatch("scope"));
        }

        // A proof for a superseded terms digest is historical only.
        if challenge.terms_digest != expected.terms_digest {
            continue;
        }

        if let Some(previous) = seen_nonces.get(&challenge.nonce) {
            if previous != &event.fingerprint {
                return Ok(ConsentSnapshot {
                    state: ConsentState::Conflict,
                    last_transition_at_unix: None,
                });
            }
            continue; // Exact duplicate: idempotent.
        }
        seen_nonces.insert(challenge.nonce, event.fingerprint.clone());
        current.push(event);
    }

    current.sort_by_key(|event| event.proof.signed_at_unix);
    let mut state = ConsentState::NotGranted;
    let mut last_at: Option<i64> = None;
    let mut last_action: Option<ConsentAction> = None;

    for event in current {
        let at = event.proof.signed_at_unix;
        let action = event.proof.action;
        if last_at == Some(at) && last_action != Some(action) {
            return Ok(ConsentSnapshot {
                state: ConsentState::Conflict,
                last_transition_at_unix: Some(at),
            });
        }
        state = match action {
            ConsentAction::Grant => ConsentState::Granted,
            ConsentAction::Withdraw => ConsentState::Withdrawn,
        };
        last_at = Some(at);
        last_action = Some(action);
    }

    Ok(ConsentSnapshot {
        state,
        last_transition_at_unix: last_at,
    })
}

fn require_nonzero(bytes: &[u8; 32], field: &'static str) -> Result<(), ConsentError> {
    if bytes.iter().all(|byte| *byte == 0) {
        return Err(ConsentError::ZeroValueNotAllowed(field));
    }
    Ok(())
}

fn write_len_prefixed(out: &mut Vec<u8>, bytes: &[u8]) {
    let len = u32::try_from(bytes.len()).expect("protocol string is small");
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(bytes);
}

const fn scope_code(scope: ConsentScope) -> u8 {
    match scope {
        ConsentScope::RestorativeCircleParticipation => 1,
    }
}

const fn action_code(action: ConsentAction) -> u8 {
    match action {
        ConsentAction::Grant => 1,
        ConsentAction::Withdraw => 2,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic test-only signature stub. It is deliberately NOT
    /// cryptographic and must never be used by a production adapter.
    struct TestVerifier;

    fn test_signature(public_key: &[u8; 32], message: &[u8]) -> Vec<u8> {
        let mut signature = vec![0u8; 64];
        for (index, byte) in signature.iter_mut().enumerate() {
            let seed = public_key[index % 32] ^ (index as u8).wrapping_mul(29);
            let mut value = seed;
            for (offset, message_byte) in message.iter().enumerate() {
                value = value.rotate_left(1)
                    ^ message_byte.wrapping_add((offset as u8).wrapping_mul(17));
            }
            *byte = value;
        }
        signature
    }

    impl Ed25519SignatureVerifier for TestVerifier {
        fn verify_ed25519(
            &self,
            public_key: &[u8; 32],
            message: &[u8],
            signature: &[u8],
        ) -> bool {
            test_signature(public_key, message).as_slice() == signature
        }
    }

    fn sample_context() -> ConsentContext {
        ConsentContext {
            circle_ref: [0x11; 32],
            terms_digest: [0x22; 32],
            audience_key: [0x33; 32],
            participant_key: [0x44; 32],
            scope: ConsentScope::RestorativeCircleParticipation,
        }
    }

    fn challenge(context: &ConsentContext, nonce: u8, issued_at: i64, expires_at: i64) -> ConsentChallenge {
        ConsentChallenge {
            protocol_version: CONSENT_PROTOCOL_VERSION.to_string(),
            circle_ref: context.circle_ref,
            terms_digest: context.terms_digest,
            audience_key: context.audience_key,
            participant_key: context.participant_key,
            scope: context.scope,
            nonce: [nonce; 32],
            issued_at_unix: issued_at,
            expires_at_unix: expires_at,
        }
    }

    fn proof(challenge: ConsentChallenge, action: ConsentAction, signed_at: i64) -> ConsentProof {
        let mut proof = ConsentProof {
            challenge,
            action,
            signed_at_unix: signed_at,
            signature: Vec::new(),
        };
        proof.signature = test_signature(&proof.challenge.participant_key, &proof.signing_bytes());
        proof
    }

    fn verified(
        context: &ConsentContext,
        nonce: u8,
        action: ConsentAction,
        issued_at: i64,
        signed_at: i64,
        now: i64,
    ) -> VerifiedConsentProof {
        let proof = proof(challenge(context, nonce, issued_at, issued_at + 300), action, signed_at);
        verify_consent_proof(&proof, context, now, &TestVerifier).unwrap()
    }

    #[test]
    fn valid_participant_grant_is_accepted() {
        let context = sample_context();
        let p = proof(challenge(&context, 1, 100, 200), ConsentAction::Grant, 110);
        let verified = verify_consent_proof(&p, &context, 120, &TestVerifier).unwrap();
        assert_eq!(verified.action(), ConsentAction::Grant);
    }

    #[test]
    fn valid_participant_withdrawal_is_accepted() {
        let context = sample_context();
        let p = proof(challenge(&context, 2, 100, 200), ConsentAction::Withdraw, 110);
        let verified = verify_consent_proof(&p, &context, 120, &TestVerifier).unwrap();
        assert_eq!(verified.action(), ConsentAction::Withdraw);
    }

    #[test]
    fn caller_cannot_sign_for_a_different_participant_key() {
        let context = sample_context();
        let mut c = challenge(&context, 3, 100, 200);
        c.participant_key = [0x55; 32];
        let p = proof(c, ConsentAction::Grant, 110);
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::ContextMismatch("participant_key"))
        );
    }

    #[test]
    fn proof_is_bound_to_exact_circle() {
        let context = sample_context();
        let mut c = challenge(&context, 4, 100, 200);
        c.circle_ref = [0x66; 32];
        let p = proof(c, ConsentAction::Grant, 110);
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::ContextMismatch("circle_ref"))
        );
    }

    #[test]
    fn proof_is_bound_to_exact_terms_digest() {
        let context = sample_context();
        let mut c = challenge(&context, 5, 100, 200);
        c.terms_digest = [0x77; 32];
        let p = proof(c, ConsentAction::Grant, 110);
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::ContextMismatch("terms_digest"))
        );
    }

    #[test]
    fn proof_is_bound_to_specific_recipient_audience() {
        let context = sample_context();
        let mut c = challenge(&context, 6, 100, 200);
        c.audience_key = [0x88; 32];
        let p = proof(c, ConsentAction::Grant, 110);
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::ContextMismatch("audience_key"))
        );
    }

    #[test]
    fn expired_challenge_is_rejected() {
        let context = sample_context();
        let p = proof(challenge(&context, 7, 100, 120), ConsentAction::Grant, 110);
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::ChallengeExpired)
        );
    }

    #[test]
    fn future_challenge_is_rejected() {
        let context = sample_context();
        let p = proof(challenge(&context, 8, 130, 200), ConsentAction::Grant, 140);
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::ChallengeNotYetValid)
        );
    }

    #[test]
    fn future_signed_at_is_rejected() {
        let context = sample_context();
        let p = proof(challenge(&context, 9, 100, 200), ConsentAction::Grant, 121);
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::SignedInFuture)
        );
    }

    #[test]
    fn signature_mutation_is_rejected() {
        let context = sample_context();
        let mut p = proof(challenge(&context, 10, 100, 200), ConsentAction::Grant, 110);
        p.signature[0] ^= 0x80;
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::InvalidSignature)
        );
    }

    #[test]
    fn malformed_signature_length_is_rejected() {
        let context = sample_context();
        let mut p = proof(challenge(&context, 11, 100, 200), ConsentAction::Grant, 110);
        p.signature.pop();
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::InvalidSignatureLength)
        );
    }

    #[test]
    fn challenge_ttl_is_bounded() {
        let context = sample_context();
        let c = challenge(&context, 12, 100, 100 + MAX_CHALLENGE_TTL_SECONDS + 1);
        let mut registry = ChallengeRegistry::default();
        assert_eq!(
            registry.register(c, 120),
            Err(ConsentError::ChallengeLifetimeTooLong)
        );
    }

    #[test]
    fn zero_nonce_is_rejected() {
        let context = sample_context();
        let mut c = challenge(&context, 13, 100, 200);
        c.nonce = [0; 32];
        let p = proof(c, ConsentAction::Grant, 110);
        assert_eq!(
            verify_consent_proof(&p, &context, 120, &TestVerifier),
            Err(ConsentError::ZeroValueNotAllowed("nonce"))
        );
    }

    #[test]
    fn unknown_nonce_cannot_be_consumed() {
        let context = sample_context();
        let p = proof(challenge(&context, 14, 100, 200), ConsentAction::Grant, 110);
        let mut registry = ChallengeRegistry::default();
        assert_eq!(
            registry.verify_and_consume(&p, &context, 120, &TestVerifier),
            Err(ConsentError::UnknownChallenge)
        );
    }

    #[test]
    fn duplicate_delivery_of_exact_proof_is_idempotent() {
        let context = sample_context();
        let c = challenge(&context, 15, 100, 200);
        let p = proof(c.clone(), ConsentAction::Grant, 110);
        let mut registry = ChallengeRegistry::default();
        registry.register(c, 120).unwrap();
        assert!(matches!(
            registry.verify_and_consume(&p, &context, 120, &TestVerifier),
            Ok(ConsumeOutcome::Accepted(_))
        ));
        assert_eq!(
            registry.verify_and_consume(&p, &context, 120, &TestVerifier),
            Ok(ConsumeOutcome::DuplicateNoop)
        );
    }

    #[test]
    fn nonce_reuse_with_different_proof_is_rejected() {
        let context = sample_context();
        let c = challenge(&context, 16, 100, 200);
        let grant = proof(c.clone(), ConsentAction::Grant, 110);
        let withdraw = proof(c.clone(), ConsentAction::Withdraw, 111);
        let mut registry = ChallengeRegistry::default();
        registry.register(c, 120).unwrap();
        registry.verify_and_consume(&grant, &context, 120, &TestVerifier).unwrap();
        assert_eq!(
            registry.verify_and_consume(&withdraw, &context, 120, &TestVerifier),
            Err(ConsentError::NonceReplayConflict)
        );
    }

    #[test]
    fn duplicate_challenge_nonce_is_rejected_at_registration() {
        let context = sample_context();
        let c = challenge(&context, 17, 100, 200);
        let mut registry = ChallengeRegistry::default();
        registry.register(c.clone(), 120).unwrap();
        assert_eq!(
            registry.register(c, 120),
            Err(ConsentError::ChallengeNonceAlreadyIssued)
        );
    }

    #[test]
    fn no_event_means_not_granted_not_declined() {
        let context = sample_context();
        let result = reduce_current_consent(&context, &[]).unwrap();
        assert_eq!(result.state, ConsentState::NotGranted);
        assert_eq!(result.last_transition_at_unix, None);
    }

    #[test]
    fn withdrawal_supersedes_earlier_grant() {
        let context = sample_context();
        let grant = verified(&context, 18, ConsentAction::Grant, 100, 110, 120);
        let withdraw = verified(&context, 19, ConsentAction::Withdraw, 121, 130, 140);
        let result = reduce_current_consent(&context, &[grant, withdraw]).unwrap();
        assert_eq!(result.state, ConsentState::Withdrawn);
        assert_eq!(result.last_transition_at_unix, Some(130));
    }

    #[test]
    fn fresh_grant_can_follow_withdrawal() {
        let context = sample_context();
        let grant = verified(&context, 20, ConsentAction::Grant, 100, 110, 120);
        let withdraw = verified(&context, 21, ConsentAction::Withdraw, 121, 130, 140);
        let regrant = verified(&context, 22, ConsentAction::Grant, 141, 150, 160);
        let result = reduce_current_consent(&context, &[grant, withdraw, regrant]).unwrap();
        assert_eq!(result.state, ConsentState::Granted);
    }

    #[test]
    fn same_time_opposing_actions_fail_closed() {
        let context = sample_context();
        let grant = verified(&context, 23, ConsentAction::Grant, 100, 110, 120);
        let withdraw = verified(&context, 24, ConsentAction::Withdraw, 100, 110, 120);
        let result = reduce_current_consent(&context, &[grant, withdraw]).unwrap();
        assert_eq!(result.state, ConsentState::Conflict);
    }

    #[test]
    fn changed_terms_require_new_grant() {
        let original = sample_context();
        let old_grant = verified(&original, 25, ConsentAction::Grant, 100, 110, 120);
        let mut current = original.clone();
        current.terms_digest = [0x99; 32];
        let result = reduce_current_consent(&current, &[old_grant]).unwrap();
        assert_eq!(result.state, ConsentState::NotGranted);
    }

    #[test]
    fn exact_duplicate_event_is_idempotent_in_reducer() {
        let context = sample_context();
        let grant = verified(&context, 26, ConsentAction::Grant, 100, 110, 120);
        let result = reduce_current_consent(&context, &[grant.clone(), grant]).unwrap();
        assert_eq!(result.state, ConsentState::Granted);
    }

    #[test]
    fn events_from_another_circle_are_rejected_by_reducer() {
        let context = sample_context();
        let mut other = context.clone();
        other.circle_ref = [0xA1; 32];
        let event = verified(&other, 27, ConsentAction::Grant, 100, 110, 120);
        assert_eq!(
            reduce_current_consent(&context, &[event]),
            Err(ConsentError::ContextMismatch("circle_ref"))
        );
    }

    #[test]
    fn future_terms_are_not_implicitly_consented() {
        let old = sample_context();
        let old_grant = verified(&old, 28, ConsentAction::Grant, 100, 110, 120);
        let mut new_terms = old.clone();
        new_terms.terms_digest = [0xB2; 32];
        let result = reduce_current_consent(&new_terms, &[old_grant]).unwrap();
        assert_eq!(result.state, ConsentState::NotGranted);
    }
}
