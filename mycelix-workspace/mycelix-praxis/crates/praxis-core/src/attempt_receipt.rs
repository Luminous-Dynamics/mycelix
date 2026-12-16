// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root

//! Host-sealed, attempt-scoped execution receipts for Praxis assessment labs.
//!
//! This module verifies a bounded receipt format, not the truth of every guest
//! observation. Host launch facts and guest-reported facts remain separate
//! producer domains. Signature verification authenticates a receipt under a
//! caller-supplied key; it does not establish that key's authority or
//! independence. Credential issuance remains a separate, held boundary.

use crate::capability_assurance::{
    AssessmentOutcome, EvidenceKind, EvidenceManifest, EvidenceStorageScope,
};
use base64::{Engine as _, engine::general_purpose::STANDARD as BASE64_STANDARD};
use ed25519_dalek::{Signature, Signer, SigningKey, VerifyingKey};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::{HashMap, HashSet};

pub const ATTEMPT_RECEIPT_SCHEMA_VERSION: &str = "1.0.0";
const EVENT_DOMAIN: &[u8] = b"MYCELIX-PRAXIS-ATTEMPT-EVENT-V1\0";
const RECEIPT_DOMAIN: &[u8] = b"MYCELIX-PRAXIS-ATTEMPT-RECEIPT-V1\0";

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReceiptStatus {
    Sealed,
    Invalidated,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProducerDomain {
    Host,
    Guest,
    Candidate,
    Assessor,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CaptureMethod {
    HostProcessInspection,
    QmpQuery,
    SerialControlChannel,
    GuestValidator,
    CandidateSubmission,
    HumanAssessorRecord,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AttemptState {
    Prepared,
    ResetVerified,
    Launched,
    CandidateActive,
    CandidateClosed,
    Observed,
    Sealed,
    Invalidated,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AttemptEnvironmentBindingV1 {
    pub environment_id: String,
    pub runtime_profile: String,
    pub environment_digest_sha256: String,
    pub blueprint_id: String,
    pub blueprint_version: String,
    pub blueprint_digest_sha256: String,
    pub task_version: String,
    pub tool_policy_version: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct HostLaunchObservationV1 {
    pub qemu_binary: String,
    pub qemu_version: String,
    pub normalized_launch_args_digest_sha256: String,
    pub machine_type: String,
    pub vcpu_count: u32,
    pub memory_mib: u32,
    pub network_devices: Vec<String>,
    pub forwarded_ports: Vec<String>,
    pub shared_folder_devices: Vec<String>,
    pub guest_agent_enabled: bool,
    pub root_ephemeral: bool,
    pub read_only_store_image: bool,
    pub host_nix_store_mounted: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct HostLaunchPolicyV1 {
    pub require_no_network_devices: bool,
    pub require_no_forwarded_ports: bool,
    pub require_no_shared_folder_devices: bool,
    pub require_no_guest_agent: bool,
    pub require_ephemeral_root: bool,
    pub require_read_only_store_image: bool,
    pub prohibit_host_nix_store_mount: bool,
}

impl HostLaunchPolicyV1 {
    /// Policy for the current disposable offline Linux administration pilot.
    pub fn strict_offline_pilot() -> Self {
        Self {
            require_no_network_devices: true,
            require_no_forwarded_ports: true,
            require_no_shared_folder_devices: true,
            require_no_guest_agent: true,
            require_ephemeral_root: true,
            require_read_only_store_image: true,
            prohibit_host_nix_store_mount: true,
        }
    }

    fn validate(&self, observation: &HostLaunchObservationV1) -> Result<(), String> {
        if !self.require_no_network_devices
            || !self.require_no_forwarded_ports
            || !self.require_no_shared_folder_devices
            || !self.require_no_guest_agent
            || !self.require_ephemeral_root
            || !self.require_read_only_store_image
            || !self.prohibit_host_nix_store_mount
        {
            return Err(
                "offline pilot launch policy cannot weaken a required isolation invariant".into(),
            );
        }
        if self.require_no_network_devices && !observation.network_devices.is_empty() {
            return Err("host launch includes a prohibited network device".into());
        }
        if self.require_no_forwarded_ports && !observation.forwarded_ports.is_empty() {
            return Err("host launch includes a prohibited forwarded port".into());
        }
        if self.require_no_shared_folder_devices && !observation.shared_folder_devices.is_empty() {
            return Err("host launch includes a prohibited shared-folder device".into());
        }
        if self.require_no_guest_agent && observation.guest_agent_enabled {
            return Err("host launch unexpectedly enables the guest agent".into());
        }
        if self.require_ephemeral_root && !observation.root_ephemeral {
            return Err("host launch root is not ephemeral".into());
        }
        if self.require_read_only_store_image && !observation.read_only_store_image {
            return Err("host launch does not use a read-only store image".into());
        }
        if self.prohibit_host_nix_store_mount && observation.host_nix_store_mounted {
            return Err("host Nix store is mounted into the guest".into());
        }
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ObservationArtifactV1 {
    pub artifact_id: String,
    pub producer_domain: ProducerDomain,
    pub capture_method: CaptureMethod,
    pub schema_version: String,
    pub attempt_nonce: String,
    pub content_digest_sha256: String,
}

impl ObservationArtifactV1 {
    fn validate(&self, expected_nonce: &str) -> Result<(), String> {
        require_nonempty(&self.artifact_id, "artifact id")?;
        require_nonempty(&self.schema_version, "artifact schema version")?;
        if self.attempt_nonce != expected_nonce {
            return Err(format!(
                "artifact {} is bound to a different attempt nonce",
                self.artifact_id
            ));
        }
        validate_sha256(&self.content_digest_sha256, "artifact content digest")?;
        let valid_pair = matches!(
            (self.producer_domain, self.capture_method),
            (ProducerDomain::Host, CaptureMethod::HostProcessInspection)
                | (ProducerDomain::Host, CaptureMethod::QmpQuery)
                | (ProducerDomain::Host, CaptureMethod::SerialControlChannel)
                | (ProducerDomain::Guest, CaptureMethod::GuestValidator)
                | (
                    ProducerDomain::Candidate,
                    CaptureMethod::CandidateSubmission
                )
                | (ProducerDomain::Assessor, CaptureMethod::HumanAssessorRecord)
        );
        if !valid_pair {
            return Err(format!(
                "artifact {} has an incompatible producer domain and capture method",
                self.artifact_id
            ));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AttemptEventPayloadV1 {
    pub sequence: u64,
    pub state: AttemptState,
    pub producer_domain: ProducerDomain,
    pub attempt_nonce: String,
    pub timestamp_utc: String,
    pub host_monotonic_ns: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub previous_event_digest_sha256: Option<String>,
    pub artifact_ids: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AttemptEventV1 {
    pub payload: AttemptEventPayloadV1,
    pub event_digest_sha256: String,
}

impl AttemptEventV1 {
    /// Build an event digest using the versioned, typed JSON payload encoding.
    /// Struct field order is part of this v1 signing profile; arbitrary JSON
    /// canonicalization is deliberately not implied.
    pub fn from_payload(payload: AttemptEventPayloadV1) -> Result<Self, String> {
        let event_digest_sha256 = hash_domain_separated(EVENT_DOMAIN, &payload)?;
        Ok(Self {
            payload,
            event_digest_sha256,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReceiptSignatureAlgorithm {
    Ed25519,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ReceiptSignatureV1 {
    pub key_id: String,
    pub algorithm: ReceiptSignatureAlgorithm,
    pub value_base64: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct PraxisAttemptReceiptV1 {
    pub schema_version: String,
    pub receipt_status: ReceiptStatus,
    pub attempt_id: String,
    pub attempt_nonce: String,
    pub environment: AttemptEnvironmentBindingV1,
    pub launch_policy: HostLaunchPolicyV1,
    pub host_launch: HostLaunchObservationV1,
    pub artifacts: Vec<ObservationArtifactV1>,
    pub events: Vec<AttemptEventV1>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub supervisor_signature: Option<ReceiptSignatureV1>,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct UnsignedReceiptPayload<'a> {
    schema_version: &'a str,
    receipt_status: ReceiptStatus,
    attempt_id: &'a str,
    attempt_nonce: &'a str,
    environment: &'a AttemptEnvironmentBindingV1,
    launch_policy: &'a HostLaunchPolicyV1,
    host_launch: &'a HostLaunchObservationV1,
    artifacts: &'a [ObservationArtifactV1],
    events: &'a [AttemptEventV1],
}

impl PraxisAttemptReceiptV1 {
    /// Validate structure, event order, hashes, nonce binding and launch policy.
    /// This does not verify artifact bytes or the supervisor signature.
    pub fn validate(&self) -> Result<(), String> {
        if self.schema_version != ATTEMPT_RECEIPT_SCHEMA_VERSION {
            return Err("unsupported attempt receipt schema version".into());
        }
        require_nonempty(&self.attempt_id, "attempt id")?;
        validate_hex_32(&self.attempt_nonce, "attempt nonce")?;

        for (value, label) in [
            (&self.environment.environment_id, "environment id"),
            (&self.environment.runtime_profile, "runtime profile"),
            (&self.environment.blueprint_id, "blueprint id"),
            (&self.environment.blueprint_version, "blueprint version"),
            (&self.environment.task_version, "task version"),
            (&self.environment.tool_policy_version, "tool policy version"),
        ] {
            require_nonempty(value, label)?;
        }
        validate_sha256(
            &self.environment.environment_digest_sha256,
            "environment digest",
        )?;
        validate_sha256(
            &self.environment.blueprint_digest_sha256,
            "blueprint digest",
        )?;

        require_nonempty(&self.host_launch.qemu_binary, "QEMU binary")?;
        require_nonempty(&self.host_launch.qemu_version, "QEMU version")?;
        require_nonempty(&self.host_launch.machine_type, "QEMU machine type")?;
        validate_sha256(
            &self.host_launch.normalized_launch_args_digest_sha256,
            "normalized QEMU launch argument digest",
        )?;
        if self.host_launch.vcpu_count == 0 || self.host_launch.memory_mib == 0 {
            return Err("host launch must declare non-zero CPU and memory limits".into());
        }
        self.launch_policy.validate(&self.host_launch)?;

        if self.artifacts.is_empty() {
            return Err("attempt receipt requires at least one observation artifact".into());
        }
        let mut artifact_ids = HashSet::new();
        let artifacts_by_id: HashMap<&str, &ObservationArtifactV1> = self
            .artifacts
            .iter()
            .map(|artifact| (artifact.artifact_id.as_str(), artifact))
            .collect();
        for artifact in &self.artifacts {
            artifact.validate(&self.attempt_nonce)?;
            if !artifact_ids.insert(artifact.artifact_id.as_str()) {
                return Err("observation artifact identifiers must be unique".into());
            }
        }

        if self.events.len() < 2 {
            return Err(
                "attempt receipt must contain a prepared event and a terminal event".into(),
            );
        }
        let mut previous_digest: Option<String> = None;
        let mut previous_monotonic_ns: Option<u64> = None;
        let mut referenced_artifact_ids: HashSet<&str> = HashSet::new();
        let mut states = Vec::with_capacity(self.events.len());

        for (index, event) in self.events.iter().enumerate() {
            let payload = &event.payload;
            if payload.sequence != (index as u64) + 1 {
                return Err("attempt event sequence must be contiguous from one".into());
            }
            if payload.attempt_nonce != self.attempt_nonce {
                return Err("attempt event nonce does not match its receipt".into());
            }
            if payload.producer_domain != ProducerDomain::Host {
                return Err("lifecycle events must be recorded by the host supervisor".into());
            }
            chrono::DateTime::parse_from_rfc3339(&payload.timestamp_utc)
                .map_err(|_| "attempt event timestamp must be RFC3339".to_string())?;
            if let Some(previous) = previous_monotonic_ns {
                if payload.host_monotonic_ns <= previous {
                    return Err("host monotonic event time must increase strictly".into());
                }
            }
            if payload.previous_event_digest_sha256 != previous_digest {
                return Err("attempt event previous-digest link is broken".into());
            }
            validate_sha256(&event.event_digest_sha256, "event digest")?;
            let expected_digest = hash_domain_separated(EVENT_DOMAIN, payload)?;
            if event.event_digest_sha256 != expected_digest {
                return Err("attempt event digest does not match its payload".into());
            }
            let mut current_refs = HashSet::new();
            for artifact_id in &payload.artifact_ids {
                if !artifact_ids.contains(artifact_id.as_str()) {
                    return Err(format!("event references unknown artifact {artifact_id}"));
                }
                if !current_refs.insert(artifact_id.as_str()) {
                    return Err("an event cannot reference the same artifact more than once".into());
                }
                let artifact = artifacts_by_id
                    .get(artifact_id.as_str())
                    .copied()
                    .ok_or_else(|| format!("event references unknown artifact {artifact_id}"))?;
                let capture_phase_valid = match artifact.producer_domain {
                    ProducerDomain::Host => true,
                    ProducerDomain::Candidate => matches!(
                        payload.state,
                        AttemptState::CandidateClosed
                            | AttemptState::Observed
                            | AttemptState::Sealed
                    ),
                    ProducerDomain::Guest => {
                        matches!(payload.state, AttemptState::Observed | AttemptState::Sealed)
                    }
                    ProducerDomain::Assessor => payload.state == AttemptState::Sealed,
                };
                if !capture_phase_valid {
                    return Err(format!(
                        "{:?} evidence is referenced before its observation phase",
                        artifact.producer_domain
                    ));
                }
                referenced_artifact_ids.insert(artifact_id.as_str());
            }
            states.push(payload.state);
            previous_digest = Some(event.event_digest_sha256.clone());
            previous_monotonic_ns = Some(payload.host_monotonic_ns);
        }

        if states.first() != Some(&AttemptState::Prepared) {
            return Err("attempt lifecycle must begin with prepared".into());
        }
        let expected_terminal = match self.receipt_status {
            ReceiptStatus::Sealed => AttemptState::Sealed,
            ReceiptStatus::Invalidated => AttemptState::Invalidated,
        };
        if states.last().copied() != Some(expected_terminal) {
            return Err("receipt status does not match its terminal event".into());
        }

        let normal = [
            AttemptState::Prepared,
            AttemptState::ResetVerified,
            AttemptState::Launched,
            AttemptState::CandidateActive,
            AttemptState::CandidateClosed,
            AttemptState::Observed,
            AttemptState::Sealed,
        ];
        match self.receipt_status {
            ReceiptStatus::Sealed if states.as_slice() != normal => {
                return Err("sealed receipt must contain the complete ordered lifecycle".into());
            }
            ReceiptStatus::Invalidated => {
                if states.last() != Some(&AttemptState::Invalidated)
                    || states.len() > normal.len()
                    || states.len() < 2
                    || states[..states.len() - 1] != normal[..states.len() - 1]
                {
                    return Err(
                        "invalidated receipt must terminate a valid lifecycle prefix".into(),
                    );
                }
            }
            _ => {}
        }

        if self.receipt_status == ReceiptStatus::Sealed
            && referenced_artifact_ids.len() != artifact_ids.len()
        {
            return Err("sealed event chain must reference every declared artifact".into());
        }
        Ok(())
    }

    /// Rehash an artifact's actual bytes. Digest strings alone do not prove
    /// that a referenced artifact exists or that its bytes match.
    pub fn verify_artifact_bytes(
        artifact: &ObservationArtifactV1,
        bytes: &[u8],
    ) -> Result<(), String> {
        let actual = sha256_reference(bytes);
        if actual != artifact.content_digest_sha256 {
            return Err(format!("artifact {} digest mismatch", artifact.artifact_id));
        }
        Ok(())
    }

    /// Verify every declared artifact against its actual bytes.
    /// Missing and unexpected bundle entries both fail closed.
    pub fn verify_artifact_bundle_bytes(
        &self,
        artifact_bytes: &HashMap<String, Vec<u8>>,
    ) -> Result<(), String> {
        self.validate()?;
        let declared_ids: HashSet<&str> = self
            .artifacts
            .iter()
            .map(|artifact| artifact.artifact_id.as_str())
            .collect();

        for artifact in &self.artifacts {
            let bytes = artifact_bytes
                .get(&artifact.artifact_id)
                .ok_or_else(|| format!("missing bytes for artifact {}", artifact.artifact_id))?;
            Self::verify_artifact_bytes(artifact, bytes)?;
        }
        for artifact_id in artifact_bytes.keys() {
            if !declared_ids.contains(artifact_id.as_str()) {
                return Err(format!(
                    "unexpected bytes for undeclared artifact {artifact_id}"
                ));
            }
        }
        Ok(())
    }

    /// Verify the receipt signature and the exact artifact bundle together.
    /// This is the preferred integrity entry point for a sealed receipt.
    pub fn verify_integrity(
        &self,
        expected_key_id: &str,
        verifying_key: &VerifyingKey,
        artifact_bytes: &HashMap<String, Vec<u8>>,
    ) -> Result<(), String> {
        self.verify_signature(expected_key_id, verifying_key)?;
        self.verify_artifact_bundle_bytes(artifact_bytes)
    }

    /// Verify this receipt and bind it to a unique EnvironmentRecord
    /// artifact in the capability Evidence Manifest.
    ///
    /// The source contract is required so the manifest's semantic bindings are
    /// checked here rather than left as an easy-to-forget caller obligation.
    /// Receipt bytes are hashed as stored; the manifest artifact digest must
    /// bind those exact bytes.
    pub fn verify_against_manifest(
        &self,
        manifest: &EvidenceManifest,
        contract: &crate::capability_assurance::AssessmentContract,
        receipt_artifact_id: &str,
        receipt_bytes: &[u8],
        expected_key_id: &str,
        verifying_key: &VerifyingKey,
        observation_artifact_bytes: &HashMap<String, Vec<u8>>,
    ) -> Result<(), String> {
        self.verify_integrity(expected_key_id, verifying_key, observation_artifact_bytes)?;
        require_nonempty(receipt_artifact_id, "attempt receipt artifact id")?;

        let decoded_receipt: PraxisAttemptReceiptV1 = serde_json::from_slice(receipt_bytes)
            .map_err(|error| format!("stored receipt bytes are not valid v1 JSON: {error}"))?;
        if decoded_receipt != *self {
            return Err("stored receipt bytes do not encode the verified receipt object".into());
        }

        if manifest.attempt_id != self.attempt_id {
            return Err("attempt receipt ID does not match the evidence manifest".into());
        }
        if manifest.decision.issued_as_capability_claim {
            return Err("attempt receipts cannot bypass the capability issuance hold".into());
        }
        if manifest.environment.environment_id != self.environment.environment_id
            || manifest.environment.runtime_profile != self.environment.runtime_profile
            || manifest.environment.environment_digest != self.environment.environment_digest_sha256
            || manifest.environment.blueprint_id != self.environment.blueprint_id
            || manifest.environment.blueprint_version != self.environment.blueprint_version
            || manifest.environment.blueprint_digest != self.environment.blueprint_digest_sha256
            || manifest.environment.task_version != self.environment.task_version
            || manifest.environment.tool_policy_version != self.environment.tool_policy_version
        {
            return Err(
                "attempt receipt environment binding differs from the evidence manifest".into(),
            );
        }
        if self.receipt_status == ReceiptStatus::Invalidated {
            if !matches!(
                manifest.decision.outcome,
                AssessmentOutcome::Invalidated | AssessmentOutcome::InsufficientEvidence
            ) {
                return Err(
                    "an invalidated host attempt cannot support a positive assessment outcome"
                        .into(),
                );
            }
            if manifest.criterion_results.iter().any(|result| {
                !matches!(
                    result.outcome,
                    AssessmentOutcome::Invalidated | AssessmentOutcome::InsufficientEvidence
                )
            }) {
                return Err(
                    "an invalidated host attempt cannot contain graded criterion results".into(),
                );
            }
        }

        let matching_artifacts: Vec<_> = manifest
            .artifacts
            .iter()
            .filter(|artifact| artifact.id == receipt_artifact_id)
            .collect();
        if matching_artifacts.len() != 1 {
            return Err(
                "evidence manifest must contain exactly one attempt receipt artifact reference"
                    .into(),
            );
        }
        let receipt_artifact = matching_artifacts[0];
        if receipt_artifact.kind != EvidenceKind::EnvironmentRecord {
            return Err("attempt receipt must be referenced as an environment record".into());
        }
        if receipt_artifact.storage_scope != EvidenceStorageScope::IndependentCustodian {
            return Err(
                "attempt receipt must be stored under independent custodian control".into(),
            );
        }
        if receipt_artifact.digest != sha256_reference(receipt_bytes) {
            return Err(
                "evidence manifest attempt receipt digest does not match stored bytes".into(),
            );
        }
        manifest
            .validate_against(contract)
            .map_err(|error| format!("evidence manifest validation failed: {error}"))?;
        Ok(())
    }

    fn signing_payload(&self) -> Result<Vec<u8>, String> {
        let payload = UnsignedReceiptPayload {
            schema_version: &self.schema_version,
            receipt_status: self.receipt_status,
            attempt_id: &self.attempt_id,
            attempt_nonce: &self.attempt_nonce,
            environment: &self.environment,
            launch_policy: &self.launch_policy,
            host_launch: &self.host_launch,
            artifacts: &self.artifacts,
            events: &self.events,
        };
        let mut bytes = Vec::from(RECEIPT_DOMAIN);
        bytes.extend(
            serde_json::to_vec(&payload)
                .map_err(|error| format!("could not encode receipt payload: {error}"))?,
        );
        Ok(bytes)
    }

    /// Sign the exact versioned receipt payload with a host-supervisor key.
    /// Key custody and key authority are external policy obligations.
    pub fn sign(&mut self, key_id: &str, signing_key: &SigningKey) -> Result<(), String> {
        self.validate()?;
        require_nonempty(key_id, "supervisor key id")?;
        let signature = signing_key.sign(&self.signing_payload()?);
        self.supervisor_signature = Some(ReceiptSignatureV1 {
            key_id: key_id.to_string(),
            algorithm: ReceiptSignatureAlgorithm::Ed25519,
            value_base64: BASE64_STANDARD.encode(signature.to_bytes()),
        });
        Ok(())
    }

    /// Verify signature against a caller-selected trusted key id and key.
    /// Success authenticates this payload under that supplied key only; it
    /// does not establish scheme authority, supervisor independence or guest truth.
    pub fn verify_signature(
        &self,
        expected_key_id: &str,
        verifying_key: &VerifyingKey,
    ) -> Result<(), String> {
        self.validate()?;
        let signature_record = self
            .supervisor_signature
            .as_ref()
            .ok_or_else(|| "attempt receipt has no supervisor signature".to_string())?;
        if signature_record.key_id != expected_key_id {
            return Err("supervisor signature key id is not trusted by caller policy".into());
        }
        if signature_record.algorithm != ReceiptSignatureAlgorithm::Ed25519 {
            return Err("unsupported supervisor signature algorithm".into());
        }
        let signature_bytes = BASE64_STANDARD
            .decode(&signature_record.value_base64)
            .map_err(|_| "supervisor signature is not valid base64".to_string())?;
        let signature = Signature::from_slice(&signature_bytes)
            .map_err(|_| "supervisor signature has an invalid Ed25519 length".to_string())?;
        verifying_key
            .verify_strict(&self.signing_payload()?, &signature)
            .map_err(|_| "supervisor signature verification failed".to_string())
    }
}

fn hash_domain_separated<T: Serialize>(domain: &[u8], value: &T) -> Result<String, String> {
    let encoded = serde_json::to_vec(value)
        .map_err(|error| format!("could not encode signed value: {error}"))?;
    let mut hasher = Sha256::new();
    hasher.update(domain);
    hasher.update(encoded);
    Ok(format!("sha256:{}", lower_hex(&hasher.finalize())))
}

pub fn sha256_reference(bytes: &[u8]) -> String {
    let digest = Sha256::digest(bytes);
    format!("sha256:{}", lower_hex(&digest))
}

fn lower_hex(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut output = String::with_capacity(bytes.len() * 2);
    for value in bytes {
        let byte = *value;
        output.push(HEX[(byte >> 4) as usize] as char);
        output.push(HEX[(byte & 0x0f) as usize] as char);
    }
    output
}

fn validate_hex_32(value: &str, label: &str) -> Result<(), String> {
    if value.len() != 64
        || !value
            .bytes()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
    {
        return Err(format!("{label} must be 32 bytes of lowercase hexadecimal"));
    }
    Ok(())
}

fn validate_sha256(value: &str, label: &str) -> Result<(), String> {
    let digest = value
        .strip_prefix("sha256:")
        .ok_or_else(|| format!("{label} must use the sha256: prefix"))?;
    validate_hex_32(digest, label)
}

fn require_nonempty(value: &str, label: &str) -> Result<(), String> {
    if value.trim().is_empty() {
        return Err(format!("{label} must be non-empty"));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const EVIDENCE_MANIFEST_JSON: &str =
        include_str!("../../../examples/capability-assurance/evidence-manifest.json");
    const ASSESSMENT_CONTRACT_JSON: &str =
        include_str!("../../../examples/capability-assurance/assessment-contract.json");

    fn contract_fixture() -> crate::capability_assurance::AssessmentContract {
        serde_json::from_str(ASSESSMENT_CONTRACT_JSON).expect("typed assessment contract fixture")
    }

    fn digest(byte: char) -> String {
        format!("sha256:{}", byte.to_string().repeat(64))
    }

    fn artifact(
        id: &str,
        producer_domain: ProducerDomain,
        capture_method: CaptureMethod,
        nonce: &str,
    ) -> ObservationArtifactV1 {
        ObservationArtifactV1 {
            artifact_id: id.into(),
            producer_domain,
            capture_method,
            schema_version: "1.0.0".into(),
            attempt_nonce: nonce.into(),
            content_digest_sha256: digest('a'),
        }
    }

    fn event(
        sequence: u64,
        state: AttemptState,
        nonce: &str,
        previous: Option<String>,
        monotonic_ns: u64,
        artifact_ids: Vec<String>,
    ) -> AttemptEventV1 {
        AttemptEventV1::from_payload(AttemptEventPayloadV1 {
            sequence,
            state,
            producer_domain: ProducerDomain::Host,
            attempt_nonce: nonce.into(),
            timestamp_utc: format!("2026-12-16T10:00:{:02}Z", sequence),
            host_monotonic_ns: monotonic_ns,
            previous_event_digest_sha256: previous,
            artifact_ids,
        })
        .expect("test event should encode")
    }

    fn rehash_event_chain(events: &mut [AttemptEventV1]) {
        let mut previous = None;
        for (index, event) in events.iter_mut().enumerate() {
            let mut payload = event.payload.clone();
            payload.sequence = (index + 1) as u64;
            payload.previous_event_digest_sha256 = previous.clone();
            let next = AttemptEventV1::from_payload(payload).expect("event should rehash");
            previous = Some(next.event_digest_sha256.clone());
            *event = next;
        }
    }

    fn bind_test_artifact_bytes(value: &mut PraxisAttemptReceiptV1) -> HashMap<String, Vec<u8>> {
        let mut bytes_by_id = HashMap::new();
        for artifact in &mut value.artifacts {
            let bytes = format!("test artifact bytes: {}", artifact.artifact_id).into_bytes();
            artifact.content_digest_sha256 = sha256_reference(&bytes);
            bytes_by_id.insert(artifact.artifact_id.clone(), bytes);
        }
        bytes_by_id
    }

    fn manifest_bound_to_receipt(
        receipt: &PraxisAttemptReceiptV1,
        receipt_bytes: &[u8],
    ) -> EvidenceManifest {
        let mut manifest: EvidenceManifest =
            serde_json::from_str(EVIDENCE_MANIFEST_JSON).expect("typed evidence manifest fixture");
        manifest.attempt_id = receipt.attempt_id.clone();
        manifest.environment.environment_id = receipt.environment.environment_id.clone();
        manifest.environment.runtime_profile = receipt.environment.runtime_profile.clone();
        manifest.environment.environment_digest =
            receipt.environment.environment_digest_sha256.clone();
        manifest.environment.blueprint_id = receipt.environment.blueprint_id.clone();
        manifest.environment.blueprint_version = receipt.environment.blueprint_version.clone();
        manifest.environment.blueprint_digest = receipt.environment.blueprint_digest_sha256.clone();
        manifest.environment.task_version = receipt.environment.task_version.clone();
        manifest.environment.tool_policy_version = receipt.environment.tool_policy_version.clone();
        manifest
            .artifacts
            .push(crate::capability_assurance::EvidenceArtifact {
                id: "attempt-receipt".into(),
                kind: EvidenceKind::EnvironmentRecord,
                digest: sha256_reference(receipt_bytes),
                storage_scope:
                    crate::capability_assurance::EvidenceStorageScope::IndependentCustodian,
                captured_at: "2026-12-16T10:05:00Z".into(),
                description: Some("Host-signed attempt receipt".into()),
            });
        manifest
            .evidence_kinds_observed
            .push(EvidenceKind::EnvironmentRecord);
        manifest
    }

    fn make_signed_receipt() -> (
        PraxisAttemptReceiptV1,
        SigningKey,
        HashMap<String, Vec<u8>>,
        Vec<u8>,
    ) {
        let mut value = receipt();
        let artifact_bytes = bind_test_artifact_bytes(&mut value);
        let signing_key = SigningKey::from_bytes(&[31u8; 32]);
        value
            .sign("pilot-supervisor-key-v1", &signing_key)
            .expect("sign synthetic test receipt");
        let receipt_bytes = serde_json::to_vec(&value).expect("serialize signed synthetic receipt");
        (value, signing_key, artifact_bytes, receipt_bytes)
    }

    fn receipt() -> PraxisAttemptReceiptV1 {
        let nonce = "b".repeat(64);
        let artifacts = vec![
            artifact(
                "host-launch",
                ProducerDomain::Host,
                CaptureMethod::QmpQuery,
                &nonce,
            ),
            artifact(
                "guest-observation",
                ProducerDomain::Guest,
                CaptureMethod::GuestValidator,
                &nonce,
            ),
            artifact(
                "candidate-work",
                ProducerDomain::Candidate,
                CaptureMethod::CandidateSubmission,
                &nonce,
            ),
            artifact(
                "assessor-record",
                ProducerDomain::Assessor,
                CaptureMethod::HumanAssessorRecord,
                &nonce,
            ),
        ];
        let mut events = Vec::new();
        let states = [
            AttemptState::Prepared,
            AttemptState::ResetVerified,
            AttemptState::Launched,
            AttemptState::CandidateActive,
            AttemptState::CandidateClosed,
            AttemptState::Observed,
            AttemptState::Sealed,
        ];
        let refs = [
            vec![],
            vec![],
            vec!["host-launch".into()],
            vec![],
            vec!["candidate-work".into()],
            vec!["guest-observation".into()],
            vec![
                "host-launch".into(),
                "guest-observation".into(),
                "candidate-work".into(),
                "assessor-record".into(),
            ],
        ];
        let mut previous = None;
        for (index, state) in states.into_iter().enumerate() {
            let next = event(
                (index + 1) as u64,
                state,
                &nonce,
                previous.clone(),
                (index as u64 + 1) * 1_000,
                refs[index].clone(),
            );
            previous = Some(next.event_digest_sha256.clone());
            events.push(next);
        }

        PraxisAttemptReceiptV1 {
            schema_version: ATTEMPT_RECEIPT_SCHEMA_VERSION.into(),
            receipt_status: ReceiptStatus::Sealed,
            attempt_id: "attempt-20261216-0001".into(),
            attempt_nonce: nonce,
            environment: AttemptEnvironmentBindingV1 {
                environment_id: "praxis-linux-admin-lab".into(),
                runtime_profile: "nixos-26.05.20260102-x86_64-qemu".into(),
                environment_digest_sha256: digest('c'),
                blueprint_id: "linux-systems-administration".into(),
                blueprint_version: "1.0.0".into(),
                blueprint_digest_sha256: digest('d'),
                task_version: "fault-recovery-0.1.0".into(),
                tool_policy_version: "praxis-linux-admin-tool-policy@1.0.0".into(),
            },
            launch_policy: HostLaunchPolicyV1::strict_offline_pilot(),
            host_launch: HostLaunchObservationV1 {
                qemu_binary: "/nix/store/example-qemu/bin/qemu-system-x86_64".into(),
                qemu_version: "QEMU emulator version 10.0".into(),
                normalized_launch_args_digest_sha256: digest('e'),
                machine_type: "pc".into(),
                vcpu_count: 2,
                memory_mib: 2048,
                network_devices: vec![],
                forwarded_ports: vec![],
                shared_folder_devices: vec![],
                guest_agent_enabled: false,
                root_ephemeral: true,
                read_only_store_image: true,
                host_nix_store_mounted: false,
            },
            artifacts,
            events,
            supervisor_signature: None,
        }
    }

    #[test]
    fn invalidated_receipt_accepts_a_valid_lifecycle_prefix() {
        let mut value = receipt();
        value.receipt_status = ReceiptStatus::Invalidated;
        value.events.pop();
        let previous = value
            .events
            .last()
            .map(|event| event.event_digest_sha256.clone());
        value.events.push(event(
            7,
            AttemptState::Invalidated,
            &value.attempt_nonce,
            previous,
            7_000,
            vec![],
        ));
        value.validate().expect("valid invalidation prefix");
    }

    #[test]
    fn invalidated_receipt_rejects_a_lifecycle_gap() {
        let mut value = receipt();
        value.receipt_status = ReceiptStatus::Invalidated;
        value.events.pop();
        value.events[2].payload.state = AttemptState::CandidateActive;
        rehash_event_chain(&mut value.events);
        let previous = value
            .events
            .last()
            .map(|event| event.event_digest_sha256.clone());
        value.events.push(event(
            7,
            AttemptState::Invalidated,
            &value.attempt_nonce,
            previous,
            7_000,
            vec![],
        ));
        rehash_event_chain(&mut value.events);
        assert!(
            value
                .validate()
                .unwrap_err()
                .contains("valid lifecycle prefix")
        );
    }

    #[test]
    fn valid_offline_receipt_signs_and_verifies() {
        let mut value = receipt();
        value.validate().expect("valid structure");
        let signing_key = SigningKey::from_bytes(&[7u8; 32]);
        let verifying_key = signing_key.verifying_key();
        value
            .sign("pilot-supervisor-key-v1", &signing_key)
            .expect("sign");
        value
            .verify_signature("pilot-supervisor-key-v1", &verifying_key)
            .expect("valid signature");
    }

    #[test]
    fn verify_integrity_accepts_exact_signed_artifact_bundle() {
        let mut value = receipt();
        let artifacts = bind_test_artifact_bytes(&mut value);
        let signing_key = SigningKey::from_bytes(&[13u8; 32]);
        value.sign("pilot-supervisor-key-v1", &signing_key).unwrap();
        value
            .verify_integrity(
                "pilot-supervisor-key-v1",
                &signing_key.verifying_key(),
                &artifacts,
            )
            .expect("signature and every artifact byte should verify");
    }

    #[test]
    fn verify_integrity_rejects_missing_artifact_bytes() {
        let mut value = receipt();
        let mut artifacts = bind_test_artifact_bytes(&mut value);
        let signing_key = SigningKey::from_bytes(&[14u8; 32]);
        value.sign("pilot-supervisor-key-v1", &signing_key).unwrap();
        artifacts.remove("guest-observation");
        assert!(
            value
                .verify_integrity(
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifacts,
                )
                .unwrap_err()
                .contains("missing bytes")
        );
    }

    #[test]
    fn verify_integrity_rejects_extra_artifact_bytes() {
        let mut value = receipt();
        let mut artifacts = bind_test_artifact_bytes(&mut value);
        let signing_key = SigningKey::from_bytes(&[15u8; 32]);
        value.sign("pilot-supervisor-key-v1", &signing_key).unwrap();
        artifacts.insert("undeclared".into(), b"extra".to_vec());
        assert!(
            value
                .verify_integrity(
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifacts,
                )
                .unwrap_err()
                .contains("undeclared artifact")
        );
    }

    #[test]
    fn verify_integrity_rejects_modified_artifact_bytes() {
        let mut value = receipt();
        let mut artifacts = bind_test_artifact_bytes(&mut value);
        let signing_key = SigningKey::from_bytes(&[16u8; 32]);
        value.sign("pilot-supervisor-key-v1", &signing_key).unwrap();
        artifacts.insert("guest-observation".into(), b"substituted".to_vec());
        assert!(
            value
                .verify_integrity(
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifacts,
                )
                .unwrap_err()
                .contains("digest mismatch")
        );
    }

    #[test]
    fn signed_receipt_binds_to_exact_evidence_manifest() {
        let (value, signing_key, artifact_bytes, receipt_bytes) = make_signed_receipt();
        let contract = contract_fixture();
        let manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        value
            .verify_against_manifest(
                &manifest,
                &contract,
                "attempt-receipt",
                &receipt_bytes,
                "pilot-supervisor-key-v1",
                &signing_key.verifying_key(),
                &artifact_bytes,
            )
            .expect("receipt, manifest and artifact bytes should bind");
    }

    #[test]
    fn manifest_binding_rejects_attempt_id_mismatch() {
        let (value, signing_key, artifact_bytes, receipt_bytes) = make_signed_receipt();
        let contract = contract_fixture();
        let mut manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        manifest.attempt_id = "different-attempt".into();
        assert!(
            value
                .verify_against_manifest(
                    &manifest,
                    &contract,
                    "attempt-receipt",
                    &receipt_bytes,
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifact_bytes,
                )
                .unwrap_err()
                .contains("ID does not match")
        );
    }

    #[test]
    fn manifest_binding_rejects_environment_mismatch() {
        let (value, signing_key, artifact_bytes, receipt_bytes) = make_signed_receipt();
        let contract = contract_fixture();
        let mut manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        manifest.environment.runtime_profile.push_str("-altered");
        assert!(
            value
                .verify_against_manifest(
                    &manifest,
                    &contract,
                    "attempt-receipt",
                    &receipt_bytes,
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifact_bytes,
                )
                .unwrap_err()
                .contains("environment binding differs")
        );
    }

    #[test]
    fn manifest_binding_rejects_receipt_byte_digest_mismatch() {
        let (value, signing_key, artifact_bytes, receipt_bytes) = make_signed_receipt();
        let contract = contract_fixture();
        let mut manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        let receipt_artifact = manifest
            .artifacts
            .iter_mut()
            .find(|artifact| artifact.id == "attempt-receipt")
            .unwrap();
        receipt_artifact.digest = digest('f');
        assert!(
            value
                .verify_against_manifest(
                    &manifest,
                    &contract,
                    "attempt-receipt",
                    &receipt_bytes,
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifact_bytes,
                )
                .unwrap_err()
                .contains("digest does not match")
        );
    }

    #[test]
    fn manifest_binding_rejects_non_environment_record_receipt_reference() {
        let (value, signing_key, artifact_bytes, receipt_bytes) = make_signed_receipt();
        let contract = contract_fixture();
        let mut manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        let receipt_artifact = manifest
            .artifacts
            .iter_mut()
            .find(|artifact| artifact.id == "attempt-receipt")
            .unwrap();
        receipt_artifact.kind = EvidenceKind::TestResult;
        assert!(
            value
                .verify_against_manifest(
                    &manifest,
                    &contract,
                    "attempt-receipt",
                    &receipt_bytes,
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifact_bytes,
                )
                .unwrap_err()
                .contains("environment record")
        );
    }

    #[test]
    fn manifest_binding_rejects_receipt_without_independent_custody() {
        let (value, signing_key, artifact_bytes, receipt_bytes) = make_signed_receipt();
        let contract = contract_fixture();
        let mut manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        let receipt_artifact = manifest
            .artifacts
            .iter_mut()
            .find(|artifact| artifact.id == "attempt-receipt")
            .unwrap();
        receipt_artifact.storage_scope = EvidenceStorageScope::LearnerPrivate;
        assert!(
            value
                .verify_against_manifest(
                    &manifest,
                    &contract,
                    "attempt-receipt",
                    &receipt_bytes,
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifact_bytes,
                )
                .unwrap_err()
                .contains("independent custodian control")
        );
    }

    #[test]
    fn manifest_binding_rejects_duplicate_receipt_reference() {
        let (value, signing_key, artifact_bytes, receipt_bytes) = make_signed_receipt();
        let contract = contract_fixture();
        let mut manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        let mut duplicate = manifest
            .artifacts
            .iter()
            .find(|artifact| artifact.id == "attempt-receipt")
            .unwrap()
            .clone();
        duplicate.description = Some("Duplicate receipt reference".into());
        manifest.artifacts.push(duplicate);
        assert!(
            value
                .verify_against_manifest(
                    &manifest,
                    &contract,
                    "attempt-receipt",
                    &receipt_bytes,
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifact_bytes,
                )
                .unwrap_err()
                .contains("exactly one")
        );
    }

    #[test]
    fn invalidated_receipt_cannot_bind_to_positive_manifest_outcome() {
        let (mut value, signing_key, artifact_bytes, _) = make_signed_receipt();
        value.receipt_status = ReceiptStatus::Invalidated;
        value.events.pop();
        let previous = value
            .events
            .last()
            .map(|event| event.event_digest_sha256.clone());
        value.events.push(event(
            7,
            AttemptState::Invalidated,
            &value.attempt_nonce,
            previous,
            7_000,
            vec![],
        ));
        value
            .sign("pilot-supervisor-key-v1", &signing_key)
            .expect("sign invalidated synthetic receipt");
        let receipt_bytes = serde_json::to_vec(&value).expect("serialize invalidated receipt");
        let contract = contract_fixture();
        let mut manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        manifest.decision.outcome = AssessmentOutcome::Demonstrated;
        assert!(
            value
                .verify_against_manifest(
                    &manifest,
                    &contract,
                    "attempt-receipt",
                    &receipt_bytes,
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifact_bytes,
                )
                .unwrap_err()
                .contains("cannot support a positive assessment outcome")
        );
    }

    #[test]
    fn invalidated_receipt_rejects_per_criterion_grading_even_when_overall_is_insufficient() {
        let (mut value, signing_key, artifact_bytes, _) = make_signed_receipt();
        value.receipt_status = ReceiptStatus::Invalidated;
        value.events.pop();
        let previous = value
            .events
            .last()
            .map(|event| event.event_digest_sha256.clone());
        value.events.push(event(
            7,
            AttemptState::Invalidated,
            &value.attempt_nonce,
            previous,
            7_000,
            vec![],
        ));
        value
            .sign("pilot-supervisor-key-v1", &signing_key)
            .expect("sign invalidated synthetic receipt");
        let receipt_bytes = serde_json::to_vec(&value).expect("serialize invalidated receipt");
        let contract = contract_fixture();
        let mut manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        manifest.decision.outcome = AssessmentOutcome::InsufficientEvidence;
        for result in &mut manifest.criterion_results {
            result.outcome = AssessmentOutcome::InsufficientEvidence;
        }
        manifest.criterion_results[1].outcome = AssessmentOutcome::Demonstrated;
        assert!(
            value
                .verify_against_manifest(
                    &manifest,
                    &contract,
                    "attempt-receipt",
                    &receipt_bytes,
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifact_bytes,
                )
                .unwrap_err()
                .contains("cannot contain graded criterion results")
        );
    }

    #[test]
    fn manifest_binding_preserves_the_capability_issuance_hold() {
        let (value, signing_key, artifact_bytes, receipt_bytes) = make_signed_receipt();
        let contract = contract_fixture();
        let mut manifest = manifest_bound_to_receipt(&value, &receipt_bytes);
        manifest.decision.issued_as_capability_claim = true;
        assert!(
            value
                .verify_against_manifest(
                    &manifest,
                    &contract,
                    "attempt-receipt",
                    &receipt_bytes,
                    "pilot-supervisor-key-v1",
                    &signing_key.verifying_key(),
                    &artifact_bytes,
                )
                .unwrap_err()
                .contains("issuance hold")
        );
    }

    #[test]
    fn receipt_rejects_network_device_even_when_other_fields_are_safe() {
        let mut value = receipt();
        value
            .host_launch
            .network_devices
            .push("virtio-net-pci".into());
        assert!(value.validate().unwrap_err().contains("network device"));
    }

    #[test]
    fn receipt_rejects_host_nix_store_mount() {
        let mut value = receipt();
        value.host_launch.host_nix_store_mounted = true;
        assert!(value.validate().unwrap_err().contains("Nix store"));
    }

    #[test]
    fn receipt_rejects_forwarded_port() {
        let mut value = receipt();
        value
            .host_launch
            .forwarded_ports
            .push("127.0.0.1:2222".into());
        assert!(value.validate().unwrap_err().contains("forwarded port"));
    }

    #[test]
    fn receipt_cannot_weaken_its_own_launch_policy() {
        let mut value = receipt();
        value.launch_policy.require_no_network_devices = false;
        assert!(value.validate().unwrap_err().contains("cannot weaken"));
    }

    #[test]
    fn receipt_rejects_candidate_artifact_before_candidate_closed() {
        let mut value = receipt();
        value.events[2]
            .payload
            .artifact_ids
            .push("candidate-work".into());
        rehash_event_chain(&mut value.events);
        assert!(
            value
                .validate()
                .unwrap_err()
                .contains("Candidate evidence is referenced before its observation phase")
        );
    }

    #[test]
    fn receipt_rejects_guest_artifact_before_observation_phase() {
        let mut value = receipt();
        value.events[3]
            .payload
            .artifact_ids
            .push("guest-observation".into());
        rehash_event_chain(&mut value.events);
        assert!(
            value
                .validate()
                .unwrap_err()
                .contains("Guest evidence is referenced before its observation phase")
        );
    }

    #[test]
    fn receipt_rejects_assessor_artifact_before_seal() {
        let mut value = receipt();
        value.events[5]
            .payload
            .artifact_ids
            .push("assessor-record".into());
        rehash_event_chain(&mut value.events);
        assert!(
            value
                .validate()
                .unwrap_err()
                .contains("Assessor evidence is referenced before its observation phase")
        );
    }

    #[test]
    fn receipt_rejects_artifact_nonce_replay() {
        let mut value = receipt();
        value.artifacts[0].attempt_nonce = "f".repeat(64);
        assert!(
            value
                .validate()
                .unwrap_err()
                .contains("different attempt nonce")
        );
    }

    #[test]
    fn receipt_rejects_event_digest_tampering() {
        let mut value = receipt();
        value.events[3].payload.state = AttemptState::Observed;
        assert!(value.validate().unwrap_err().contains("event digest"));
    }

    #[test]
    fn receipt_rejects_broken_previous_event_link() {
        let mut value = receipt();
        value.events[2].payload.previous_event_digest_sha256 = Some(digest('f'));
        assert!(value.validate().unwrap_err().contains("previous-digest"));
    }

    #[test]
    fn receipt_rejects_reordered_lifecycle() {
        let mut value = receipt();
        value.events.swap(2, 3);
        assert!(value.validate().unwrap_err().contains("sequence"));
    }

    #[test]
    fn receipt_rejects_non_monotonic_host_time() {
        let mut value = receipt();
        value.events[4].payload.host_monotonic_ns = value.events[3].payload.host_monotonic_ns;
        assert!(value.validate().unwrap_err().contains("monotonic"));
    }

    #[test]
    fn receipt_rejects_seal_missing_an_artifact_reference() {
        let mut value = receipt();
        value.events[6].payload.artifact_ids.pop();
        value.events[6] = AttemptEventV1::from_payload(value.events[6].payload.clone()).unwrap();
        assert!(
            value
                .validate()
                .unwrap_err()
                .contains("reference every declared artifact")
        );
    }

    #[test]
    fn signature_rejects_modified_semantic_claim() {
        let mut value = receipt();
        let signing_key = SigningKey::from_bytes(&[9u8; 32]);
        value.sign("pilot-supervisor-key-v1", &signing_key).unwrap();
        value.host_launch.vcpu_count += 1;
        assert!(
            value
                .verify_signature("pilot-supervisor-key-v1", &signing_key.verifying_key())
                .unwrap_err()
                .contains("signature verification failed")
        );
    }

    #[test]
    fn signature_rejects_untrusted_key_id() {
        let mut value = receipt();
        let signing_key = SigningKey::from_bytes(&[11u8; 32]);
        value.sign("pilot-supervisor-key-v1", &signing_key).unwrap();
        assert!(
            value
                .verify_signature("different-key", &signing_key.verifying_key())
                .unwrap_err()
                .contains("key id")
        );
    }

    #[test]
    fn artifact_verification_recomputes_digest_from_bytes() {
        let bytes = b"host observed QEMU launch topology";
        let mut entry = artifact(
            "host-launch",
            ProducerDomain::Host,
            CaptureMethod::QmpQuery,
            &"b".repeat(64),
        );
        entry.content_digest_sha256 = sha256_reference(bytes);
        assert!(PraxisAttemptReceiptV1::verify_artifact_bytes(&entry, bytes).is_ok());
        assert!(PraxisAttemptReceiptV1::verify_artifact_bytes(&entry, b"tampered").is_err());
    }
}
