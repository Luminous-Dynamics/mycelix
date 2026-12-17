// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
//! DAB experiment receipts attached to the canonical Mycelix-DeSci evidence stream.
//! Design eligibility is not a scientific conclusion.

use crate::scientific_events::{ArtifactAvailability, ArtifactId, ClaimId, ContentHash, EvidenceArtifact};
use crate::{Error, Result};
use chrono::{DateTime, Utc};
use serde::{Deserialize, Serialize};
use uuid::Uuid;

pub const DAB_RECEIPT_SCHEMA_VERSION: u32 = 1;
pub const DAB_RECEIPT_MEDIA_TYPE: &str = "application/vnd.luminous.dab-experiment-receipt+json;version=1";

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DabStudyDesign {
    Observational, ProspectivePrediction, RandomizedIntervention, ControlledIntervention,
    SelectivePerturbation, ControlledInduction, Restoration, IndependentReplication,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DabCapability {
    Association, ProspectivePrediction, InterventionEffect, Necessity, Sufficiency,
    Restoration, IndependentReplication,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DabModality {
    MembraneVoltage, ExtracellularField, Calcium, IonFlux, Biochemical,
    Mechanical, Morphology, Environmental, ModelledState,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DabArtifactReference {
    /// Lowercase 64-character BLAKE3 digest of the exact payload.
    pub blake3_hex: String,
    pub media_type: String,
    pub locator: String,
    pub license: Option<String>,
    pub availability: ArtifactAvailability,
}
impl DabArtifactReference {
    pub fn validate(&self) -> Result<()> {
        let valid_hash = self.blake3_hex.len() == 64
            && self.blake3_hex.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b));
        if !valid_hash || self.media_type.trim().is_empty() || self.locator.trim().is_empty() {
            return Err(Error::Validation("invalid DAB artifact reference".into()));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DabPreRegistration {
    pub uri: String,
    pub frozen_at: DateTime<Utc>,
    pub artifact: DabArtifactReference,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DabInstrumentCalibration {
    pub instrument_id: String,
    pub modality: DabModality,
    pub calibration_artifact: DabArtifactReference,
    pub calibrated_at: DateTime<Utc>,
    pub valid_until: Option<DateTime<Utc>>,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DabStudyArtifacts {
    pub protocol: DabArtifactReference,
    pub dataset_manifest: DabArtifactReference,
    pub analysis_source: DabArtifactReference,
    pub environment_lock: DabArtifactReference,
    pub result_bundle: DabArtifactReference,
    pub raw_data: Vec<DabArtifactReference>,
}
impl DabStudyArtifacts {
    fn validate(&self) -> Result<()> {
        self.protocol.validate()?;
        self.dataset_manifest.validate()?;
        self.analysis_source.validate()?;
        self.environment_lock.validate()?;
        self.result_bundle.validate()?;
        for item in &self.raw_data { item.validate()?; }
        Ok(())
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DabDatasetSplit {
    pub training_manifest: DabArtifactReference,
    pub evaluation_manifest: DabArtifactReference,
    pub split_audit: DabArtifactReference,
    pub grouping_axis: String,
    /// Declaration only: the referenced split-audit payload must be reviewed.
    pub groups_disjoint: bool,
}
impl DabDatasetSplit {
    fn validate(&self) -> Result<bool> {
        self.training_manifest.validate()?;
        self.evaluation_manifest.validate()?;
        self.split_audit.validate()?;
        if self.grouping_axis.trim().is_empty() {
            return Err(Error::Validation("empty biological grouping axis".into()));
        }
        Ok(self.groups_disjoint
            && self.training_manifest.blake3_hex != self.evaluation_manifest.blake3_hex)
    }
}
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DabExperimentalControls {
    pub sham_control: bool,
    pub negative_control: bool,
    pub positive_control: bool,
    pub orthogonal_measurement: bool,
    pub target_engagement_verified: bool,
    pub rescue_or_reversal: bool,
    pub blinded_outcome_assessment: bool,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DabPrimaryOutcome {
    pub name: String,
    pub estimand: String,
    pub effect_estimate: f64,
    pub standard_error: f64,
    pub interval_lower: f64,
    pub interval_upper: f64,
    pub interval_level: f64,
    pub interval_method: String,
}
impl DabPrimaryOutcome {
    fn validate(&self) -> Result<()> {
        let finite = self.effect_estimate.is_finite() && self.standard_error.is_finite()
            && self.interval_lower.is_finite() && self.interval_upper.is_finite()
            && self.interval_level.is_finite();
        if self.name.trim().is_empty() || self.estimand.trim().is_empty() || !finite
            || self.standard_error < 0.0 || !(0.0 < self.interval_level && self.interval_level < 1.0)
            || self.interval_lower > self.interval_upper
            || self.interval_method.trim().is_empty() {
            return Err(Error::Validation("invalid DAB primary outcome or interval metadata".into()));
        }
        Ok(())
    }
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DabReplicationProvenance {
    pub original_study_id: Uuid,
    pub original_laboratory_id: String,
    pub original_dataset_manifest: DabArtifactReference,
    pub independence_audit: DabArtifactReference,
    /// Declaration that must be substantiated by the referenced audit and external review.
    pub independent_units_disjoint: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DabExperimentReceipt {
    pub schema_version: u32,
    pub study_id: Uuid,
    pub claim_id: ClaimId,
    pub title: String,
    pub laboratory_id: String,
    pub design: DabStudyDesign,
    pub created_at: DateTime<Utc>,
    pub data_collection_started_at: DateTime<Utc>,
    pub data_collection_ended_at: DateTime<Utc>,
    pub protocol_version: String,
    pub preregistration: Option<DabPreRegistration>,
    pub outcome_first_accessed_at: Option<DateTime<Utc>>,
    pub model_frozen_at: Option<DateTime<Utc>>,
    pub artifacts: DabStudyArtifacts,
    pub modalities: Vec<DabModality>,
    pub instruments: Vec<DabInstrumentCalibration>,
    pub independent_unit: String,
    pub independent_unit_count: u64,
    pub observation_count: u64,
    pub split: Option<DabDatasetSplit>,
    pub controls: DabExperimentalControls,
    /// Content-addressed measurement payload documenting target engagement.
    /// Required for mechanistic necessity/sufficiency/restoration claims.
    pub target_engagement_artifact: Option<DabArtifactReference>,
    /// Content-addressed orthogonal phenotype/measurement payload.
    /// A Boolean flag alone cannot satisfy the mechanistic evidence gate.
    pub orthogonal_outcome_artifact: Option<DabArtifactReference>,
    pub induction_without_upstream_driver: bool,
    pub recovery_outcome_preregistered: bool,
    pub replication: Option<DabReplicationProvenance>,
    pub primary_outcome: DabPrimaryOutcome,
    pub requested_capabilities: Vec<DabCapability>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DabEvidenceIssueCode {
    InvalidStructure, MissingModality, DuplicateModality, MissingIndependentUnits,
    ObservationCountBelowIndependentUnits, MissingCalibration, CalibrationExpired,
    InvalidPrimaryOutcome, MissingPreRegistration, PreRegistrationAfterOutcomeAccess,
    ModelNotFrozenBeforeOutcome, MissingOrInvalidSplit, MissingControl,
    MissingTargetEngagement, MissingTargetEngagementArtifact,
    MissingOrthogonalMeasurement, MissingOrthogonalOutcomeArtifact, MissingInductionIsolation,
    MissingRescueOrReversal, MissingRecoveryRegistration, MissingReplicationProvenance,
    SameLaboratoryReplication, SameStudyReplication, SameDatasetReplication,
    MissingIndependenceAudit, NonDisjointIndependentUnits, NoRequestedCapabilities,
    DuplicateRequestedCapability, UnsupportedCapability,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DabEvidenceIssue {
    pub code: DabEvidenceIssueCode,
    pub capability: Option<DabCapability>,
    pub message: String,
}
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DabEvidenceAudit {
    /// Syntax and required-field validation only; payloads were not fetched here.
    pub receipt_structure_valid: bool,
    /// Declared design prerequisites only, never a scientific truth score.
    pub design_eligible_capabilities: Vec<DabCapability>,
    pub design_ineligible_capabilities: Vec<DabCapability>,
    pub issues: Vec<DabEvidenceIssue>,
}
fn issue(issues: &mut Vec<DabEvidenceIssue>, code: DabEvidenceIssueCode,
         capability: Option<DabCapability>, message: &str) {
    issues.push(DabEvidenceIssue { code, capability, message: message.into() });
}

impl DabExperimentReceipt {
    /// Structural validation deliberately permits negative and inconclusive outcomes.
    pub fn validate_structure(&self) -> Result<()> {
        if self.schema_version != DAB_RECEIPT_SCHEMA_VERSION {
            return Err(Error::Validation("unsupported DAB receipt schema version".into()));
        }
        if self.title.trim().is_empty() || self.laboratory_id.trim().is_empty()
            || self.protocol_version.trim().is_empty() || self.independent_unit.trim().is_empty() {
            return Err(Error::Validation("DAB receipt identity fields cannot be empty".into()));
        }
        if self.data_collection_ended_at < self.data_collection_started_at {
            return Err(Error::Validation("data collection end precedes its start".into()));
        }
        self.artifacts.validate()?;
        self.primary_outcome.validate()?;
        if let Some(reg) = &self.preregistration {
            if reg.uri.trim().is_empty() { return Err(Error::Validation("empty preregistration URI".into())); }
            reg.artifact.validate()?;
        }
        for instrument in &self.instruments {
            if instrument.instrument_id.trim().is_empty() {
                return Err(Error::Validation("empty instrument identifier".into()));
            }
            instrument.calibration_artifact.validate()?;
            if instrument.valid_until.as_ref().is_some_and(|until| until < &instrument.calibrated_at) {
                return Err(Error::Validation("calibration expires before calibration date".into()));
            }
        }
        if let Some(artifact) = &self.target_engagement_artifact { artifact.validate()?; }
        if let Some(artifact) = &self.orthogonal_outcome_artifact { artifact.validate()?; }
        if let Some(split) = &self.split { split.validate()?; }
        if let Some(rep) = &self.replication {
            if rep.original_laboratory_id.trim().is_empty() {
                return Err(Error::Validation("empty original replication laboratory".into()));
            }
            rep.original_dataset_manifest.validate()?;
            rep.independence_audit.validate()?;
        }
        Ok(())
    }

    /// Reports only whether declared prerequisites meet a conservative claim-specific gate.
    pub fn audit(&self) -> DabEvidenceAudit {
        let mut issues = Vec::new();
        let structure_ok = self.validate_structure().is_ok();
        if !structure_ok {
            issue(&mut issues, DabEvidenceIssueCode::InvalidStructure, None,
                "Receipt structure, artifact reference or primary outcome validation failed.");
        }

        let mut modalities = self.modalities.clone();
        modalities.sort();
        modalities.dedup();
        let modalities_ok = !modalities.is_empty() && modalities.len() == self.modalities.len();
        if self.modalities.is_empty() {
            issue(&mut issues, DabEvidenceIssueCode::MissingModality, None, "At least one modality is required.");
        } else if modalities.len() != self.modalities.len() {
            issue(&mut issues, DabEvidenceIssueCode::DuplicateModality, None, "Modalities must be unique.");
        }

        let units_ok = self.independent_unit_count > 0
            && self.observation_count >= self.independent_unit_count;
        if self.independent_unit_count == 0 {
            issue(&mut issues, DabEvidenceIssueCode::MissingIndependentUnits, None,
                "Independent sampling-unit count must be declared.");
        } else if self.observation_count < self.independent_unit_count {
            issue(&mut issues, DabEvidenceIssueCode::ObservationCountBelowIndependentUnits, None,
                "Observation count is below independent-unit count.");
        }

        let outcome_ok = self.primary_outcome.validate().is_ok();
        if !outcome_ok {
            issue(&mut issues, DabEvidenceIssueCode::InvalidPrimaryOutcome, None,
                "Primary estimand or uncertainty metadata is invalid.");
        }

        // Every physical modality must map to a current calibration record.
        // ModelledState is exempt; historical datasets must preserve their original
        // instrument metadata in this same receipt.
        let missing_calibration = self.modalities.iter().any(|modality| {
            *modality != DabModality::ModelledState
                && !self.instruments.iter().any(|instrument| instrument.modality == *modality)
        });
        let expired_calibration = self.instruments.iter().any(|instrument| {
            instrument.calibrated_at > self.data_collection_started_at
                || instrument.valid_until.as_ref().is_some_and(|until| until < &self.data_collection_ended_at)
        });
        let calibration_ok = !missing_calibration && !expired_calibration;
        if missing_calibration {
            issue(&mut issues, DabEvidenceIssueCode::MissingCalibration, None,
                "Every physical modality needs a calibration reference.");
        }
        if expired_calibration {
            issue(&mut issues, DabEvidenceIssueCode::CalibrationExpired, None,
                "Instrument calibration must cover the data-collection period.");
        }

        let target_engagement_artifact_ok = self.target_engagement_artifact
            .as_ref().map(|artifact| artifact.validate().is_ok()).unwrap_or(false);
        let orthogonal_outcome_artifact_ok = self.orthogonal_outcome_artifact
            .as_ref().map(|artifact| artifact.validate().is_ok()).unwrap_or(false);

        let base_ok = structure_ok && modalities_ok && units_ok && outcome_ok && calibration_ok;
        let prereg_before_outcome = self.preregistration.as_ref()
            .zip(self.outcome_first_accessed_at.as_ref())
            .map(|(reg, access)| &reg.frozen_at < access)
            .unwrap_or(false);
        let model_frozen_before_outcome = self.model_frozen_at.as_ref()
            .zip(self.outcome_first_accessed_at.as_ref())
            .map(|(frozen, access)| frozen < access)
            .unwrap_or(false);
        let split_ok = self.split.as_ref().and_then(|split| split.validate().ok()).unwrap_or(false);

        if self.requested_capabilities.is_empty() {
            issue(&mut issues, DabEvidenceIssueCode::NoRequestedCapabilities, None,
                "At least one capability must be requested.");
        }
        let mut unique_caps = self.requested_capabilities.clone();
        unique_caps.sort();
        unique_caps.dedup();
        if unique_caps.len() != self.requested_capabilities.len() {
            issue(&mut issues, DabEvidenceIssueCode::DuplicateRequestedCapability, None,
                "Requested capabilities must be unique.");
        }

        let mut eligible = Vec::new();
        let mut ineligible = Vec::new();
        for capability in self.requested_capabilities.iter().copied() {
            let ok = match capability {
                DabCapability::Association => base_ok,
                DabCapability::ProspectivePrediction => {
                    if self.preregistration.is_none() {
                        issue(&mut issues, DabEvidenceIssueCode::MissingPreRegistration, Some(capability),
                            "Prospective prediction requires preregistration.");
                    } else if !prereg_before_outcome {
                        issue(&mut issues, DabEvidenceIssueCode::PreRegistrationAfterOutcomeAccess, Some(capability),
                            "Preregistration must precede first evaluation-outcome access.");
                    }
                    if !model_frozen_before_outcome {
                        issue(&mut issues, DabEvidenceIssueCode::ModelNotFrozenBeforeOutcome, Some(capability),
                            "Model and analysis must be frozen before outcome access.");
                    }
                    if !split_ok {
                        issue(&mut issues, DabEvidenceIssueCode::MissingOrInvalidSplit, Some(capability),
                            "A group-disjoint split audit and distinct manifests are required.");
                    }
                    self.design == DabStudyDesign::ProspectivePrediction && prereg_before_outcome
                        && model_frozen_before_outcome && split_ok && base_ok
                }
                DabCapability::InterventionEffect => {
                    let design = matches!(self.design, DabStudyDesign::RandomizedIntervention
                        | DabStudyDesign::ControlledIntervention | DabStudyDesign::SelectivePerturbation
                        | DabStudyDesign::ControlledInduction | DabStudyDesign::Restoration);
                    let control = self.controls.sham_control || self.controls.negative_control;
                    if !control {
                        issue(&mut issues, DabEvidenceIssueCode::MissingControl, Some(capability),
                            "Intervention effect requires a sham or negative control.");
                    }
                    design && control && base_ok
                }
                DabCapability::Necessity => {
                    let ok = self.design == DabStudyDesign::SelectivePerturbation && prereg_before_outcome
                        && self.controls.sham_control && self.controls.target_engagement_verified
                        && target_engagement_artifact_ok
                        && self.controls.orthogonal_measurement && orthogonal_outcome_artifact_ok;
                    if !self.controls.sham_control {
                        issue(&mut issues, DabEvidenceIssueCode::MissingControl, Some(capability), "Necessity requires a sham control.");
                    }
                    if !self.controls.target_engagement_verified {
                        issue(&mut issues, DabEvidenceIssueCode::MissingTargetEngagement, Some(capability), "Necessity requires target engagement.");
                    }
                    if !target_engagement_artifact_ok {
                        issue(&mut issues, DabEvidenceIssueCode::MissingTargetEngagementArtifact, Some(capability), "Necessity requires a content-addressed target-engagement artifact.");
                    }
                    if !self.controls.orthogonal_measurement {
                        issue(&mut issues, DabEvidenceIssueCode::MissingOrthogonalMeasurement, Some(capability), "Necessity requires orthogonal measurement.");
                    }
                    if !orthogonal_outcome_artifact_ok {
                        issue(&mut issues, DabEvidenceIssueCode::MissingOrthogonalOutcomeArtifact, Some(capability), "Necessity requires a content-addressed orthogonal-outcome artifact.");
                    }
                    if !prereg_before_outcome {
                        issue(&mut issues, DabEvidenceIssueCode::MissingPreRegistration, Some(capability), "Necessity requires preregistration before outcome access.");
                    }
                    ok && base_ok
                }
                DabCapability::Sufficiency => {
                    let ok = self.design == DabStudyDesign::ControlledInduction && prereg_before_outcome
                        && self.controls.sham_control && self.controls.target_engagement_verified
                        && target_engagement_artifact_ok && self.controls.orthogonal_measurement
                        && orthogonal_outcome_artifact_ok && self.induction_without_upstream_driver;
                    if !self.induction_without_upstream_driver {
                        issue(&mut issues, DabEvidenceIssueCode::MissingInductionIsolation, Some(capability), "Sufficiency requires isolated induction.");
                    }
                    if !self.controls.sham_control {
                        issue(&mut issues, DabEvidenceIssueCode::MissingControl, Some(capability), "Sufficiency requires a sham control.");
                    }
                    if !self.controls.target_engagement_verified {
                        issue(&mut issues, DabEvidenceIssueCode::MissingTargetEngagement, Some(capability), "Sufficiency requires target engagement.");
                    }
                    if !target_engagement_artifact_ok {
                        issue(&mut issues, DabEvidenceIssueCode::MissingTargetEngagementArtifact, Some(capability), "Sufficiency requires a content-addressed target-engagement artifact.");
                    }
                    if !self.controls.orthogonal_measurement {
                        issue(&mut issues, DabEvidenceIssueCode::MissingOrthogonalMeasurement, Some(capability), "Sufficiency requires orthogonal measurement.");
                    }
                    if !orthogonal_outcome_artifact_ok {
                        issue(&mut issues, DabEvidenceIssueCode::MissingOrthogonalOutcomeArtifact, Some(capability), "Sufficiency requires a content-addressed orthogonal-outcome artifact.");
                    }
                    ok && base_ok
                }
                DabCapability::Restoration => {
                    let ok = self.design == DabStudyDesign::Restoration && prereg_before_outcome
                        && self.controls.rescue_or_reversal && self.controls.target_engagement_verified
                        && target_engagement_artifact_ok && self.controls.orthogonal_measurement
                        && orthogonal_outcome_artifact_ok && self.recovery_outcome_preregistered;
                    if !self.controls.rescue_or_reversal {
                        issue(&mut issues, DabEvidenceIssueCode::MissingRescueOrReversal, Some(capability), "Restoration requires rescue or reversal.");
                    }
                    if !self.controls.target_engagement_verified {
                        issue(&mut issues, DabEvidenceIssueCode::MissingTargetEngagement, Some(capability), "Restoration requires target engagement.");
                    }
                    if !target_engagement_artifact_ok {
                        issue(&mut issues, DabEvidenceIssueCode::MissingTargetEngagementArtifact, Some(capability), "Restoration requires a content-addressed target-engagement artifact.");
                    }
                    if !self.controls.orthogonal_measurement {
                        issue(&mut issues, DabEvidenceIssueCode::MissingOrthogonalMeasurement, Some(capability), "Restoration requires orthogonal measurement.");
                    }
                    if !orthogonal_outcome_artifact_ok {
                        issue(&mut issues, DabEvidenceIssueCode::MissingOrthogonalOutcomeArtifact, Some(capability), "Restoration requires a content-addressed orthogonal-outcome artifact.");
                    }
                    if !self.recovery_outcome_preregistered {
                        issue(&mut issues, DabEvidenceIssueCode::MissingRecoveryRegistration, Some(capability), "Recovery endpoint must be preregistered.");
                    }
                    ok && base_ok
                }
                DabCapability::IndependentReplication => {
                    let valid = self.replication.as_ref().map(|rep| {
                        rep.original_study_id != self.study_id
                            && rep.original_laboratory_id != self.laboratory_id
                            && rep.original_dataset_manifest.blake3_hex != self.artifacts.dataset_manifest.blake3_hex
                            && rep.independence_audit.validate().is_ok()
                            && rep.independent_units_disjoint
                    }).unwrap_or(false);
                    if let Some(rep) = &self.replication {
                        if rep.original_study_id == self.study_id {
                            issue(&mut issues, DabEvidenceIssueCode::SameStudyReplication, Some(capability), "Replication study ID must differ.");
                        }
                        if rep.original_laboratory_id == self.laboratory_id {
                            issue(&mut issues, DabEvidenceIssueCode::SameLaboratoryReplication, Some(capability), "Replication laboratory must differ.");
                        }
                        if rep.original_dataset_manifest.blake3_hex == self.artifacts.dataset_manifest.blake3_hex {
                            issue(&mut issues, DabEvidenceIssueCode::SameDatasetReplication, Some(capability), "Replication dataset manifest must differ.");
                        }
                        if rep.independence_audit.validate().is_err() {
                            issue(&mut issues, DabEvidenceIssueCode::MissingIndependenceAudit, Some(capability), "Independent-unit audit artifact is invalid or missing.");
                        }
                        if !rep.independent_units_disjoint {
                            issue(&mut issues, DabEvidenceIssueCode::NonDisjointIndependentUnits, Some(capability), "Independent units must be disjoint.");
                        }
                    } else {
                        issue(&mut issues, DabEvidenceIssueCode::MissingReplicationProvenance, Some(capability), "Replication provenance is required.");
                    }
                    self.design == DabStudyDesign::IndependentReplication && valid && base_ok
                }
            };
            if ok { eligible.push(capability); } else {
                ineligible.push(capability);
                if !issues.iter().any(|item| item.capability == Some(capability)) {
                    issue(&mut issues, DabEvidenceIssueCode::UnsupportedCapability, Some(capability),
                        "Declared design and provenance prerequisites are not met.");
                }
            }
        }
        eligible.sort();
        eligible.dedup();
        ineligible.sort();
        ineligible.dedup();
        DabEvidenceAudit {
            receipt_structure_valid: structure_ok,
            design_eligible_capabilities: eligible,
            design_ineligible_capabilities: ineligible,
            issues,
        }
    }

    /// Wrap the receipt as an ordinary Mycelix-DeSci EvidenceArtifact.
    /// Negative and inconclusive experiments are still archivable.
    /// The digest covers the versioned struct's serde_json bytes; it does not
    /// verify the remote payloads referenced within the receipt.
    pub fn to_evidence_artifact(
        &self,
        locator: impl Into<String>,
        license: Option<String>,
        availability: ArtifactAvailability,
    ) -> Result<EvidenceArtifact> {
        self.validate_structure()?;
        let bytes = serde_json::to_vec(self)?;
        let artifact = EvidenceArtifact {
            id: ArtifactId::new(),
            content_hash: ContentHash::digest(&bytes),
            media_type: DAB_RECEIPT_MEDIA_TYPE.to_string(),
            locator: locator.into(),
            license,
            availability,
        };
        artifact.validate()?;
        Ok(artifact)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn artifact(label: &str) -> DabArtifactReference {
        DabArtifactReference {
            blake3_hex: blake3::hash(label.as_bytes()).to_hex().to_string(),
            media_type: "application/octet-stream".into(),
            locator: format!("urn:test:{label}"),
            license: Some("CC0-1.0".into()),
            availability: ArtifactAvailability::Public,
        }
    }
    fn base() -> DabExperimentReceipt {
        DabExperimentReceipt {
            schema_version: DAB_RECEIPT_SCHEMA_VERSION,
            study_id: Uuid::new_v4(), claim_id: ClaimId::new(),
            title: "Synthetic bioelectric fixture (not a biological study)".into(),
            laboratory_id: "synthetic-lab".into(), design: DabStudyDesign::Observational,
            created_at: Utc::now(), data_collection_started_at: Utc::now()-chrono::Duration::days(2), data_collection_ended_at: Utc::now(), protocol_version: "dab-bench/0.5.0".into(),
            preregistration: None, outcome_first_accessed_at: None, model_frozen_at: None,
            artifacts: DabStudyArtifacts {
                protocol: artifact("protocol"), dataset_manifest: artifact("dataset"),
                analysis_source: artifact("analysis"), environment_lock: artifact("environment"),
                result_bundle: artifact("results"), raw_data: vec![artifact("raw-data")],
            },
            modalities: vec![DabModality::MembraneVoltage, DabModality::Calcium],
            instruments: vec![
                DabInstrumentCalibration { instrument_id:"synthetic-electrode".into(),
                    modality:DabModality::MembraneVoltage, calibration_artifact:artifact("voltage-cal"),
                    calibrated_at:Utc::now()-chrono::Duration::days(2), valid_until:Some(Utc::now()+chrono::Duration::days(30)) },
                DabInstrumentCalibration { instrument_id:"synthetic-calcium-camera".into(),
                    modality:DabModality::Calcium, calibration_artifact:artifact("calcium-cal"),
                    calibrated_at:Utc::now()-chrono::Duration::days(2), valid_until:Some(Utc::now()+chrono::Duration::days(30)) },
            ],
            independent_unit:"biological_replicate".into(), independent_unit_count:12, observation_count:120,
            split:None, controls:DabExperimentalControls::default(),
            target_engagement_artifact:None, orthogonal_outcome_artifact:None,
            induction_without_upstream_driver:false, recovery_outcome_preregistered:false,
            replication:None,
            primary_outcome:DabPrimaryOutcome { name:"growth_rate".into(),
                estimand:"difference in mean growth rate".into(), effect_estimate:0.2,
                standard_error:0.05, interval_lower:0.1, interval_upper:0.3,
                interval_level:0.95, interval_method:"synthetic Wald interval".into() },
            requested_capabilities:vec![DabCapability::Association],
        }
    }
    fn add_mechanistic_evidence(receipt: &mut DabExperimentReceipt) {
        receipt.target_engagement_artifact = Some(artifact("target-engagement"));
        receipt.orthogonal_outcome_artifact = Some(artifact("orthogonal-outcome"));
    }
    fn preregister(receipt: &mut DabExperimentReceipt) {
        let now=Utc::now();
        receipt.preregistration=Some(DabPreRegistration { uri:"urn:test:preregistration".into(),
            frozen_at:now-chrono::Duration::days(2), artifact:artifact("preregistration") });
        receipt.outcome_first_accessed_at=Some(now-chrono::Duration::days(1));
    }

    #[test] fn association_gate_is_not_a_truth_score() {
        assert_eq!(base().audit().design_eligible_capabilities,vec![DabCapability::Association]);
    }
    #[test] fn malformed_digest_fails_closed() {
        let mut r=base(); r.artifacts.dataset_manifest.blake3_hex="bad".into();
        assert!(!r.audit().receipt_structure_valid);
    }
    #[test] fn invalid_primary_interval_fails_closed() {
        let mut r=base(); r.primary_outcome.interval_lower=0.2; r.primary_outcome.interval_upper=0.1;
        assert!(r.audit().design_ineligible_capabilities.contains(&DabCapability::Association));
    }
    #[test] fn necessity_requires_target_engagement() {
        let mut r=base(); preregister(&mut r); r.design=DabStudyDesign::SelectivePerturbation;
        r.controls.sham_control=true; r.controls.target_engagement_verified=true; r.controls.orthogonal_measurement=true;
        add_mechanistic_evidence(&mut r);
        r.requested_capabilities=vec![DabCapability::Necessity];
        assert_eq!(r.audit().design_eligible_capabilities,vec![DabCapability::Necessity]);
        r.controls.target_engagement_verified=false;
        assert!(r.audit().design_ineligible_capabilities.contains(&DabCapability::Necessity));
    }
    #[test] fn sufficiency_requires_isolated_induction() {
        let mut r=base(); preregister(&mut r); r.design=DabStudyDesign::ControlledInduction;
        r.controls.sham_control=true; r.controls.target_engagement_verified=true;
        r.controls.orthogonal_measurement=true; r.induction_without_upstream_driver=true;
        add_mechanistic_evidence(&mut r);
        r.requested_capabilities=vec![DabCapability::Sufficiency];
        assert_eq!(r.audit().design_eligible_capabilities,vec![DabCapability::Sufficiency]);
    }
    #[test] fn restoration_requires_rescue_and_preregistered_recovery() {
        let mut r=base(); preregister(&mut r); r.design=DabStudyDesign::Restoration;
        r.controls.rescue_or_reversal=true; r.controls.target_engagement_verified=true;
        r.controls.orthogonal_measurement=true; r.recovery_outcome_preregistered=true;
        add_mechanistic_evidence(&mut r);
        r.requested_capabilities=vec![DabCapability::Restoration];
        assert_eq!(r.audit().design_eligible_capabilities,vec![DabCapability::Restoration]);
    }
    #[test] fn prospective_prediction_rejects_manifest_overlap() {
        let mut r=base(); preregister(&mut r); r.design=DabStudyDesign::ProspectivePrediction;
        r.model_frozen_at=Some(Utc::now()-chrono::Duration::days(1));
        r.split=Some(DabDatasetSplit { training_manifest:artifact("same"), evaluation_manifest:artifact("same"),
            split_audit:artifact("split"), grouping_axis:"biological_replicate".into(), groups_disjoint:true });
        r.requested_capabilities=vec![DabCapability::ProspectivePrediction];
        assert!(r.audit().design_ineligible_capabilities.contains(&DabCapability::ProspectivePrediction));
    }
    #[test] fn replication_requires_distinct_study_lab_data_and_units() {
        let mut r=base(); r.design=DabStudyDesign::IndependentReplication;
        r.replication=Some(DabReplicationProvenance { original_study_id:Uuid::new_v4(),
            original_laboratory_id:"independent-lab".into(), original_dataset_manifest:artifact("old-dataset"),
            independence_audit:artifact("independence-audit"), independent_units_disjoint:true });
        r.requested_capabilities=vec![DabCapability::IndependentReplication];
        assert_eq!(r.audit().design_eligible_capabilities,vec![DabCapability::IndependentReplication]);
        r.replication.as_mut().unwrap().independent_units_disjoint=false;
        assert!(r.audit().design_ineligible_capabilities.contains(&DabCapability::IndependentReplication));
    }
    #[test] fn receipt_becomes_canonical_evidence_artifact() {
        let artifact=base().to_evidence_artifact("urn:test:receipt",Some("CC0-1.0".into()),ArtifactAvailability::Public).unwrap();
        assert_eq!(artifact.media_type,DAB_RECEIPT_MEDIA_TYPE);
        assert!(artifact.validate().is_ok());
    }
    #[test] fn negative_result_remains_archivable() {
        let mut r=base(); r.primary_outcome.effect_estimate=0.0;
        r.primary_outcome.interval_lower=-0.1; r.primary_outcome.interval_upper=0.1;
        assert!(r.to_evidence_artifact("urn:test:negative",None,ArtifactAvailability::Public).is_ok());
    }
    #[test] fn expired_calibration_blocks_association_eligibility() {
        let mut r=base(); r.instruments[0].valid_until=Some(Utc::now()-chrono::Duration::days(1));
        assert!(r.audit().design_ineligible_capabilities.contains(&DabCapability::Association));
    }
    #[test] fn bootstrap_interval_may_exclude_point_estimate() {
        let mut r=base();
        r.primary_outcome.effect_estimate=0.25;
        r.primary_outcome.interval_lower=-0.10;
        r.primary_outcome.interval_upper=0.20;
        assert!(r.audit().design_eligible_capabilities.contains(&DabCapability::Association));
    }
    #[test] fn collection_end_must_not_precede_start() {
        let mut r=base();
        r.data_collection_ended_at=r.data_collection_started_at-chrono::Duration::seconds(1);
        assert!(!r.audit().receipt_structure_valid);
    }

    #[test] fn mechanistic_booleans_without_artifacts_do_not_satisfy_claim_gate() {
        let mut r=base(); preregister(&mut r); r.design=DabStudyDesign::SelectivePerturbation;
        r.controls.sham_control=true; r.controls.target_engagement_verified=true; r.controls.orthogonal_measurement=true;
        r.requested_capabilities=vec![DabCapability::Necessity];
        let audit=r.audit();
        assert!(audit.design_ineligible_capabilities.contains(&DabCapability::Necessity));
        assert!(audit.issues.iter().any(|x| x.code==DabEvidenceIssueCode::MissingTargetEngagementArtifact));
        assert!(audit.issues.iter().any(|x| x.code==DabEvidenceIssueCode::MissingOrthogonalOutcomeArtifact));
    }
}
