// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Typed evidence and assurance contracts for economic model outputs.
//! This module validates metadata; it does not execute inference or authorize action.

#![allow(missing_docs)]

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ClaimKind { Descriptive, Predictive, Mechanistic, Causal }

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AssuranceStatus {
    ExactWithinDeclaredModel,
    EmpiricallySupported,
    CausalIdentifiedWithinDeclaredDesign,
    PartiallyIdentified,
    SensitivityDependent,
    NotIdentified,
    ResourceLimited,
    Unsupported,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VerificationMethod { ExhaustiveOracle, IndependentChecker, AnalyticBound, SimulationOnly, NotVerified }

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EvidenceBasis {
    SyntheticKnownTruth,
    ObservationalData,
    RandomizedExperiment,
    NaturalExperiment,
    ExternalReplication,
    Mixed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UncertaintySource {
    Sampling, Measurement, InitialPopulation, ParameterEstimation, Reduction,
    NetworkStructure, CommonShock, ModelMisspecification, Missingness, Other,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum EvidenceUpdate {
    HardCondition { variable_id: String, value_id: String },
    SoftLikelihood { variable_id: String, likelihood: f64 },
    StructuralIntervention {
        mechanism_id: String,
        intervention_id: String,
        design_reference: String,
        assumptions: Vec<String>,
    },
    StructuralRevision { structure_id: String, source_reference: String, reason: String },
}

impl EvidenceUpdate {
    fn validate(&self) -> Result<(), ModelAssuranceError> {
        match self {
            Self::HardCondition { variable_id, value_id } => {
                required("variable_id", variable_id)?;
                required("value_id", value_id)
            }
            Self::SoftLikelihood { variable_id, likelihood } => {
                required("variable_id", variable_id)?;
                if likelihood.is_finite() && *likelihood >= 0.0 { Ok(()) }
                else { Err(ModelAssuranceError::InvalidLikelihood) }
            }
            Self::StructuralIntervention { mechanism_id, intervention_id, design_reference, assumptions } => {
                required("mechanism_id", mechanism_id)?;
                required("intervention_id", intervention_id)?;
                required("design_reference", design_reference)?;
                assumptions_valid(assumptions)
            }
            Self::StructuralRevision { structure_id, source_reference, reason } => {
                required("structure_id", structure_id)?;
                required("source_reference", source_reference)?;
                required("reason", reason)
            }
        }
    }
}

/// A typed context applied to a compiled model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EvidenceContext {
    pub context_id: String,
    pub updates: Vec<EvidenceUpdate>,
}

impl EvidenceContext {
    pub fn validate(&self) -> Result<(), ModelAssuranceError> {
        required("context_id", &self.context_id)?;
        let mut hard = BTreeMap::<&str, &str>::new();
        for update in &self.updates {
            update.validate()?;
            if let EvidenceUpdate::HardCondition { variable_id, value_id } = update {
                if let Some(previous) = hard.insert(variable_id.as_str(), value_id.as_str()) {
                    if previous != value_id.as_str() {
                        return Err(ModelAssuranceError::ConflictingHardConditions(variable_id.clone()));
                    }
                }
            }
        }
        Ok(())
    }

    /// Structural revisions invalidate compiled plans; hard/soft reuse is backend-specific.
    pub fn requires_structural_recompile(&self) -> bool {
        self.updates.iter().any(|u| matches!(u, EvidenceUpdate::StructuralRevision { .. }))
    }
}

/// Declared question/estimand; metadata only, not an executable query plan.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModelQueryContract {
    pub query_id: String,
    pub estimand: String,
    pub population_scope: String,
    pub outcome: String,
    pub unit_of_analysis: String,
    pub horizon_steps: Option<u64>,
    pub outcome_dimensions: Vec<String>,
}

impl ModelQueryContract {
    pub fn validate(&self) -> Result<(), ModelAssuranceError> {
        required("query_id", &self.query_id)?;
        required("estimand", &self.estimand)?;
        required("population_scope", &self.population_scope)?;
        required("outcome", &self.outcome)?;
        required("unit_of_analysis", &self.unit_of_analysis)?;
        for d in &self.outcome_dimensions { required("outcome_dimension", d)?; }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DataProvenance {
    pub source_id: String,
    pub source_version: String,
    pub population_scope: String,
    pub sampling_design: String,
    pub source_reference: String,
    pub time_window: Option<String>,
    pub preprocessing_fingerprint: Option<String>,
}

impl DataProvenance {
    pub fn validate(&self) -> Result<(), ModelAssuranceError> {
        required("source_id", &self.source_id)?;
        required("source_version", &self.source_version)?;
        required("population_scope", &self.population_scope)?;
        required("sampling_design", &self.sampling_design)?;
        required("source_reference", &self.source_reference)
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UncertaintyComponent {
    pub source: UncertaintySource,
    pub lower: f64,
    pub upper: f64,
    pub units: String,
    pub scope: String,
}

impl UncertaintyComponent {
    pub fn validate(&self) -> Result<(), ModelAssuranceError> {
        if !self.lower.is_finite() || !self.upper.is_finite() || self.lower > self.upper {
            return Err(ModelAssuranceError::InvalidUncertaintyBounds);
        }
        required("uncertainty_units", &self.units)?;
        required("uncertainty_scope", &self.scope)
    }
}

/// Evidence-qualified output receipt. It is never an authorization to act.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ModelAssuranceReceipt {
    /// Wire-format version for this receipt contract.
    pub schema_version: u16,
    pub receipt_id: String,
    pub model_fingerprint: String,
    pub query: ModelQueryContract,
    pub context: EvidenceContext,
    pub claim_kind: ClaimKind,
    pub status: AssuranceStatus,
    pub verification: VerificationMethod,
    pub evidence_basis: EvidenceBasis,
    pub identification_design: Option<String>,
    /// Versioned validation protocol or independent evaluation record for empirical support.
    pub validation_protocol_reference: Option<String>,
    pub provenance: Vec<DataProvenance>,
    pub assumptions: Vec<String>,
    pub uncertainty: Vec<UncertaintyComponent>,
    pub limitations: Vec<String>,
    pub result_reference: Option<String>,
}

impl ModelAssuranceReceipt {
    pub fn validate(&self) -> Result<(), ModelAssuranceError> {
        if self.schema_version != 1 {
            return Err(ModelAssuranceError::UnsupportedSchemaVersion(self.schema_version));
        }
        required("receipt_id", &self.receipt_id)?;
        required("model_fingerprint", &self.model_fingerprint)?;
        self.query.validate()?;
        self.context.validate()?;
        if self.provenance.is_empty() { return Err(ModelAssuranceError::MissingProvenance); }
        for p in &self.provenance { p.validate()?; }
        assumptions_valid(&self.assumptions)?;
        if self.limitations.is_empty() { return Err(ModelAssuranceError::MissingLimitations); }
        for u in &self.uncertainty { u.validate()?; }
        if let Some(r) = &self.result_reference { required("result_reference", r)?; }
        if let Some(d) = &self.identification_design { required("identification_design", d)?; }
        if let Some(v) = &self.validation_protocol_reference {
            required("validation_protocol_reference", v)?;
        }
        if self.status == AssuranceStatus::EmpiricallySupported {
            if self.evidence_basis == EvidenceBasis::SyntheticKnownTruth {
                return Err(ModelAssuranceError::SimulationCannotSupportEmpiricalClaim);
            }
            if self.validation_protocol_reference.is_none() {
                return Err(ModelAssuranceError::MissingEmpiricalValidationProtocol);
            }
        }
        match (self.claim_kind, self.status) {
            (ClaimKind::Causal, AssuranceStatus::ExactWithinDeclaredModel)
            | (ClaimKind::Causal, AssuranceStatus::EmpiricallySupported)
            | (ClaimKind::Descriptive | ClaimKind::Predictive | ClaimKind::Mechanistic,
                AssuranceStatus::CausalIdentifiedWithinDeclaredDesign) => {
                return Err(ModelAssuranceError::IncompatibleClaimAndStatus);
            }
            (ClaimKind::Causal, AssuranceStatus::CausalIdentifiedWithinDeclaredDesign)
                if self.identification_design.is_none() => return Err(ModelAssuranceError::MissingCausalDesign),
            _ => {}
        }
        if self.status == AssuranceStatus::ExactWithinDeclaredModel
            && !matches!(self.verification, VerificationMethod::ExhaustiveOracle | VerificationMethod::IndependentChecker | VerificationMethod::AnalyticBound) {
            return Err(ModelAssuranceError::InadequateExactVerification);
        }
        Ok(())
    }
}

/// Identity fields which must match before a compiled plan can be reused.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CompiledPlanDescriptor {
    pub structure_fingerprint: String,
    pub query_fingerprint: String,
    pub backend_id: String,
    pub backend_version: String,
    pub numeric_semantics: String,
}

impl CompiledPlanDescriptor {
    pub fn validate(&self) -> Result<(), ModelAssuranceError> {
        required("structure_fingerprint", &self.structure_fingerprint)?;
        required("query_fingerprint", &self.query_fingerprint)?;
        required("backend_id", &self.backend_id)?;
        required("backend_version", &self.backend_version)?;
        required("numeric_semantics", &self.numeric_semantics)
    }

    pub fn requires_recompile(&self, context: &EvidenceContext) -> bool {
        context.requires_structural_recompile()
    }

    /// Return true only when every plan-identity component matches and the context
    /// does not contain a structural revision.
    pub fn can_reuse_for(
        &self,
        requested: &CompiledPlanDescriptor,
        context: &EvidenceContext,
    ) -> bool {
        self == requested && !self.requires_recompile(context)
    }
}

fn required(field: &'static str, value: &str) -> Result<(), ModelAssuranceError> {
    if value.trim().is_empty() { Err(ModelAssuranceError::EmptyField(field)) } else { Ok(()) }
}

fn assumptions_valid(values: &[String]) -> Result<(), ModelAssuranceError> {
    if values.is_empty() || values.iter().any(|v| v.trim().is_empty()) { Err(ModelAssuranceError::MissingAssumptions) } else { Ok(()) }
}

#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum ModelAssuranceError {
    #[error("required field is empty: {0}")]
    EmptyField(&'static str),
    #[error("conflicting hard conditions for variable: {0}")]
    ConflictingHardConditions(String),
    #[error("soft likelihood must be finite and non-negative")]
    InvalidLikelihood,
    #[error("uncertainty bounds must be finite and ordered")]
    InvalidUncertaintyBounds,
    #[error("explicit assumptions are required")]
    MissingAssumptions,
    #[error("claim kind and assurance status are incompatible")]
    IncompatibleClaimAndStatus,
    #[error("at least one data provenance record is required")]
    MissingProvenance,
    #[error("limitations must be stated explicitly")]
    MissingLimitations,
    #[error("exact-within-model claims require an oracle, independent checker, or analytic bound")]
    InadequateExactVerification,
    #[error("synthetic-only evidence cannot support an empirical claim")]
    SimulationCannotSupportEmpiricalClaim,
    #[error("causal identification requires a declared design reference")]
    MissingCausalDesign,
    #[error("empirical support requires a versioned validation protocol reference")]
    MissingEmpiricalValidationProtocol,
    #[error("unsupported model assurance receipt schema version: {0}")]
    UnsupportedSchemaVersion(u16),
}

#[cfg(test)]
#[path = "model_assurance_tests.rs"]
mod tests;
