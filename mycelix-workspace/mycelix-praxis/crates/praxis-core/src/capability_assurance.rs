// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root

//! Native Rust contract and adjudication boundary for Praxis Capability Assurance.
//!
//! This module deliberately separates observed performance from credential issuance.
//! It validates versioned assessment/evidence inputs and derives a criterion-level
//! outcome, but always returns an issuance hold. It does not verify signatures,
//! issuer accreditation, assessor scheme authority, credential status, or identity
//! proofs. Proof of Learning / formative signals are intentionally not inputs here.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashSet};

const CONTRACT_VERSION: &str = "1.0.0";
const MANIFEST_VERSION: &str = "1.0.0";
const CHALLENGE_VERSION: &str = "1.0.0";

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AssessmentOutcome {
    Demonstrated,
    PartiallyDemonstrated,
    NotDemonstrated,
    InsufficientEvidence,
    Invalidated,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ScenarioFamilyKind {
    Routine,
    Fault,
    Transfer,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AiMode {
    OpenIntelligence,
    AiCollaboration,
    IndependentDemonstration,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AiTool {
    GenerativeAi,
    WebSearch,
    ReferenceMaterial,
    Calculator,
    SpecialistSoftware,
    IdeAndCompiler,
    ExecutionEnvironment,
    HumanCollaboration,
    TranslationSupport,
    AssistiveTechnology,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolPermission {
    Allowed,
    Limited,
    Declared,
    Prohibited,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IdentityMethod {
    None,
    AccountBound,
    IdentityChecked,
    SupervisedIdentityChecked,
}

impl IdentityMethod {
    fn assurance_rank(self) -> u8 {
        match self {
            Self::None => 0,
            Self::AccountBound => 1,
            Self::IdentityChecked => 2,
            Self::SupervisedIdentityChecked => 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExecutionMode {
    TakeHome,
    ControlledSandbox,
    SupervisedRemote,
    InPerson,
    LiveWorkplace,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PerformanceLevel {
    NotObserved,
    BelowStandard,
    MeetsStandard,
    ExceedsStandard,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AssessorIndependence {
    SameInstructorWithReview,
    IndependentAssessor,
    IndependentTwoStage,
}

impl AssessorIndependence {
    fn assurance_rank(self) -> u8 {
        match self {
            Self::SameInstructorWithReview => 0,
            Self::IndependentAssessor => 1,
            Self::IndependentTwoStage => 2,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AssessorRole {
    Instructor,
    IndependentAssessor,
    ExternalAssessor,
    TwoStagePanel,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EvidenceKind {
    WorkProduct,
    ObservedDemonstration,
    CandidateExplanation,
    TestResult,
    AssessorObservation,
    EnvironmentRecord,
    AuthorizationRecord,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EvidenceStorageScope {
    LearnerPrivate,
    IssuerRestricted,
    IndependentCustodian,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EvidenceDisclosureMode {
    PurposeLimitedAndLearnerAuthorized,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExternalMappingMethod {
    HumanReviewed,
    MachineSuggested,
    Imported,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MappingReviewStatus {
    Unreviewed,
    Reviewed,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AssessmentFramework {
    pub id: String,
    pub version: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub uri: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ExternalCompetencyMapping {
    pub framework: String,
    pub version: String,
    pub concept: String,
    pub mapping_method: ExternalMappingMethod,
    pub review_status: MappingReviewStatus,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reviewer_reference: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct CompetencyClaim {
    pub id: String,
    pub description: String,
    pub critical: bool,
    pub performance_conditions: Vec<String>,
    #[serde(default)]
    pub external_mappings: Vec<ExternalCompetencyMapping>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ScenarioFamily {
    pub id: String,
    pub family: ScenarioFamilyKind,
    pub blueprint_version: String,
    pub difficulty_band: String,
    pub assessed_criterion_ids: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ToolPermissionRule {
    pub tool: AiTool,
    pub permission: ToolPermission,
    pub scope: String,
    pub rationale: String,
    #[serde(default)]
    pub related_competency_ids: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AiAssessmentPolicy {
    pub mode: AiMode,
    pub candidate_notice: String,
    pub permissions: Vec<ToolPermissionRule>,
    pub detector_use: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct IdentityAssuranceRequirement {
    pub method: IdentityMethod,
    pub limitations: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub evidence_reference: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ExecutionControlRequirement {
    pub mode: ExecutionMode,
    pub observability: Vec<String>,
    pub limitations: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AssessorRequirements {
    pub minimum_qualification: String,
    pub independence: AssessorIndependence,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub conflict_policy: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AssessmentDecisionRule {
    pub method: String,
    pub critical_gates_non_compensatory: bool,
    pub appeal_available: bool,
    pub outcomes: Vec<AssessmentOutcome>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ContractPrivacy {
    pub raw_evidence_storage: String,
    pub public_raw_evidence: bool,
    pub retention_policy: String,
    pub candidate_disclosure: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct PerformanceAnchor {
    pub level: PerformanceLevel,
    pub description: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct RubricCriterion {
    pub id: String,
    pub competency_id: String,
    pub description: String,
    pub required_for_claim: bool,
    pub critical: bool,
    pub minimum_performance_level: PerformanceLevel,
    pub performance_anchors: Vec<PerformanceAnchor>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AssessmentContract {
    pub schema_version: String,
    pub assessment_id: String,
    pub framework: AssessmentFramework,
    pub competency_claims: Vec<CompetencyClaim>,
    pub scenario_families: Vec<ScenarioFamily>,
    pub ai_policy: AiAssessmentPolicy,
    pub identity_assurance: IdentityAssuranceRequirement,
    pub execution_control: ExecutionControlRequirement,
    pub assessor_requirements: AssessorRequirements,
    pub decision_rule: AssessmentDecisionRule,
    pub privacy: ContractPrivacy,
    pub rubric_criteria: Vec<RubricCriterion>,
}

impl AssessmentContract {
    /// Validate cross-references and non-compensatory design invariants.
    pub fn validate(&self) -> Result<(), String> {
        if self.schema_version != CONTRACT_VERSION {
            return Err("unsupported assessment contract schema version".into());
        }
        require_nonempty(&self.assessment_id, "assessment id")?;
        require_nonempty(&self.framework.id, "framework id")?;
        require_nonempty(&self.framework.version, "framework version")?;
        if self.competency_claims.is_empty() || self.rubric_criteria.is_empty() {
            return Err("contract requires competency claims and rubric criteria".into());
        }

        let competency_ids: HashSet<&str> = self
            .competency_claims
            .iter()
            .map(|item| item.id.as_str())
            .collect();
        if competency_ids.len() != self.competency_claims.len() {
            return Err("competency identifiers must be unique".into());
        }
        for claim in &self.competency_claims {
            require_nonempty(&claim.id, "competency id")?;
            let condition_set: HashSet<&str> = claim
                .performance_conditions
                .iter()
                .map(String::as_str)
                .collect();
            if condition_set.is_empty()
                || condition_set.len() != claim.performance_conditions.len()
                || claim
                    .performance_conditions
                    .iter()
                    .any(|condition| condition.trim().is_empty())
            {
                return Err(format!(
                    "competency {} requires unique, non-empty performance conditions",
                    claim.id
                ));
            }
            let mut mappings = HashSet::new();
            for mapping in &claim.external_mappings {
                let key = (&mapping.framework, &mapping.version, &mapping.concept);
                if !mappings.insert(key) {
                    return Err("duplicate external taxonomy mapping".into());
                }
                if mapping.mapping_method == ExternalMappingMethod::HumanReviewed
                    && (mapping.review_status != MappingReviewStatus::Reviewed
                        || mapping
                            .reviewer_reference
                            .as_deref()
                            .unwrap_or("")
                            .trim()
                            .is_empty())
                {
                    return Err(
                        "human-reviewed mapping requires reviewed status and reviewer reference"
                            .into(),
                    );
                }
                if mapping.review_status == MappingReviewStatus::Reviewed
                    && mapping
                        .reviewer_reference
                        .as_deref()
                        .unwrap_or("")
                        .trim()
                        .is_empty()
                {
                    return Err("reviewed taxonomy mapping requires reviewer reference".into());
                }
            }
        }

        let rubric_by_id: std::collections::BTreeMap<&str, &RubricCriterion> = self
            .rubric_criteria
            .iter()
            .map(|criterion| (criterion.id.as_str(), criterion))
            .collect();
        if rubric_by_id.len() != self.rubric_criteria.len() {
            return Err("rubric criterion identifiers must be unique".into());
        }
        let mut required_competencies = HashSet::new();
        for criterion in &self.rubric_criteria {
            require_nonempty(&criterion.id, "criterion id")?;
            if !competency_ids.contains(criterion.competency_id.as_str()) {
                return Err(format!(
                    "criterion {} references an unknown competency",
                    criterion.id
                ));
            }
            if criterion.critical && !criterion.required_for_claim {
                return Err("critical criteria must be required for the capability claim".into());
            }
            if criterion.required_for_claim {
                required_competencies.insert(criterion.competency_id.as_str());
            }
            let levels: HashSet<PerformanceLevel> = criterion
                .performance_anchors
                .iter()
                .map(|anchor| anchor.level)
                .collect();
            let expected: HashSet<PerformanceLevel> = [
                PerformanceLevel::NotObserved,
                PerformanceLevel::BelowStandard,
                PerformanceLevel::MeetsStandard,
                PerformanceLevel::ExceedsStandard,
            ]
            .into_iter()
            .collect();
            if criterion.performance_anchors.len() != 4 || levels != expected {
                return Err(format!(
                    "criterion {} must define each of four performance anchors exactly once",
                    criterion.id
                ));
            }
            if criterion.minimum_performance_level < PerformanceLevel::MeetsStandard {
                return Err(format!(
                    "criterion {} has a below-standard claim threshold",
                    criterion.id
                ));
            }
        }
        if required_competencies != competency_ids {
            return Err(
                "every competency claim must have at least one required rubric criterion".into(),
            );
        }

        if self.scenario_families.len() < 3 {
            return Err("contract requires routine, fault and transfer scenario families".into());
        }
        let mut scenario_ids = HashSet::new();
        let mut covered_criteria = BTreeSet::new();
        let mut family_kinds = HashSet::new();
        for family in &self.scenario_families {
            require_nonempty(&family.id, "scenario family id")?;
            if !scenario_ids.insert(family.id.as_str()) {
                return Err("scenario family identifiers must be unique".into());
            }
            require_nonempty(&family.blueprint_version, "scenario blueprint version")?;
            if !["foundation", "operational", "advanced", "expert"]
                .contains(&family.difficulty_band.as_str())
            {
                return Err(format!(
                    "scenario family {} has an unsupported difficulty band",
                    family.id
                ));
            }
            if family.assessed_criterion_ids.is_empty() {
                return Err(format!(
                    "scenario family {} has no assessed criteria",
                    family.id
                ));
            }
            family_kinds.insert(family.family);
            for criterion_id in &family.assessed_criterion_ids {
                if !rubric_by_id.contains_key(criterion_id.as_str()) {
                    return Err(format!(
                        "scenario family {} references an unknown criterion",
                        family.id
                    ));
                }
                covered_criteria.insert(criterion_id.as_str());
            }
        }
        if ![
            ScenarioFamilyKind::Routine,
            ScenarioFamilyKind::Fault,
            ScenarioFamilyKind::Transfer,
        ]
        .into_iter()
        .all(|kind| family_kinds.contains(&kind))
        {
            return Err("contract must define routine, fault and transfer families".into());
        }
        let all_criteria: BTreeSet<&str> = rubric_by_id.keys().copied().collect();
        if covered_criteria != all_criteria {
            return Err("scenario families must cover exactly the defined rubric criteria".into());
        }

        let mut tools = HashSet::new();
        for permission in &self.ai_policy.permissions {
            if !tools.insert(permission.tool) {
                return Err("duplicate tool permission entries are ambiguous".into());
            }
            if permission.permission == ToolPermission::Prohibited
                && permission.related_competency_ids.is_empty()
            {
                return Err("prohibited tools must name the competency they would replace".into());
            }
            for competency_id in &permission.related_competency_ids {
                if !competency_ids.contains(competency_id.as_str()) {
                    return Err("tool permission references an unknown competency".into());
                }
            }
        }
        if self.ai_policy.permissions.len() < 2 {
            return Err("assessment requires at least two explicit tool permission rules".into());
        }
        let generative_ai = self
            .ai_policy
            .permissions
            .iter()
            .find(|rule| rule.tool == AiTool::GenerativeAi)
            .ok_or_else(|| {
                "assessment requires an explicit generative AI permission".to_string()
            })?;
        if self.ai_policy.mode != AiMode::IndependentDemonstration
            && generative_ai.permission == ToolPermission::Prohibited
        {
            return Err(
                "open intelligence and AI collaboration modes cannot prohibit generative AI".into(),
            );
        }
        if self.ai_policy.candidate_notice.chars().count() < 20 {
            return Err("assessment candidate notice must contain at least 20 characters".into());
        }
        if !tools.contains(&AiTool::AssistiveTechnology) {
            return Err("assistive technology requires an explicit permission".into());
        }
        if self.ai_policy.permissions.iter().any(|rule| {
            rule.tool == AiTool::AssistiveTechnology
                && rule.permission == ToolPermission::Prohibited
        }) {
            return Err("assistive technology cannot be generically prohibited".into());
        }
        if self.ai_policy.detector_use != "advisory_only_never_sole_adverse_evidence" {
            return Err("AI detectors cannot be sole adverse evidence".into());
        }
        if self.decision_rule.method != "criterion_level_with_critical_gates"
            || !self.decision_rule.critical_gates_non_compensatory
            || !self.decision_rule.appeal_available
        {
            return Err("decision rule must preserve non-compensatory gates and appeal".into());
        }
        let declared_outcomes: HashSet<AssessmentOutcome> =
            self.decision_rule.outcomes.iter().copied().collect();
        let required_outcomes: HashSet<AssessmentOutcome> = [
            AssessmentOutcome::Demonstrated,
            AssessmentOutcome::PartiallyDemonstrated,
            AssessmentOutcome::NotDemonstrated,
            AssessmentOutcome::InsufficientEvidence,
            AssessmentOutcome::Invalidated,
        ]
        .into_iter()
        .collect();
        if declared_outcomes != required_outcomes
            || declared_outcomes.len() != self.decision_rule.outcomes.len()
        {
            return Err("decision rule must declare each distinct assessment outcome".into());
        }
        if self.privacy.public_raw_evidence {
            return Err("raw assessment evidence cannot be public".into());
        }
        if ![
            "learner_controlled_private_store",
            "issuer_access_controlled_store",
            "independent_evidence_custodian",
        ]
        .contains(&self.privacy.raw_evidence_storage.as_str())
        {
            return Err("unsupported raw evidence storage scope".into());
        }
        require_nonempty(&self.privacy.retention_policy, "evidence retention policy")?;
        if self.privacy.candidate_disclosure != "purpose_limited_and_learner_authorized" {
            return Err(
                "candidate evidence disclosure must be purpose-limited and holder-authorized"
                    .into(),
            );
        }
        require_nonempty(
            &self.assessor_requirements.minimum_qualification,
            "minimum assessor qualification",
        )?;
        require_nonempty(&self.execution_control.limitations, "execution limitations")?;
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EvidenceArtifact {
    pub id: String,
    pub kind: EvidenceKind,
    pub digest: String,
    pub storage_scope: EvidenceStorageScope,
    pub captured_at: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct CriterionResult {
    pub criterion_id: String,
    pub competency_id: String,
    pub outcome: AssessmentOutcome,
    pub performance_level: PerformanceLevel,
    pub critical: bool,
    pub critical_gate_passed: bool,
    pub evidence_artifact_ids: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assessor_rationale: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EvidenceAssessor {
    pub assessor_id: String,
    pub role: AssessorRole,
    pub independence: AssessorIndependence,
    pub attestation_artifact_id: String,
    pub scheme_authority_reference: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ManifestDecision {
    pub outcome: AssessmentOutcome,
    pub issued_as_capability_claim: bool,
    pub human_review_completed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub appeal_reference: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ManifestIntegrity {
    pub digest_algorithm: String,
    pub canonicalization: String,
    pub manifest_digest: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub signature_reference: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub securing_mechanism: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ManifestPrivacy {
    pub public_raw_evidence: bool,
    pub biometric_evidence_stored: bool,
    pub disclosure_mode: EvidenceDisclosureMode,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ObservedIdentityAssurance {
    pub method: IdentityMethod,
    pub limitations: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub evidence_reference: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ObservedExecutionControl {
    pub mode: ExecutionMode,
    pub limitations: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EvidenceEnvironmentBinding {
    pub environment_id: String,
    pub runtime_profile: String,
    pub environment_digest: String,
    pub blueprint_id: String,
    pub blueprint_version: String,
    pub blueprint_digest: String,
    pub task_version: String,
    pub tool_policy_version: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EvidenceManifest {
    pub schema_version: String,
    pub manifest_id: String,
    pub assessment_contract_digest: String,
    pub environment: EvidenceEnvironmentBinding,
    pub attempt_id: String,
    pub subject_pseudonym: String,
    pub artifacts: Vec<EvidenceArtifact>,
    pub criterion_results: Vec<CriterionResult>,
    pub assessor: EvidenceAssessor,
    pub decision: ManifestDecision,
    pub integrity: ManifestIntegrity,
    pub privacy: ManifestPrivacy,
    pub identity_assurance: ObservedIdentityAssurance,
    pub execution_control: ObservedExecutionControl,
    pub observed_scenario_family_ids: Vec<String>,
    pub evidence_kinds_observed: Vec<EvidenceKind>,
}

impl EvidenceManifest {
    /// Validate all result-to-rubric, evidence, scenario, and assessor references.
    pub fn validate_against(&self, contract: &AssessmentContract) -> Result<(), String> {
        contract.validate()?;
        if self.schema_version != MANIFEST_VERSION {
            return Err("unsupported evidence manifest schema version".into());
        }
        require_nonempty(&self.manifest_id, "manifest id")?;
        require_nonempty(&self.attempt_id, "attempt id")?;
        require_nonempty(&self.subject_pseudonym, "subject pseudonym")?;
        if !is_sha256_reference(&self.assessment_contract_digest) {
            return Err("assessment contract digest must be a SHA-256 digest reference".into());
        }
        for (label, value) in [
            ("environment id", self.environment.environment_id.as_str()),
            ("runtime profile", self.environment.runtime_profile.as_str()),
            ("blueprint id", self.environment.blueprint_id.as_str()),
            (
                "blueprint version",
                self.environment.blueprint_version.as_str(),
            ),
            ("task version", self.environment.task_version.as_str()),
            (
                "tool policy version",
                self.environment.tool_policy_version.as_str(),
            ),
        ] {
            require_nonempty(value, label)?;
        }
        if !is_sha256_reference(&self.environment.environment_digest)
            || !is_sha256_reference(&self.environment.blueprint_digest)
        {
            return Err(
                "environment and blueprint digests must be lowercase SHA-256 references".into(),
            );
        }
        if self.decision.issued_as_capability_claim {
            return Err(
                "this runtime cannot issue capability credentials; issuance must remain false"
                    .into(),
            );
        }
        if self.privacy.public_raw_evidence || self.privacy.biometric_evidence_stored {
            return Err(
                "raw or biometric evidence cannot be published or stored by this manifest".into(),
            );
        }
        if self.identity_assurance.method.assurance_rank()
            < contract.identity_assurance.method.assurance_rank()
        {
            return Err(
                "observed identity assurance is weaker than the contract requirement".into(),
            );
        }
        if self.execution_control.mode != contract.execution_control.mode {
            return Err("observed execution mode differs from the contract".into());
        }

        let artifact_ids: HashSet<&str> =
            self.artifacts.iter().map(|item| item.id.as_str()).collect();
        if artifact_ids.len() != self.artifacts.len() {
            return Err("evidence artifact identifiers must be unique".into());
        }
        for artifact in &self.artifacts {
            require_nonempty(&artifact.id, "evidence artifact id")?;
            if !is_sha256_reference(&artifact.digest) {
                return Err(format!(
                    "artifact {} has an invalid digest reference",
                    artifact.id
                ));
            }
            parse_time(&artifact.captured_at, "artifact capturedAt")?;
        }

        if self.integrity.digest_algorithm != "sha-256" {
            return Err("evidence manifest digest algorithm must be sha-256".into());
        }
        require_nonempty(
            &self.integrity.canonicalization,
            "manifest canonicalization",
        )?;
        if !is_sha256_reference(&self.integrity.manifest_digest) {
            return Err("manifest digest must be a lowercase SHA-256 reference".into());
        }
        require_nonempty(
            &self.identity_assurance.limitations,
            "identity assurance limitations",
        )?;
        require_nonempty(
            &self.execution_control.limitations,
            "execution control limitations",
        )?;

        let rubric: std::collections::BTreeMap<&str, &RubricCriterion> = contract
            .rubric_criteria
            .iter()
            .map(|criterion| (criterion.id.as_str(), criterion))
            .collect();
        let result_ids: HashSet<&str> = self
            .criterion_results
            .iter()
            .map(|result| result.criterion_id.as_str())
            .collect();
        if result_ids.len() != self.criterion_results.len() {
            return Err("each rubric criterion may have at most one final result".into());
        }
        let expected_ids: HashSet<&str> = rubric.keys().copied().collect();
        if result_ids != expected_ids {
            return Err("manifest must report every rubric criterion exactly once".into());
        }
        for result in &self.criterion_results {
            let criterion = rubric
                .get(result.criterion_id.as_str())
                .ok_or_else(|| format!("unknown criterion result {}", result.criterion_id))?;
            if result.competency_id != criterion.competency_id {
                return Err(format!(
                    "criterion {} is bound to the wrong competency",
                    result.criterion_id
                ));
            }
            if result.critical != criterion.critical {
                return Err(format!(
                    "criterion {} criticality differs from the contract",
                    result.criterion_id
                ));
            }
            if result.evidence_artifact_ids.is_empty() {
                return Err(format!(
                    "criterion {} has no evidence references",
                    result.criterion_id
                ));
            }
            let evidence_ids: HashSet<&str> = result
                .evidence_artifact_ids
                .iter()
                .map(String::as_str)
                .collect();
            if evidence_ids.len() != result.evidence_artifact_ids.len()
                || !evidence_ids.iter().all(|id| artifact_ids.contains(id))
            {
                return Err(format!(
                    "criterion {} has duplicate or unresolved evidence references",
                    result.criterion_id
                ));
            }
            if result.critical
                && !result.critical_gate_passed
                && result.outcome == AssessmentOutcome::Demonstrated
            {
                return Err(format!(
                    "critical criterion {} cannot be demonstrated when its gate failed",
                    result.criterion_id
                ));
            }
            if result.outcome == AssessmentOutcome::Demonstrated
                && result.performance_level < criterion.minimum_performance_level
            {
                return Err(format!(
                    "criterion {} is labelled demonstrated below its claim threshold",
                    result.criterion_id
                ));
            }
        }

        let scenarios: std::collections::BTreeMap<&str, &ScenarioFamily> = contract
            .scenario_families
            .iter()
            .map(|family| (family.id.as_str(), family))
            .collect();
        let observed_ids: HashSet<&str> = self
            .observed_scenario_family_ids
            .iter()
            .map(String::as_str)
            .collect();
        if observed_ids.len() != self.observed_scenario_family_ids.len() || observed_ids.len() < 3 {
            return Err("observed scenario family identifiers must be unique and include at least three families".into());
        }
        if !observed_ids.iter().all(|id| scenarios.contains_key(id)) {
            return Err("manifest references a scenario family outside the contract".into());
        }
        let observed_families: HashSet<ScenarioFamilyKind> = observed_ids
            .iter()
            .filter_map(|id| scenarios.get(id).map(|family| family.family))
            .collect();
        if ![
            ScenarioFamilyKind::Routine,
            ScenarioFamilyKind::Fault,
            ScenarioFamilyKind::Transfer,
        ]
        .into_iter()
        .all(|kind| observed_families.contains(&kind))
        {
            return Err(
                "manifest lacks observed routine, fault or transfer scenario coverage".into(),
            );
        }
        let observed_criteria: HashSet<&str> = observed_ids
            .iter()
            .flat_map(|id| {
                scenarios
                    .get(id)
                    .into_iter()
                    .flat_map(|family| family.assessed_criterion_ids.iter().map(String::as_str))
            })
            .collect();
        let required_criteria: HashSet<&str> = contract
            .rubric_criteria
            .iter()
            .filter(|criterion| criterion.required_for_claim)
            .map(|criterion| criterion.id.as_str())
            .collect();
        if !required_criteria.is_subset(&observed_criteria) {
            return Err("observed scenarios do not cover all required claim criteria".into());
        }

        let actual_kinds: HashSet<EvidenceKind> =
            self.artifacts.iter().map(|item| item.kind).collect();
        let declared_kinds: HashSet<EvidenceKind> =
            self.evidence_kinds_observed.iter().copied().collect();
        if declared_kinds.len() != self.evidence_kinds_observed.len()
            || declared_kinds.len() < 2
            || declared_kinds != actual_kinds
        {
            return Err("evidence kinds must be unique, observed, and triangulated across at least two kinds".into());
        }

        let attestation = self
            .artifacts
            .iter()
            .find(|artifact| artifact.id == self.assessor.attestation_artifact_id)
            .ok_or_else(|| "assessor attestation artifact is absent".to_string())?;
        if attestation.kind != EvidenceKind::AssessorObservation {
            return Err(
                "assessor attestation must reference an assessor_observation artifact".into(),
            );
        }
        require_nonempty(&self.assessor.assessor_id, "assessor id")?;
        require_nonempty(
            &self.assessor.scheme_authority_reference,
            "assessor scheme authority reference",
        )?;
        if self.assessor.role == AssessorRole::Instructor
            && self.assessor.independence != AssessorIndependence::SameInstructorWithReview
        {
            return Err("instructor role and assessor independence declaration conflict".into());
        }
        if matches!(
            self.assessor.role,
            AssessorRole::IndependentAssessor | AssessorRole::ExternalAssessor
        ) && self.assessor.independence == AssessorIndependence::SameInstructorWithReview
        {
            return Err("independent assessor role conflicts with non-independent status".into());
        }
        if self.assessor.role == AssessorRole::TwoStagePanel
            && self.assessor.independence != AssessorIndependence::IndependentTwoStage
        {
            return Err("two-stage panel role requires two-stage independence".into());
        }
        let derived = self.derive_outcome(contract);
        if self.decision.outcome != derived {
            return Err(format!(
                "manifest decision {:?} conflicts with criterion-level outcome {:?}",
                self.decision.outcome, derived
            ));
        }
        Ok(())
    }

    fn derive_outcome(&self, contract: &AssessmentContract) -> AssessmentOutcome {
        if !self.decision.human_review_completed {
            return AssessmentOutcome::InsufficientEvidence;
        }
        if self.assessor.independence.assurance_rank()
            < contract.assessor_requirements.independence.assurance_rank()
        {
            return AssessmentOutcome::InsufficientEvidence;
        }
        for criterion in contract
            .rubric_criteria
            .iter()
            .filter(|item| item.required_for_claim)
        {
            let Some(result) = self
                .criterion_results
                .iter()
                .find(|result| result.criterion_id == criterion.id)
            else {
                return AssessmentOutcome::InsufficientEvidence;
            };
            if result.outcome == AssessmentOutcome::Invalidated {
                return AssessmentOutcome::Invalidated;
            }
            if result.outcome == AssessmentOutcome::InsufficientEvidence {
                return AssessmentOutcome::InsufficientEvidence;
            }
            if result.outcome == AssessmentOutcome::NotDemonstrated
                || (criterion.critical && !result.critical_gate_passed)
                || result.performance_level < criterion.minimum_performance_level
            {
                return AssessmentOutcome::NotDemonstrated;
            }
            if result.outcome == AssessmentOutcome::PartiallyDemonstrated {
                return AssessmentOutcome::PartiallyDemonstrated;
            }
        }
        AssessmentOutcome::Demonstrated
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AttemptDisposition {
    Valid,
    InfrastructureFailure,
    IntegrityCompromised,
    Unknown,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VerificationState {
    Verified,
    NotVerified,
    Unknown,
    NotChecked,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AuthorityState {
    Verified,
    Unverified,
    Unknown,
    NotChecked,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CredentialStatusState {
    Active,
    Revoked,
    Unknown,
    NotChecked,
}

/// Independent facts supplied by the attempt, proof, authority and status owners.
/// No field is inferred from a JSON Schema pass or from another assurance dimension.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AdjudicationContext {
    pub attempt: AttemptDisposition,
    pub proof_verification: VerificationState,
    pub issuer_authority: AuthorityState,
    pub assessor_authority: AuthorityState,
    pub credential_status: CredentialStatusState,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IssuanceHold {
    AttemptNotQualified,
    ProofVerificationIncomplete,
    ProofVerificationFailed,
    IssuerAuthorityUnverified,
    AssessorAuthorityUnverified,
    CredentialStatusNotConfirmedActive,
    AssessorIndependenceBelowContract,
    ProductionIssuerAdapterNotImplemented,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct IdentityAssuranceDimension {
    pub required: IdentityMethod,
    pub observed: IdentityMethod,
    pub meets_requirement: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ExecutionAssuranceDimension {
    pub required: ExecutionMode,
    pub observed: ExecutionMode,
    pub matches_contract: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AssessorAssuranceDimension {
    pub required_independence: AssessorIndependence,
    pub observed_independence: AssessorIndependence,
    pub meets_independence_requirement: bool,
    pub authority_status: AuthorityState,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EvidenceCoverageDimension {
    pub required_criterion_ids: Vec<String>,
    pub observed_criterion_ids: Vec<String>,
    pub observed_scenario_family_ids: Vec<String>,
    pub evidence_kinds: Vec<EvidenceKind>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AssuranceVector {
    pub identity: IdentityAssuranceDimension,
    pub execution: ExecutionAssuranceDimension,
    pub assessor: AssessorAssuranceDimension,
    pub evidence: EvidenceCoverageDimension,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct CriterionFinding {
    pub criterion_id: String,
    pub outcome: AssessmentOutcome,
    pub performance_level: PerformanceLevel,
    pub critical: bool,
    pub critical_gate_passed: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct IssuanceDisposition {
    pub credential_issuance_permitted: bool,
    pub holds: Vec<IssuanceHold>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct AdjudicationResult {
    pub performance_outcome: AssessmentOutcome,
    pub assurance: AssuranceVector,
    pub criterion_findings: Vec<CriterionFinding>,
    pub issuance: IssuanceDisposition,
}

/// Derive a performance finding while keeping authorization and credential
/// issuance outside this crate's current trust boundary.
pub fn adjudicate(
    contract: &AssessmentContract,
    manifest: &EvidenceManifest,
    context: AdjudicationContext,
) -> Result<AdjudicationResult, String> {
    contract.validate()?;
    let assurance = assurance_vector(contract, manifest, context);
    let holds = issuance_holds(contract, manifest, context);

    let outcome = match context.attempt {
        AttemptDisposition::InfrastructureFailure | AttemptDisposition::IntegrityCompromised => {
            AssessmentOutcome::Invalidated
        }
        AttemptDisposition::Unknown => AssessmentOutcome::InsufficientEvidence,
        AttemptDisposition::Valid => {
            manifest.validate_against(contract)?;
            manifest.derive_outcome(contract)
        }
    };

    let findings = if context.attempt == AttemptDisposition::Valid {
        manifest
            .criterion_results
            .iter()
            .map(|result| CriterionFinding {
                criterion_id: result.criterion_id.clone(),
                outcome: result.outcome,
                performance_level: result.performance_level,
                critical: result.critical,
                critical_gate_passed: result.critical_gate_passed,
            })
            .collect()
    } else {
        Vec::new()
    };

    Ok(AdjudicationResult {
        performance_outcome: outcome,
        assurance,
        criterion_findings: findings,
        issuance: IssuanceDisposition {
            credential_issuance_permitted: false,
            holds,
        },
    })
}

fn assurance_vector(
    contract: &AssessmentContract,
    manifest: &EvidenceManifest,
    context: AdjudicationContext,
) -> AssuranceVector {
    let required_criterion_ids = contract
        .rubric_criteria
        .iter()
        .filter(|criterion| criterion.required_for_claim)
        .map(|criterion| criterion.id.clone())
        .collect();
    let observed_criterion_ids = manifest
        .criterion_results
        .iter()
        .map(|result| result.criterion_id.clone())
        .collect();
    AssuranceVector {
        identity: IdentityAssuranceDimension {
            required: contract.identity_assurance.method,
            observed: manifest.identity_assurance.method,
            meets_requirement: manifest.identity_assurance.method.assurance_rank()
                >= contract.identity_assurance.method.assurance_rank(),
        },
        execution: ExecutionAssuranceDimension {
            required: contract.execution_control.mode,
            observed: manifest.execution_control.mode,
            matches_contract: contract.execution_control.mode == manifest.execution_control.mode,
        },
        assessor: AssessorAssuranceDimension {
            required_independence: contract.assessor_requirements.independence,
            observed_independence: manifest.assessor.independence,
            meets_independence_requirement: manifest.assessor.independence.assurance_rank()
                >= contract.assessor_requirements.independence.assurance_rank(),
            authority_status: context.assessor_authority,
        },
        evidence: EvidenceCoverageDimension {
            required_criterion_ids,
            observed_criterion_ids,
            observed_scenario_family_ids: manifest.observed_scenario_family_ids.clone(),
            evidence_kinds: manifest.evidence_kinds_observed.clone(),
        },
    }
}

fn issuance_holds(
    contract: &AssessmentContract,
    manifest: &EvidenceManifest,
    context: AdjudicationContext,
) -> Vec<IssuanceHold> {
    let mut holds = Vec::new();
    if context.attempt != AttemptDisposition::Valid {
        holds.push(IssuanceHold::AttemptNotQualified);
    }
    match context.proof_verification {
        VerificationState::Verified => {}
        VerificationState::NotVerified => holds.push(IssuanceHold::ProofVerificationFailed),
        VerificationState::Unknown | VerificationState::NotChecked => {
            holds.push(IssuanceHold::ProofVerificationIncomplete)
        }
    }
    if context.issuer_authority != AuthorityState::Verified {
        holds.push(IssuanceHold::IssuerAuthorityUnverified);
    }
    if context.assessor_authority != AuthorityState::Verified {
        holds.push(IssuanceHold::AssessorAuthorityUnverified);
    }
    if context.credential_status != CredentialStatusState::Active {
        holds.push(IssuanceHold::CredentialStatusNotConfirmedActive);
    }
    if manifest.assessor.independence.assurance_rank()
        < contract.assessor_requirements.independence.assurance_rank()
    {
        holds.push(IssuanceHold::AssessorIndependenceBelowContract);
    }
    // This remains unconditional until a separately audited issuer adapter exists.
    holds.push(IssuanceHold::ProductionIssuerAdapterNotImplemented);
    holds
}

fn is_sha256_reference(value: &str) -> bool {
    let Some(hex) = value.strip_prefix("sha256:") else {
        return false;
    };
    hex.len() == 64
        && hex
            .bytes()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
}

fn require_nonempty(value: &str, label: &str) -> Result<(), String> {
    if value.trim().is_empty() {
        Err(format!("{label} must not be empty"))
    } else {
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChallengeRequesterType {
    Employer,
    Guild,
    ProfessionalBody,
    EducationProvider,
    Learner,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChallengePurpose {
    RoleRequirement,
    GuildAdmission,
    Renewal,
    LearnerInitiated,
    AppealOrReview,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HolderAuthorizationStatus {
    Pending,
    Approved,
    Declined,
    Withdrawn,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChallengeCostBearer {
    Requester,
    Issuer,
    SharedByAgreement,
    NoFee,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChallengeDisclosureField {
    ChallengeResult,
    CriterionOutcomes,
    AssessorAttestation,
    NewCredentialStatus,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ChallengeRequester {
    pub id: String,
    #[serde(rename = "type")]
    pub requester_type: ChallengeRequesterType,
    pub authority_reference: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct HolderAuthorization {
    pub status: HolderAuthorizationStatus,
    pub requested_at: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub authorized_at: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub authorization_artifact_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub declined_at: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub decline_reason: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub withdrawn_at: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ChallengeLimits {
    pub maximum_attempts: u8,
    pub time_cap_minutes: u16,
    pub cost_bearer: ChallengeCostBearer,
    pub expires_at: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ChallengeDisclosure {
    pub fields: Vec<ChallengeDisclosureField>,
    pub raw_evidence_included: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ChallengeSafeguards {
    pub no_automatic_revocation: bool,
    pub failure_is_separate_result: bool,
    pub decline_allowed: bool,
    pub appeal_available: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ChallengeRequest {
    pub schema_version: String,
    pub request_id: String,
    pub credential_id: String,
    pub requester: ChallengeRequester,
    pub purpose: ChallengePurpose,
    pub competency_ids: Vec<String>,
    pub holder_authorization: HolderAuthorization,
    pub limits: ChallengeLimits,
    pub disclosure: ChallengeDisclosure,
    pub safeguards: ChallengeSafeguards,
}

impl ChallengeRequest {
    /// Validate holder consent, bounded burden, and non-revocation safeguards.
    pub fn validate(&self) -> Result<(), String> {
        if self.schema_version != CHALLENGE_VERSION {
            return Err("unsupported challenge request schema version".into());
        }
        require_nonempty(&self.request_id, "challenge request id")?;
        require_nonempty(&self.credential_id, "challenge credential id")?;
        require_nonempty(&self.requester.id, "challenge requester id")?;
        require_nonempty(
            &self.requester.authority_reference,
            "requester authority reference",
        )?;
        if self.competency_ids.is_empty()
            || self.competency_ids.iter().any(|id| id.trim().is_empty())
        {
            return Err("challenge must identify at least one competency".into());
        }
        let competency_ids: HashSet<&str> =
            self.competency_ids.iter().map(String::as_str).collect();
        if competency_ids.len() != self.competency_ids.len() {
            return Err("challenge competency identifiers must be unique".into());
        }
        if !(1..=2).contains(&self.limits.maximum_attempts)
            || !(1..=480).contains(&self.limits.time_cap_minutes)
        {
            return Err("challenge attempt and time limits exceed the bounded policy".into());
        }
        if self.disclosure.fields.is_empty() {
            return Err("challenge disclosure must identify at least one field".into());
        }
        let disclosure_fields: HashSet<ChallengeDisclosureField> =
            self.disclosure.fields.iter().copied().collect();
        if disclosure_fields.len() != self.disclosure.fields.len() {
            return Err("challenge disclosure fields must be unique".into());
        }
        if self.disclosure.raw_evidence_included {
            return Err("raw evidence is excluded from verifier challenge disclosure".into());
        }
        if !self.safeguards.no_automatic_revocation
            || !self.safeguards.failure_is_separate_result
            || !self.safeguards.decline_allowed
            || !self.safeguards.appeal_available
        {
            return Err(
                "challenge must preserve decline, appeal and non-revocation safeguards".into(),
            );
        }

        let requested_at = parse_time(&self.holder_authorization.requested_at, "requestedAt")?;
        let expires_at = parse_time(&self.limits.expires_at, "expiresAt")?;
        if expires_at <= requested_at {
            return Err("challenge expiry must be later than request time".into());
        }
        match self.holder_authorization.status {
            HolderAuthorizationStatus::Approved => {
                let authorized = self
                    .holder_authorization
                    .authorized_at
                    .as_deref()
                    .ok_or_else(|| "approved challenge requires authorizedAt".to_string())?;
                let artifact = self
                    .holder_authorization
                    .authorization_artifact_id
                    .as_deref()
                    .ok_or_else(|| {
                        "approved challenge requires authorizationArtifactId".to_string()
                    })?;
                require_nonempty(artifact, "authorization artifact id")?;
                let authorized_at = parse_time(authorized, "authorizedAt")?;
                if authorized_at < requested_at || authorized_at >= expires_at {
                    return Err(
                        "holder authorization is outside the request validity window".into(),
                    );
                }
                if self.holder_authorization.declined_at.is_some()
                    || self.holder_authorization.decline_reason.is_some()
                    || self.holder_authorization.withdrawn_at.is_some()
                {
                    return Err(
                        "approved challenge contains a conflicting authorization outcome".into(),
                    );
                }
            }
            HolderAuthorizationStatus::Pending => {
                if self.holder_authorization.authorized_at.is_some()
                    || self
                        .holder_authorization
                        .authorization_artifact_id
                        .is_some()
                    || self.holder_authorization.declined_at.is_some()
                    || self.holder_authorization.decline_reason.is_some()
                    || self.holder_authorization.withdrawn_at.is_some()
                {
                    return Err(
                        "pending challenge cannot contain a terminal authorization decision".into(),
                    );
                }
            }
            HolderAuthorizationStatus::Declined => {
                let declined_at = self
                    .holder_authorization
                    .declined_at
                    .as_deref()
                    .ok_or_else(|| "declined challenge requires declinedAt".to_string())?;
                let reason = self
                    .holder_authorization
                    .decline_reason
                    .as_deref()
                    .ok_or_else(|| "declined challenge requires declineReason".to_string())?;
                let declined_at = parse_time(declined_at, "declinedAt")?;
                if declined_at < requested_at || declined_at >= expires_at {
                    return Err("decline timestamp is outside the challenge validity window".into());
                }
                require_nonempty(reason, "decline reason")?;
                if self.holder_authorization.authorized_at.is_some()
                    || self
                        .holder_authorization
                        .authorization_artifact_id
                        .is_some()
                    || self.holder_authorization.withdrawn_at.is_some()
                {
                    return Err("declined challenge cannot also be approved or withdrawn".into());
                }
            }
            HolderAuthorizationStatus::Withdrawn => {
                let withdrawn_at = self
                    .holder_authorization
                    .withdrawn_at
                    .as_deref()
                    .ok_or_else(|| "withdrawn challenge requires withdrawnAt".to_string())?;
                let withdrawn_at = parse_time(withdrawn_at, "withdrawnAt")?;
                if withdrawn_at < requested_at || withdrawn_at >= expires_at {
                    return Err(
                        "withdrawal timestamp is outside the challenge validity window".into(),
                    );
                }
                if self.holder_authorization.authorized_at.is_some()
                    || self
                        .holder_authorization
                        .authorization_artifact_id
                        .is_some()
                    || self.holder_authorization.declined_at.is_some()
                    || self.holder_authorization.decline_reason.is_some()
                {
                    return Err("withdrawn challenge cannot also be approved or declined".into());
                }
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EnvelopeAuthorityStatus {
    Unverified,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EnvelopeIssuanceState {
    NotIssued,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EnvelopeDisclosureMode {
    HolderAuthorizedPurposeLimited,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct CapabilityEnvelopeScope {
    pub task_context: String,
    pub environment: String,
    pub environment_binding: EvidenceEnvironmentBinding,
    pub ai_mode: AiMode,
    pub operating_constraints: Vec<String>,
    pub performance_conditions: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct CapabilityEnvelopeMapping {
    pub framework: String,
    pub version: String,
    pub concept: String,
    pub mapping_method: ExternalMappingMethod,
    pub review_status: MappingReviewStatus,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reviewer_reference: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct CapabilityEnvelopeClaim {
    pub competency_id: String,
    pub claim_statement: String,
    pub criterion_ids: Vec<String>,
    pub scope: CapabilityEnvelopeScope,
    pub exclusions: Vec<String>,
    pub untested_contexts: Vec<String>,
    pub external_mappings: Vec<CapabilityEnvelopeMapping>,
    pub argument: String,
    pub assumptions: Vec<String>,
    pub defeaters: Vec<String>,
    pub evidence_artifact_ids: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeAssessmentContractReference {
    pub assessment_id: String,
    pub schema_version: String,
    pub digest: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeEvidenceManifestReference {
    pub manifest_id: String,
    pub attempt_id: String,
    pub digest: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeIdentityAssurance {
    pub method: IdentityMethod,
    pub limitations: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeExecutionAssurance {
    pub mode: ExecutionMode,
    pub limitations: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeAssessorAssurance {
    pub assessor_id: String,
    pub role: AssessorRole,
    pub independence: AssessorIndependence,
    pub scheme_authority_reference: String,
    pub authority_status: EnvelopeAuthorityStatus,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeEvidenceAssurance {
    pub observed_scenario_family_ids: Vec<String>,
    pub evidence_kinds_observed: Vec<EvidenceKind>,
    pub criterion_ids: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeAssuranceVector {
    pub identity: EnvelopeIdentityAssurance,
    pub execution: EnvelopeExecutionAssurance,
    pub assessor: EnvelopeAssessorAssurance,
    pub evidence: EnvelopeEvidenceAssurance,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeIssuerAuthority {
    pub issuer_did: String,
    pub scheme_id: String,
    pub scheme_version: String,
    pub authority_reference: String,
    pub authority_status: EnvelopeAuthorityStatus,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeValidity {
    pub assessed_at: String,
    pub valid_from: String,
    pub valid_until: String,
    pub review_triggers: Vec<String>,
    pub appeal_route: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopePrivacy {
    pub raw_evidence_included: bool,
    pub public_raw_evidence: bool,
    pub disclosure_mode: EnvelopeDisclosureMode,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct EnvelopeIssuance {
    pub state: EnvelopeIssuanceState,
    pub reason: String,
}

/// Portable, scope-bounded capability summary. This v1 model can only represent
/// an explicitly unverified, not-issued draft; it is not a VC or proof object.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct CapabilityEnvelope {
    pub schema_version: String,
    pub envelope_id: String,
    pub envelope_type: String,
    pub subject_pseudonym: String,
    pub claims: Vec<CapabilityEnvelopeClaim>,
    pub assessment_contract: EnvelopeAssessmentContractReference,
    pub evidence_manifest: EnvelopeEvidenceManifestReference,
    pub assurance_vector: EnvelopeAssuranceVector,
    pub issuer_authority: EnvelopeIssuerAuthority,
    pub validity: EnvelopeValidity,
    pub limitations: Vec<String>,
    pub privacy: EnvelopePrivacy,
    pub issuance: EnvelopeIssuance,
}

impl CapabilityEnvelope {
    /// Check that the non-issuable envelope exactly summarizes its contract and manifest.
    pub fn validate_against(
        &self,
        contract: &AssessmentContract,
        manifest: &EvidenceManifest,
    ) -> Result<(), String> {
        manifest.validate_against(contract)?;
        if self.schema_version != "1.0.0" || self.envelope_type != "MycelixCapabilityEnvelope" {
            return Err("unsupported capability envelope version or type".into());
        }
        if !(3..=128).contains(&self.envelope_id.chars().count()) {
            return Err("envelope id length must be between 3 and 128 characters".into());
        }
        if !(8..=128).contains(&self.subject_pseudonym.chars().count())
            || self.subject_pseudonym != manifest.subject_pseudonym
        {
            return Err(
                "envelope subject is absent, out of bounds, or differs from the manifest".into(),
            );
        }
        if self.claims.is_empty() {
            return Err("capability envelope requires at least one scoped claim".into());
        }

        let contract_reference = &self.assessment_contract;
        if contract_reference.assessment_id != contract.assessment_id
            || contract_reference.schema_version != contract.schema_version
            || contract_reference.digest != manifest.assessment_contract_digest
            || !is_sha256_reference(&contract_reference.digest)
        {
            return Err("envelope assessment contract reference does not match its source".into());
        }
        let manifest_reference = &self.evidence_manifest;
        if manifest_reference.manifest_id != manifest.manifest_id
            || manifest_reference.attempt_id != manifest.attempt_id
            || manifest_reference.digest != manifest.integrity.manifest_digest
            || !is_sha256_reference(&manifest_reference.digest)
        {
            return Err("envelope evidence manifest reference does not match its source".into());
        }

        if self.issuer_authority.authority_status != EnvelopeAuthorityStatus::Unverified {
            return Err("v1 capability envelope cannot assert verified issuer authority".into());
        }
        let did_parts: Vec<&str> = self.issuer_authority.issuer_did.splitn(3, ':').collect();
        if did_parts.len() != 3
            || did_parts[0] != "did"
            || did_parts[1].is_empty()
            || !did_parts[1]
                .bytes()
                .all(|byte| byte.is_ascii_lowercase() || byte.is_ascii_digit())
            || did_parts[2].is_empty()
        {
            return Err("issuer DID does not match the DID method identifier form".into());
        }
        require_nonempty(&self.issuer_authority.scheme_id, "issuer scheme id")?;
        require_nonempty(
            &self.issuer_authority.scheme_version,
            "issuer scheme version",
        )?;
        require_nonempty(
            &self.issuer_authority.authority_reference,
            "issuer authority reference",
        )?;

        let assessed_at = parse_time(&self.validity.assessed_at, "assessedAt")?;
        let valid_from = parse_time(&self.validity.valid_from, "validFrom")?;
        let valid_until = parse_time(&self.validity.valid_until, "validUntil")?;
        if valid_until <= valid_from || assessed_at < valid_from || assessed_at >= valid_until {
            return Err(
                "envelope assessment time must fall within a non-empty validity interval".into(),
            );
        }
        if self.validity.review_triggers.is_empty()
            || self
                .validity
                .review_triggers
                .iter()
                .any(|item| item.trim().is_empty())
        {
            return Err("envelope requires non-empty review triggers".into());
        }
        if !(self.validity.appeal_route.starts_with("https://")
            || self.validity.appeal_route.starts_with("http://"))
        {
            return Err("envelope appeal route must be an HTTP(S) URI".into());
        }
        if self.limitations.is_empty() || self.limitations.iter().any(|item| item.trim().is_empty())
        {
            return Err("envelope must state at least one non-empty limitation".into());
        }
        if self.privacy.raw_evidence_included || self.privacy.public_raw_evidence {
            return Err("capability envelope must not include or publish raw evidence".into());
        }
        if self.issuance.state != EnvelopeIssuanceState::NotIssued
            || self.issuance.reason.chars().count() < 20
        {
            return Err(
                "v1 capability envelope must remain not_issued with an explanatory reason".into(),
            );
        }

        let identity = &self.assurance_vector.identity;
        if identity.method != manifest.identity_assurance.method
            || identity.limitations != manifest.identity_assurance.limitations
        {
            return Err("envelope identity assurance differs from the source manifest".into());
        }
        let execution = &self.assurance_vector.execution;
        if execution.mode != manifest.execution_control.mode
            || execution.limitations != manifest.execution_control.limitations
        {
            return Err("envelope execution assurance differs from the source manifest".into());
        }
        let assessor = &self.assurance_vector.assessor;
        if assessor.assessor_id != manifest.assessor.assessor_id
            || assessor.role != manifest.assessor.role
            || assessor.independence != manifest.assessor.independence
            || assessor.scheme_authority_reference != manifest.assessor.scheme_authority_reference
        {
            return Err("envelope assessor assurance differs from the source manifest".into());
        }

        let observed_scenarios: HashSet<&str> = self
            .assurance_vector
            .evidence
            .observed_scenario_family_ids
            .iter()
            .map(String::as_str)
            .collect();
        let manifest_scenarios: HashSet<&str> = manifest
            .observed_scenario_family_ids
            .iter()
            .map(String::as_str)
            .collect();
        let observed_kinds: HashSet<EvidenceKind> = self
            .assurance_vector
            .evidence
            .evidence_kinds_observed
            .iter()
            .copied()
            .collect();
        let manifest_kinds: HashSet<EvidenceKind> =
            manifest.evidence_kinds_observed.iter().copied().collect();
        let observed_criteria: HashSet<&str> = self
            .assurance_vector
            .evidence
            .criterion_ids
            .iter()
            .map(String::as_str)
            .collect();
        let manifest_criteria: HashSet<&str> = manifest
            .criterion_results
            .iter()
            .map(|result| result.criterion_id.as_str())
            .collect();
        if observed_scenarios.len()
            != self
                .assurance_vector
                .evidence
                .observed_scenario_family_ids
                .len()
            || observed_scenarios != manifest_scenarios
            || observed_kinds.len() != self.assurance_vector.evidence.evidence_kinds_observed.len()
            || observed_kinds != manifest_kinds
            || observed_criteria.len() != self.assurance_vector.evidence.criterion_ids.len()
            || observed_criteria != manifest_criteria
        {
            return Err("envelope evidence coverage differs from the source manifest".into());
        }

        let contract_claims: std::collections::BTreeMap<&str, &CompetencyClaim> = contract
            .competency_claims
            .iter()
            .map(|claim| (claim.id.as_str(), claim))
            .collect();
        let rubric: std::collections::BTreeMap<&str, &RubricCriterion> = contract
            .rubric_criteria
            .iter()
            .map(|criterion| (criterion.id.as_str(), criterion))
            .collect();
        let results: std::collections::BTreeMap<&str, &CriterionResult> = manifest
            .criterion_results
            .iter()
            .map(|result| (result.criterion_id.as_str(), result))
            .collect();
        let artifact_ids: HashSet<&str> = manifest
            .artifacts
            .iter()
            .map(|artifact| artifact.id.as_str())
            .collect();
        let mut seen_claims = HashSet::new();

        for claim in &self.claims {
            require_min_chars(&claim.claim_statement, "claim statement", 12)?;
            require_min_chars(&claim.argument, "claim argument", 40)?;
            if !seen_claims.insert(claim.competency_id.as_str()) {
                return Err("envelope competency claims must be unique".into());
            }
            let source_claim = contract_claims
                .get(claim.competency_id.as_str())
                .ok_or_else(|| "envelope claim references an unknown competency".to_string())?;
            require_nonempty(&source_claim.id, "source competency id")?;
            require_min_chars(&claim.scope.task_context, "claim task context", 8)?;
            require_min_chars(&claim.scope.environment, "claim environment", 3)?;
            if claim.scope.environment_binding != manifest.environment {
                return Err(
                    "envelope claim environment binding differs from the evidence manifest".into(),
                );
            }
            if claim.scope.ai_mode != contract.ai_policy.mode {
                return Err("envelope AI mode differs from the assessment contract".into());
            }
            let performance_conditions: HashSet<&str> = claim
                .scope
                .performance_conditions
                .iter()
                .map(String::as_str)
                .collect();
            let source_conditions: HashSet<&str> = source_claim
                .performance_conditions
                .iter()
                .map(String::as_str)
                .collect();
            if performance_conditions.len() != claim.scope.performance_conditions.len()
                || performance_conditions.is_empty()
                || performance_conditions != source_conditions
                || claim
                    .scope
                    .performance_conditions
                    .iter()
                    .any(|item| item.trim().is_empty())
            {
                return Err(
                    "envelope performance conditions differ from the assessment contract".into(),
                );
            }
            if claim.scope.operating_constraints.is_empty()
                || claim
                    .scope
                    .operating_constraints
                    .iter()
                    .any(|item| item.trim().is_empty())
            {
                return Err("claim scope requires non-empty operating constraints".into());
            }
            if claim.untested_contexts.is_empty()
                || claim
                    .untested_contexts
                    .iter()
                    .any(|item| item.trim().is_empty())
            {
                return Err("each capability claim must state untested contexts".into());
            }
            if claim.exclusions.iter().any(|item| item.trim().is_empty()) {
                return Err("claim exclusions cannot contain empty entries".into());
            }
            if claim.assumptions.is_empty()
                || claim
                    .assumptions
                    .iter()
                    .any(|item| item.chars().count() < 8)
            {
                return Err("each capability claim must state substantive assumptions".into());
            }
            if claim.defeaters.is_empty()
                || claim.defeaters.iter().any(|item| item.chars().count() < 8)
            {
                return Err("each capability claim must state substantive defeaters".into());
            }

            let criterion_ids: HashSet<&str> =
                claim.criterion_ids.iter().map(String::as_str).collect();
            if criterion_ids.len() != claim.criterion_ids.len() || criterion_ids.is_empty() {
                return Err("claim criterion identifiers must be unique and non-empty".into());
            }
            let required_criteria: HashSet<&str> = contract
                .rubric_criteria
                .iter()
                .filter(|criterion| {
                    criterion.competency_id == claim.competency_id && criterion.required_for_claim
                })
                .map(|criterion| criterion.id.as_str())
                .collect();
            if criterion_ids != required_criteria {
                return Err(
                    "claim must bind all and only the competency's required criteria".into(),
                );
            }

            let mut expected_artifacts = HashSet::new();
            for criterion_id in &criterion_ids {
                let criterion = rubric.get(criterion_id).ok_or_else(|| {
                    "claim references a criterion outside its contract".to_string()
                })?;
                let result = results
                    .get(criterion_id)
                    .ok_or_else(|| "claim criterion has no evidence result".to_string())?;
                if result.competency_id != claim.competency_id
                    || result.outcome != AssessmentOutcome::Demonstrated
                    || result.performance_level < criterion.minimum_performance_level
                    || (criterion.critical && !result.critical_gate_passed)
                {
                    return Err(format!(
                        "claim criterion {} is not demonstrated at its required level",
                        criterion_id
                    ));
                }
                for artifact_id in &result.evidence_artifact_ids {
                    expected_artifacts.insert(artifact_id.as_str());
                }
            }
            let claim_artifacts: HashSet<&str> = claim
                .evidence_artifact_ids
                .iter()
                .map(String::as_str)
                .collect();
            if claim_artifacts.len() != claim.evidence_artifact_ids.len()
                || claim_artifacts != expected_artifacts
                || !claim_artifacts.iter().all(|id| artifact_ids.contains(id))
            {
                return Err(
                    "claim evidence references do not exactly match its criterion results".into(),
                );
            }

            let source_mapping_keys: HashSet<(
                &str,
                &str,
                &str,
                ExternalMappingMethod,
                MappingReviewStatus,
                Option<&str>,
            )> = source_claim
                .external_mappings
                .iter()
                .map(|mapping| {
                    (
                        mapping.framework.as_str(),
                        mapping.version.as_str(),
                        mapping.concept.as_str(),
                        mapping.mapping_method,
                        mapping.review_status,
                        mapping.reviewer_reference.as_deref(),
                    )
                })
                .collect();
            let mut mapping_keys = HashSet::new();
            for mapping in &claim.external_mappings {
                let key = (
                    mapping.framework.as_str(),
                    mapping.version.as_str(),
                    mapping.concept.as_str(),
                    mapping.mapping_method,
                    mapping.review_status,
                    mapping.reviewer_reference.as_deref(),
                );
                if !mapping_keys.insert(key) {
                    return Err("claim contains duplicate external taxonomy mappings".into());
                }
                let exists_in_contract = source_claim.external_mappings.iter().any(|source| {
                    source.framework == mapping.framework
                        && source.version == mapping.version
                        && source.concept == mapping.concept
                        && source.mapping_method == mapping.mapping_method
                        && source.review_status == mapping.review_status
                        && source.reviewer_reference == mapping.reviewer_reference
                });
                if !exists_in_contract {
                    return Err(
                        "claim external mapping or its review provenance is not present in its assessment contract"
                            .into(),
                    );
                }
                if mapping.review_status == MappingReviewStatus::Reviewed
                    && mapping
                        .reviewer_reference
                        .as_deref()
                        .unwrap_or("")
                        .trim()
                        .is_empty()
                {
                    return Err("reviewed envelope mapping requires reviewer reference".into());
                }
                if mapping.mapping_method == ExternalMappingMethod::HumanReviewed
                    && mapping.review_status != MappingReviewStatus::Reviewed
                {
                    return Err(
                        "human-reviewed envelope mapping must retain reviewed status".into(),
                    );
                }
            }
            if mapping_keys != source_mapping_keys {
                return Err(
                    "envelope must preserve all taxonomy mappings and their review provenance"
                        .into(),
                );
            }
        }
        Ok(())
    }
}

fn require_min_chars(value: &str, label: &str, minimum: usize) -> Result<(), String> {
    if value.chars().count() < minimum {
        Err(format!(
            "{label} must contain at least {minimum} characters"
        ))
    } else {
        Ok(())
    }
}

fn parse_time(value: &str, label: &str) -> Result<chrono::DateTime<chrono::FixedOffset>, String> {
    chrono::DateTime::parse_from_rfc3339(value)
        .map_err(|_| format!("{label} must be an RFC 3339 timestamp"))
}

#[cfg(test)]
mod tests {
    use super::*;

    const CONTRACT_JSON: &str =
        include_str!("../../../examples/capability-assurance/assessment-contract.json");
    const MANIFEST_JSON: &str =
        include_str!("../../../examples/capability-assurance/evidence-manifest.json");
    const CHALLENGE_JSON: &str =
        include_str!("../../../examples/capability-assurance/challenge-request.json");
    const CAPABILITY_ENVELOPE_JSON: &str =
        include_str!("../../../examples/capability-assurance/capability-envelope.json");

    fn fixtures() -> (AssessmentContract, EvidenceManifest) {
        let contract: AssessmentContract =
            serde_json::from_str(CONTRACT_JSON).expect("typed assessment contract fixture");
        let manifest: EvidenceManifest =
            serde_json::from_str(MANIFEST_JSON).expect("typed evidence manifest fixture");
        (contract, manifest)
    }

    fn verified_context() -> AdjudicationContext {
        AdjudicationContext {
            attempt: AttemptDisposition::Valid,
            proof_verification: VerificationState::Unknown,
            issuer_authority: AuthorityState::Unknown,
            assessor_authority: AuthorityState::Unknown,
            credential_status: CredentialStatusState::Unknown,
        }
    }

    #[test]
    fn positive_contract_and_manifest_fixtures_deserialize_and_validate() {
        let (contract, manifest) = fixtures();
        contract.validate().expect("contract invariants");
        manifest
            .validate_against(&contract)
            .expect("manifest cross-document invariants");
    }

    #[test]
    fn typed_contracts_round_trip_without_serializing_absent_optional_fields_as_null() {
        let (contract, manifest) = fixtures();
        let challenge: ChallengeRequest =
            serde_json::from_str(CHALLENGE_JSON).expect("typed challenge fixture");
        let envelope: CapabilityEnvelope =
            serde_json::from_str(CAPABILITY_ENVELOPE_JSON).expect("typed envelope fixture");

        let contract_value = serde_json::to_value(&contract).expect("serialize contract");
        let manifest_value = serde_json::to_value(&manifest).expect("serialize manifest");
        let challenge_value = serde_json::to_value(&challenge).expect("serialize challenge");
        let envelope_value = serde_json::to_value(&envelope).expect("serialize envelope");

        fn contains_null(value: &serde_json::Value) -> bool {
            match value {
                serde_json::Value::Null => true,
                serde_json::Value::Array(items) => items.iter().any(contains_null),
                serde_json::Value::Object(items) => items.values().any(contains_null),
                _ => false,
            }
        }

        assert!(!contains_null(&contract_value));
        assert!(!contains_null(&manifest_value));
        assert!(!contains_null(&challenge_value));
        assert!(!contains_null(&envelope_value));
        assert_eq!(
            serde_json::from_value::<CapabilityEnvelope>(envelope_value).unwrap(),
            envelope
        );
        assert_eq!(
            serde_json::from_value::<AssessmentContract>(contract_value).unwrap(),
            contract
        );
        assert_eq!(
            serde_json::from_value::<EvidenceManifest>(manifest_value).unwrap(),
            manifest
        );
        assert_eq!(
            serde_json::from_value::<ChallengeRequest>(challenge_value).unwrap(),
            challenge
        );
    }

    #[test]
    fn strict_contract_deserialization_rejects_unknown_top_level_fields() {
        let mut value: serde_json::Value = serde_json::from_str(CONTRACT_JSON).unwrap();
        value["unexpectedTrustScore"] = serde_json::json!(1.0);
        assert!(serde_json::from_value::<AssessmentContract>(value).is_err());
    }

    #[test]
    fn challenge_decline_after_expiry_is_rejected() {
        let mut challenge: ChallengeRequest =
            serde_json::from_str(CHALLENGE_JSON).expect("typed challenge fixture");
        challenge.holder_authorization.status = HolderAuthorizationStatus::Declined;
        challenge.holder_authorization.authorized_at = None;
        challenge.holder_authorization.authorization_artifact_id = None;
        challenge.holder_authorization.declined_at = Some("2027-02-01T10:00:00Z".into());
        challenge.holder_authorization.decline_reason = Some("Declined after expiry".into());
        assert!(challenge.validate().is_err());
    }

    #[test]
    fn non_issuable_capability_envelope_matches_contract_and_manifest() {
        let (contract, manifest) = fixtures();
        let envelope: CapabilityEnvelope =
            serde_json::from_str(CAPABILITY_ENVELOPE_JSON).expect("typed envelope fixture");
        envelope
            .validate_against(&contract, &manifest)
            .expect("envelope source binding");
        assert_eq!(
            envelope.issuer_authority.authority_status,
            EnvelopeAuthorityStatus::Unverified
        );
        assert_eq!(envelope.issuance.state, EnvelopeIssuanceState::NotIssued);
    }

    #[test]
    fn envelope_claim_cannot_change_runtime_environment_binding() {
        let (contract, manifest) = fixtures();
        let mut envelope: CapabilityEnvelope =
            serde_json::from_str(CAPABILITY_ENVELOPE_JSON).expect("typed envelope fixture");
        envelope.claims[0].scope.environment_binding.runtime_profile =
            "unrelated-runtime-profile".into();
        assert!(envelope.validate_against(&contract, &manifest).is_err());
    }

    #[test]
    fn envelope_claim_cannot_omit_contract_performance_conditions() {
        let (contract, manifest) = fixtures();
        let mut envelope: CapabilityEnvelope =
            serde_json::from_str(CAPABILITY_ENVELOPE_JSON).expect("typed envelope fixture");
        envelope.claims[0].scope.performance_conditions.pop();
        assert!(envelope.validate_against(&contract, &manifest).is_err());
    }

    #[test]
    fn envelope_claim_cannot_duplicate_performance_conditions() {
        let (contract, manifest) = fixtures();
        let mut envelope: CapabilityEnvelope =
            serde_json::from_str(CAPABILITY_ENVELOPE_JSON).expect("typed envelope fixture");
        let duplicate = envelope.claims[0].scope.performance_conditions[0].clone();
        envelope.claims[0]
            .scope
            .performance_conditions
            .push(duplicate);
        assert!(envelope.validate_against(&contract, &manifest).is_err());
    }

    #[test]
    fn envelope_claim_cannot_expand_ai_mode_beyond_assessment_contract() {
        let (contract, manifest) = fixtures();
        let mut envelope: CapabilityEnvelope =
            serde_json::from_str(CAPABILITY_ENVELOPE_JSON).expect("typed envelope fixture");
        envelope.claims[0].scope.ai_mode = AiMode::OpenIntelligence;
        assert!(envelope.validate_against(&contract, &manifest).is_err());
    }

    #[test]
    fn envelope_cannot_claim_evidence_not_bound_to_criterion_results() {
        let (contract, manifest) = fixtures();
        let mut envelope: CapabilityEnvelope =
            serde_json::from_str(CAPABILITY_ENVELOPE_JSON).expect("typed envelope fixture");
        envelope.claims[0]
            .evidence_artifact_ids
            .push("artifact-not-in-manifest".into());
        assert!(envelope.validate_against(&contract, &manifest).is_err());
    }

    #[test]
    fn envelope_preserves_taxonomy_review_provenance_from_contract() {
        let (mut contract, manifest) = fixtures();
        let source_claim = contract
            .competency_claims
            .iter_mut()
            .find(|claim| claim.id == "linux.service-admin")
            .expect("service administration competency");
        let mapping = source_claim
            .external_mappings
            .iter_mut()
            .find(|mapping| mapping.framework == "ESCO")
            .expect("fixture taxonomy mapping");
        mapping.mapping_method = ExternalMappingMethod::HumanReviewed;
        mapping.review_status = MappingReviewStatus::Reviewed;
        mapping.reviewer_reference = Some("reviewer-ref-001".into());
        let expected_mapping = mapping.clone();

        let mut envelope: CapabilityEnvelope =
            serde_json::from_str(CAPABILITY_ENVELOPE_JSON).expect("typed envelope fixture");
        let envelope_mapping = envelope.claims[0]
            .external_mappings
            .iter_mut()
            .find(|mapping| mapping.framework == "ESCO")
            .expect("envelope taxonomy mapping");
        envelope_mapping.mapping_method = expected_mapping.mapping_method;
        envelope_mapping.review_status = expected_mapping.review_status;
        envelope_mapping.reviewer_reference = expected_mapping.reviewer_reference.clone();

        envelope
            .validate_against(&contract, &manifest)
            .expect("review provenance is preserved");

        envelope.claims[0]
            .external_mappings
            .iter_mut()
            .find(|mapping| mapping.framework == "ESCO")
            .unwrap()
            .reviewer_reference = None;
        assert!(envelope.validate_against(&contract, &manifest).is_err());
    }

    #[test]
    fn envelope_rejects_issuance_or_verified_authority_status() {
        let value: serde_json::Value = serde_json::from_str(CAPABILITY_ENVELOPE_JSON).unwrap();
        let mut issued = value.clone();
        issued["issuance"]["state"] = serde_json::json!("issued");
        assert!(serde_json::from_value::<CapabilityEnvelope>(issued).is_err());
        let mut verified_issuer = value.clone();
        verified_issuer["issuerAuthority"]["authorityStatus"] = serde_json::json!("verified");
        assert!(serde_json::from_value::<CapabilityEnvelope>(verified_issuer).is_err());
        let mut verified_assessor = value;
        verified_assessor["assuranceVector"]["assessor"]["authorityStatus"] =
            serde_json::json!("verified");
        assert!(serde_json::from_value::<CapabilityEnvelope>(verified_assessor).is_err());
    }

    #[test]
    fn malformed_environment_digest_is_rejected() {
        let (contract, mut manifest) = fixtures();
        manifest.environment.environment_digest = "sha256:not-a-digest".into();
        assert!(manifest.validate_against(&contract).is_err());
    }

    #[test]
    fn empty_environment_provenance_is_rejected() {
        let (contract, mut manifest) = fixtures();
        manifest.environment.tool_policy_version.clear();
        assert!(manifest.validate_against(&contract).is_err());
    }

    #[test]
    fn challenge_fixture_deserializes_and_validates() {
        let challenge: ChallengeRequest =
            serde_json::from_str(CHALLENGE_JSON).expect("typed challenge fixture");
        challenge.validate().expect("challenge safeguards");
    }

    #[test]
    fn demonstrated_performance_never_implies_credential_issuance() {
        let (contract, manifest) = fixtures();
        let result = adjudicate(&contract, &manifest, verified_context()).expect("adjudication");
        assert_eq!(result.performance_outcome, AssessmentOutcome::Demonstrated);
        assert!(!result.issuance.credential_issuance_permitted);
        assert!(
            result
                .issuance
                .holds
                .contains(&IssuanceHold::ProofVerificationIncomplete)
        );
        assert!(
            result
                .issuance
                .holds
                .contains(&IssuanceHold::IssuerAuthorityUnverified)
        );
        assert!(
            result
                .issuance
                .holds
                .contains(&IssuanceHold::ProductionIssuerAdapterNotImplemented)
        );
        assert_eq!(
            result.assurance.identity.required,
            IdentityMethod::SupervisedIdentityChecked
        );
    }

    #[test]
    fn failed_critical_gate_is_non_compensatory() {
        let (contract, mut manifest) = fixtures();
        let result = manifest
            .criterion_results
            .iter_mut()
            .find(|item| item.criterion_id == "criterion.security-preserve")
            .expect("critical security criterion");
        result.outcome = AssessmentOutcome::NotDemonstrated;
        result.critical_gate_passed = false;
        manifest.decision.outcome = AssessmentOutcome::NotDemonstrated;
        let decision = adjudicate(&contract, &manifest, verified_context()).expect("adjudication");
        assert_eq!(
            decision.performance_outcome,
            AssessmentOutcome::NotDemonstrated
        );
        assert!(!decision.issuance.credential_issuance_permitted);
    }

    #[test]
    fn a_critical_gate_cannot_be_marked_demonstrated_when_it_failed() {
        let (contract, mut manifest) = fixtures();
        let result = manifest
            .criterion_results
            .iter_mut()
            .find(|item| item.criterion_id == "criterion.security-preserve")
            .expect("critical security criterion");
        result.critical_gate_passed = false;
        assert!(manifest.validate_against(&contract).is_err());
    }

    #[test]
    fn missing_evidence_reference_is_rejected() {
        let (contract, mut manifest) = fixtures();
        manifest.criterion_results[0].evidence_artifact_ids = vec!["not-present".into()];
        assert!(manifest.validate_against(&contract).is_err());
    }

    #[test]
    fn identity_assurance_downgrade_is_rejected() {
        let (contract, mut manifest) = fixtures();
        manifest.identity_assurance.method = IdentityMethod::AccountBound;
        assert!(manifest.validate_against(&contract).is_err());
    }

    #[test]
    fn missing_transfer_observation_is_rejected() {
        let (contract, mut manifest) = fixtures();
        manifest
            .observed_scenario_family_ids
            .retain(|id| id != "linux-transfer-01");
        assert!(manifest.validate_against(&contract).is_err());
    }

    #[test]
    fn attempt_infrastructure_failure_invalidates_without_grading_the_candidate() {
        let (contract, mut manifest) = fixtures();
        manifest.criterion_results.clear();
        let mut context = verified_context();
        context.attempt = AttemptDisposition::InfrastructureFailure;
        let result = adjudicate(&contract, &manifest, context).expect("invalidated attempt");
        assert_eq!(result.performance_outcome, AssessmentOutcome::Invalidated);
        assert!(result.criterion_findings.is_empty());
        assert!(!result.issuance.credential_issuance_permitted);
        assert!(
            result
                .issuance
                .holds
                .contains(&IssuanceHold::AttemptNotQualified)
        );
    }

    #[test]
    fn unknown_attempt_validity_abstains() {
        let (contract, mut manifest) = fixtures();
        manifest.criterion_results.clear();
        let mut context = verified_context();
        context.attempt = AttemptDisposition::Unknown;
        let result = adjudicate(&contract, &manifest, context).expect("unknown attempt");
        assert_eq!(
            result.performance_outcome,
            AssessmentOutcome::InsufficientEvidence
        );
        assert!(result.criterion_findings.is_empty());
    }

    #[test]
    fn challenge_pending_does_not_require_fictitious_approval_timestamp() {
        let mut challenge: ChallengeRequest =
            serde_json::from_str(CHALLENGE_JSON).expect("typed challenge fixture");
        challenge.holder_authorization.status = HolderAuthorizationStatus::Pending;
        challenge.holder_authorization.authorized_at = None;
        challenge.holder_authorization.authorization_artifact_id = None;
        challenge.validate().expect("pending consent state");
    }

    #[test]
    fn challenge_approval_outside_validity_window_is_rejected() {
        let mut challenge: ChallengeRequest =
            serde_json::from_str(CHALLENGE_JSON).expect("typed challenge fixture");
        challenge.holder_authorization.authorized_at = Some("2027-02-01T10:00:00Z".into());
        assert!(challenge.validate().is_err());
    }

    #[test]
    fn challenge_raw_evidence_disclosure_is_rejected() {
        let mut challenge: ChallengeRequest =
            serde_json::from_str(CHALLENGE_JSON).expect("typed challenge fixture");
        challenge.disclosure.raw_evidence_included = true;
        assert!(challenge.validate().is_err());
    }

    #[test]
    fn unverified_external_authority_never_clears_the_issuance_hold() {
        let (contract, manifest) = fixtures();
        let mut context = verified_context();
        context.proof_verification = VerificationState::Verified;
        context.issuer_authority = AuthorityState::Verified;
        context.assessor_authority = AuthorityState::Verified;
        context.credential_status = CredentialStatusState::Active;
        let result = adjudicate(&contract, &manifest, context).expect("adjudication");
        assert_eq!(result.performance_outcome, AssessmentOutcome::Demonstrated);
        assert!(!result.issuance.credential_issuance_permitted);
        assert_eq!(
            result.issuance.holds,
            vec![IssuanceHold::ProductionIssuerAdapterNotImplemented]
        );
    }
}
