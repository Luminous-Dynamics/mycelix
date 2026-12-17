// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! ORSE-18 typed evidence-dependency assessment.
//!
//! This module extends OIRB's claim-bound origin/polarity assessment with
//! claim-specific typed failure-domain dependencies. It does not replace
//! OIRB, authenticate signatures, estimate statistical correlation, establish
//! empirical truth, or grant action authority.
//!
//! A missing or unresolved dependency path is UNKNOWN, never independent.
//! Provenance dependencies and measured residual correlation are separate
//! evidence dimensions and must not be collapsed into one score.

use super::independence::{
    AssertionVerificationStatus, EvidenceAssertionReceipt, EvidenceIndependenceProfile,
    EvidenceRelation, IndependenceDecision, LineageCoverage, UpperBoundStatus,
    EVIDENCE_INDEPENDENCE_PROFILE_SCHEMA_VERSION,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

pub const TYPED_DEPENDENCY_SCHEMA_VERSION: u16 = 1;
const EXACT_SEARCH_ORIGIN_LIMIT: usize = 24;
const EXACT_SEARCH_NODE_BUDGET: usize = 500_000;

/// Failure mechanisms whose independence can matter to a particular claim.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FailureMode {
    MeasurementValue,
    Calibration,
    Transformation,
    CommonCause,
    Timebase,
    Integrity,
    Availability,
    Custody,
}

/// Typed provenance node classes. A node kind is not a trust level.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DependencyNodeKind {
    EvidenceOrigin,
    Observer,
    Instrument,
    CalibrationArtifact,
    ReferenceStandard,
    CollectionSession,
    Environment,
    Operator,
    Organization,
    Dataset,
    Pipeline,
    SoftwareBuild,
    Configuration,
    Model,
    Checkpoint,
    TrainingCorpus,
    Transformation,
    Aggregation,
    Gateway,
    Clock,
    PowerSupply,
    Storage,
    CustodyProcess,
    IntegrityAuthority,
}

/// Typed relationship from a derived observation to an upstream dependency.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DependencyRelation {
    MeasuredBy,
    CalibratedWith,
    CollectedBy,
    DerivedFrom,
    CopiedFrom,
    TransformedBy,
    TrainedOn,
    SharesUpstreamSource,
    ReplayedFrom,
    IndependentlyReplicatedUnder,
    PoweredBy,
    ClockedBy,
    TransportedBy,
    StoredBy,
    AuthenticatedBy,
    OperatedBy,
    ObservedUnder,
}

/// Minimum failure dimensions implied by a dependency relation.
/// These are minimums: profiles may add dimensions, but cannot omit them.
fn minimum_failure_modes_for_relation(relation: DependencyRelation) -> &'static [FailureMode] {
    use DependencyRelation::*;
    use FailureMode::*;

    match relation {
        MeasuredBy
        | CollectedBy
        | DerivedFrom
        | CopiedFrom
        | SharesUpstreamSource
        | ReplayedFrom
        | OperatedBy => &[MeasurementValue],
        CalibratedWith => &[Calibration],
        TransformedBy | TrainedOn => &[Transformation],
        PoweredBy | ObservedUnder => &[CommonCause],
        ClockedBy => &[Timebase],
        TransportedBy => &[Availability],
        StoredBy => &[Custody],
        AuthenticatedBy => &[Integrity],
        IndependentlyReplicatedUnder => &[],
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DependencyVerificationStatus {
    Verified,
    Unverified,
    Invalid,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DependencyUncertainty {
    Resolved,
    Partial,
    Unknown,
}

/// Signed-action time scope for an edge or a coverage statement.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DependencyValidity {
    pub valid_from: Option<u64>,
    pub valid_until: Option<u64>,
}

impl DependencyValidity {
    fn validate(&self) -> Result<(), TypedDependencyError> {
        if let (Some(start), Some(end)) = (self.valid_from, self.valid_until) {
            if start > end {
                return Err(TypedDependencyError::InvertedValidityWindow);
            }
        }
        Ok(())
    }

    fn covers(&self, instant: u64) -> bool {
        self.valid_from.map_or(true, |start| start <= instant)
            && self.valid_until.map_or(true, |end| instant <= end)
    }
}

/// Metadata-only attestation. The SDK checks shape and declared verification
/// state; the caller must authenticate the issuer, signature and referenced
/// bytes before invoking this assessment.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DependencyAttestation {
    pub evidence_ref: Option<String>,
    pub issuer_ref: Option<String>,
    pub signature_ref: Option<String>,
    pub verification_status: DependencyVerificationStatus,
    pub uncertainty: DependencyUncertainty,
    pub validity: DependencyValidity,
}

impl DependencyAttestation {
    fn validate_shape(&self) -> Result<(), TypedDependencyError> {
        for value in [
            self.evidence_ref.as_deref(),
            self.issuer_ref.as_deref(),
            self.signature_ref.as_deref(),
        ]
        .into_iter()
        .flatten()
        {
            if value.trim().is_empty() {
                return Err(TypedDependencyError::EmptyAttestationReference);
            }
        }
        if self.verification_status == DependencyVerificationStatus::Verified
            && (self.evidence_ref.as_deref().map_or(true, str::is_empty)
                || self.issuer_ref.as_deref().map_or(true, str::is_empty)
                || self.signature_ref.as_deref().map_or(true, str::is_empty))
        {
            return Err(TypedDependencyError::VerifiedAttestationMissingReferences);
        }
        self.validity.validate()
    }

    fn is_usable_at(&self, instant: u64) -> bool {
        self.verification_status == DependencyVerificationStatus::Verified
            && self.uncertainty == DependencyUncertainty::Resolved
            && self.validity.covers(instant)
    }
}

/// One node in the typed lineage graph.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DependencyNode {
    pub node_id: String,
    pub kind: DependencyNodeKind,
}

/// One edge from a derived/observed node to an upstream dependency.
/// failure_modes describe which failure dimensions this relationship can
/// transmit along the path. A mode survives a path only when every edge on
/// that path declares that mode.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DependencyEdge {
    pub edge_id: String,
    pub from_node_id: String,
    pub to_node_id: String,
    pub relation: DependencyRelation,
    pub failure_modes: BTreeSet<FailureMode>,
    pub attestation: DependencyAttestation,
}

/// Completeness is itself claim-bound evidence. An unsigned or stale
/// declaration of Complete is not accepted as proof that no upstream
/// dependencies are missing.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FailureModeCoverage {
    pub failure_mode: FailureMode,
    pub coverage: LineageCoverage,
    pub attestation: DependencyAttestation,
}

/// One canonical supporting origin from the OIRB profile and its graph root.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OriginDependencyRecord {
    pub canonical_origin_id: String,
    pub evidence_node_id: String,
    pub coverage_by_mode: Vec<FailureModeCoverage>,
}

/// Typed graph projection for one exact claim and evaluation instant.
/// It is not a replacement evidence store or authority ledger.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TypedDependencyGraph {
    pub schema_version: u16,
    pub claim_digest: String,
    pub graph_ref: String,
    pub verifier_profile_ref: String,
    pub evaluated_at: u64,
    pub nodes: Vec<DependencyNode>,
    pub edges: Vec<DependencyEdge>,
    pub origins: Vec<OriginDependencyRecord>,
}

/// Claim-specific selection of which failure dimensions must be independent.
/// A static measurement may require measurement/calibration independence;
/// a transient event claim may additionally require independent timebases.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TypedDependencyPolicy {
    pub schema_version: u16,
    pub claim_profile_id: String,
    pub claim_class: String,
    pub required_failure_modes: BTreeSet<FailureMode>,
    pub minimum_independent_origins: usize,
    pub evaluation_time: u64,
    /// Authenticated, time-valid attestation over the exact serialized policy
    /// (claim class, required dimensions, threshold and evaluation instant).
    pub policy_attestation: DependencyAttestation,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SharedDependency {
    pub failure_mode: FailureMode,
    pub dependency_node_id: String,
    pub canonical_origin_ids: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ConflictPair {
    pub left_origin_id: String,
    pub right_origin_id: String,
    pub shared_failure_modes: BTreeSet<FailureMode>,
    pub shared_dependency_node_ids: BTreeSet<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct IndependentSetSearch {
    /// A verified conflict-free set; its size is a lower bound on the maximum.
    pub selected_origin_ids: Vec<String>,
    /// True only when the exact maximum independent set search completed.
    pub exact: bool,
    pub explored_nodes: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TypedDependencyDecision {
    Sufficient,
    Insufficient,
    Indeterminate,
}

/// Multi-dimensional dependency assessment. No field is a probability, truth
/// score, safety certificate, or authorization decision.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct TypedDependencyAssessment {
    pub schema_version: u16,
    pub claim_digest: String,
    pub claim_profile_id: String,
    pub claim_class: String,
    pub required_failure_modes: BTreeSet<FailureMode>,
    pub minimum_independent_origins: usize,
    pub supporting_origin_count: usize,
    pub independent_origin_count_lower_bound: usize,
    pub possible_independent_origin_count_upper_bound: Option<usize>,
    pub decision: TypedDependencyDecision,
    pub independent_set: IndependentSetSearch,
    pub unresolved_origin_ids: Vec<String>,
    pub per_mode_independent_origin_lower_bounds: BTreeMap<FailureMode, usize>,
    pub shared_dependencies: Vec<SharedDependency>,
    pub conflict_pairs: Vec<ConflictPair>,
    pub verified_edge_count: usize,
    pub unverified_edge_count: usize,
    pub out_of_scope_edge_count: usize,
    pub partially_resolved_edge_count: usize,
}

#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum TypedDependencyError {
    #[error("unsupported typed dependency schema version")]
    UnsupportedSchemaVersion,
    #[error("claim digest is empty or does not match the OIRB profile")]
    ClaimDigestMismatch,
    #[error("graph, verifier, or claim-profile reference is missing")]
    MissingReference,
    #[error("policy must require at least one failure mode and one origin")]
    EmptyPolicy,
    #[error("graph contains a duplicate or empty node ID")]
    DuplicateNodeId,
    #[error("graph contains a duplicate or empty edge ID")]
    DuplicateEdgeId,
    #[error("dependency edge references a missing node")]
    DanglingEdge,
    #[error("origin record references a missing or non-evidence node")]
    InvalidOriginNode,
    #[error("multiple canonical origins resolve to the same evidence root node")]
    DuplicateEvidenceRoot,
    #[error("duplicate canonical origin record")]
    DuplicateOriginRecord,
    #[error("dependency graph contains an origin absent from the OIRB supporting-origin set")]
    UnexpectedOriginRecord,
    #[error("duplicate failure-mode coverage record")]
    DuplicateCoverageRecord,
    #[error("empty dependency edge failure-mode set")]
    EmptyFailureModes,
    #[error("dependency relation omits a required failure mode")]
    RelationMissingRequiredFailureMode,
    #[error("empty attestation reference")]
    EmptyAttestationReference,
    #[error("verified attestation lacks evidence, issuer, or signature reference")]
    VerifiedAttestationMissingReferences,
    #[error("inverted validity interval")]
    InvertedValidityWindow,
    #[error("dependency attestation is explicitly invalid")]
    InvalidAttestation,
    #[error("verified dependency graph contains a directed cycle")]
    DependencyCycle,
    #[error("base OIRB evidence-independence profile is structurally invalid")]
    InvalidBaseProfile,
    #[error("policy and graph evaluation instants differ")]
    EvaluationTimeMismatch,
    #[error("claim-specific dependency policy is not authenticated and time-valid")]
    UnverifiedPolicy,
    #[error("typed dependency threshold is weaker than the upstream OIRB minimum")]
    PolicyThresholdBelowOIRB,
    #[error("typed dependency graph uses a different verifier profile from OIRB")]
    VerifierProfileMismatch,
    #[error("verified independent-set lower bound exceeds authenticated upper bound")]
    UpperBoundBelowLowerBound,
}

#[derive(Clone, Debug)]
struct OriginState {
    canonical_origin_id: String,
    dependencies: BTreeMap<FailureMode, BTreeSet<String>>,
    complete_modes: BTreeSet<FailureMode>,
    unresolved_modes: BTreeSet<FailureMode>,
}

impl OriginState {
    fn complete_for(&self, mode: FailureMode) -> bool {
        self.complete_modes.contains(&mode) && !self.unresolved_modes.contains(&mode)
    }

    fn complete_for_all(&self, modes: &BTreeSet<FailureMode>) -> bool {
        modes.iter().all(|mode| self.complete_for(*mode))
    }
}

#[derive(Default)]
struct EdgeCounters {
    verified: usize,
    unverified: usize,
    out_of_scope: usize,
    partial: usize,
}

fn assess_attestation(
    attestation: &DependencyAttestation,
    evaluation_time: u64,
    counters: &mut EdgeCounters,
) -> Result<bool, TypedDependencyError> {
    attestation.validate_shape()?;
    match attestation.verification_status {
        DependencyVerificationStatus::Invalid => Err(TypedDependencyError::InvalidAttestation),
        DependencyVerificationStatus::Unverified => {
            counters.unverified += 1;
            Ok(false)
        }
        DependencyVerificationStatus::Verified => {
            if !attestation.validity.covers(evaluation_time) {
                counters.out_of_scope += 1;
                return Ok(false);
            }
            if attestation.uncertainty != DependencyUncertainty::Resolved {
                counters.partial += 1;
                return Ok(false);
            }
            counters.verified += 1;
            Ok(true)
        }
    }
}

fn validate_base_profile(
    profile: &EvidenceIndependenceProfile,
) -> Result<(), TypedDependencyError> {
    if profile.schema_version != EVIDENCE_INDEPENDENCE_PROFILE_SCHEMA_VERSION
        || profile.claim_digest.trim().is_empty()
        || profile.minimum_supporting_origins == 0
    {
        return Err(TypedDependencyError::InvalidBaseProfile);
    }

    fn collect_unique(values: &[String]) -> Result<BTreeSet<String>, TypedDependencyError> {
        let mut result = BTreeSet::new();
        for value in values {
            if value.trim().is_empty() || !result.insert(value.clone()) {
                return Err(TypedDependencyError::InvalidBaseProfile);
            }
        }
        Ok(result)
    }

    let supporting = collect_unique(&profile.canonical_supporting_origin_ids)?;
    let refuting = collect_unique(&profile.canonical_refuting_origin_ids)?;
    let mixed = collect_unique(&profile.canonical_mixed_origin_ids)?;
    let contextual = collect_unique(&profile.canonical_contextual_origin_ids)?;
    let unclear = collect_unique(&profile.canonical_unclear_origin_ids)?;

    if profile.verified_independent_origins_lower_bound as usize != supporting.len() {
        return Err(TypedDependencyError::InvalidBaseProfile);
    }

    let mut assertion_ids = BTreeSet::new();
    let mut receipt_supporting = BTreeSet::new();
    let mut receipt_refuting = BTreeSet::new();
    let mut receipt_mixed = BTreeSet::new();
    let mut receipt_contextual = BTreeSet::new();
    let mut receipt_unclear = BTreeSet::new();
    let mut unverified_count = 0u32;
    let mut invalid_count = 0u32;
    let mut unclear_count = 0u32;

    for receipt in &profile.evidence_assertions {
        if receipt.assertion_id.trim().is_empty()
            || receipt.asserted_origin_id.trim().is_empty()
            || receipt.evidence_ref.trim().is_empty()
            || receipt
                .lineage_proof_ref
                .as_deref()
                .is_some_and(|value| value.trim().is_empty())
            || !assertion_ids.insert(receipt.assertion_id.as_str())
        {
            return Err(TypedDependencyError::InvalidBaseProfile);
        }

        match receipt.verification_status {
            AssertionVerificationStatus::Verified => {
                let Some(origin) = receipt
                    .canonical_origin_id
                    .as_deref()
                    .filter(|value| !value.trim().is_empty())
                else {
                    return Err(TypedDependencyError::InvalidBaseProfile);
                };
                let Some(relation) = receipt.relation else {
                    return Err(TypedDependencyError::InvalidBaseProfile);
                };
                match relation {
                    EvidenceRelation::Supports => { receipt_supporting.insert(origin.to_string()); }
                    EvidenceRelation::Refutes => { receipt_refuting.insert(origin.to_string()); }
                    EvidenceRelation::Mixed => { receipt_mixed.insert(origin.to_string()); }
                    EvidenceRelation::Contextual => { receipt_contextual.insert(origin.to_string()); }
                    EvidenceRelation::Unclear => {
                        unclear_count = unclear_count.saturating_add(1);
                        receipt_unclear.insert(origin.to_string());
                    }
                }
            }
            AssertionVerificationStatus::Unverified => {
                if receipt.canonical_origin_id.is_some() || receipt.relation.is_some() {
                    return Err(TypedDependencyError::InvalidBaseProfile);
                }
                unverified_count = unverified_count.saturating_add(1);
            }
            AssertionVerificationStatus::Invalid => {
                if receipt.canonical_origin_id.is_some() || receipt.relation.is_some() {
                    return Err(TypedDependencyError::InvalidBaseProfile);
                }
                invalid_count = invalid_count.saturating_add(1);
            }
        }
    }

    if supporting != receipt_supporting
        || refuting != receipt_refuting
        || mixed != receipt_mixed
        || contextual != receipt_contextual
        || unclear != receipt_unclear
        || unverified_count != profile.unverified_assertion_count
        || invalid_count != profile.invalid_assertion_count
        || unclear_count != profile.unclear_relation_assertion_count
    {
        return Err(TypedDependencyError::InvalidBaseProfile);
    }

    match (
        profile.upper_bound_status,
        profile.possible_supporting_origins_upper_bound,
    ) {
        (UpperBoundStatus::Verified, Some(upper))
            if upper >= profile.verified_independent_origins_lower_bound => {}
        (UpperBoundStatus::NotProvided, None)
        | (UpperBoundStatus::Unverified, None)
        | (UpperBoundStatus::Invalid, None) => {}
        _ => return Err(TypedDependencyError::InvalidBaseProfile),
    }

    let lower = profile.verified_independent_origins_lower_bound;
    let threshold = profile.minimum_supporting_origins;
    match profile.decision {
        IndependenceDecision::Sufficient if lower >= threshold => {}
        IndependenceDecision::Insufficient
            if profile.upper_bound_status == UpperBoundStatus::Verified
                && profile
                    .possible_supporting_origins_upper_bound
                    .is_some_and(|upper| upper < threshold) => {}
        IndependenceDecision::Indeterminate
            if lower < threshold
                && !profile
                    .possible_supporting_origins_upper_bound
                    .is_some_and(|upper| {
                        profile.upper_bound_status == UpperBoundStatus::Verified
                            && upper < threshold
                    }) => {}
        _ => return Err(TypedDependencyError::InvalidBaseProfile),
    }

    for reference in [
        profile.verifier_profile_ref.as_deref(),
        profile.policy_profile_ref.as_deref(),
    ]
    .into_iter()
    .flatten()
    {
        if reference.trim().is_empty() {
            return Err(TypedDependencyError::InvalidBaseProfile);
        }
    }

    Ok(())
}

/// Compose a previously authenticated OIRB profile with a typed dependency
/// graph. This function validates declarations and graph consistency only;
/// the caller remains responsible for cryptographic authentication.
pub fn assess_typed_dependencies(
    base: &EvidenceIndependenceProfile,
    graph: &TypedDependencyGraph,
    policy: &TypedDependencyPolicy,
) -> Result<TypedDependencyAssessment, TypedDependencyError> {
    validate_base_profile(base)?;

    if graph.schema_version != TYPED_DEPENDENCY_SCHEMA_VERSION
        || policy.schema_version != TYPED_DEPENDENCY_SCHEMA_VERSION
    {
        return Err(TypedDependencyError::UnsupportedSchemaVersion);
    }
    if graph.claim_digest.trim().is_empty() || graph.claim_digest != base.claim_digest {
        return Err(TypedDependencyError::ClaimDigestMismatch);
    }
    if graph.graph_ref.trim().is_empty()
        || graph.verifier_profile_ref.trim().is_empty()
        || policy.claim_profile_id.trim().is_empty()
        || policy.claim_class.trim().is_empty()
    {
        return Err(TypedDependencyError::MissingReference);
    }
    let Some(base_verifier_profile_ref) = base.verifier_profile_ref.as_deref() else {
        return Err(TypedDependencyError::MissingReference);
    };
    if base_verifier_profile_ref.trim().is_empty()
        || base_verifier_profile_ref != graph.verifier_profile_ref
    {
        return Err(TypedDependencyError::VerifierProfileMismatch);
    }
    if policy.minimum_independent_origins < base.minimum_supporting_origins as usize {
        return Err(TypedDependencyError::PolicyThresholdBelowOIRB);
    }
    if policy.required_failure_modes.is_empty() || policy.minimum_independent_origins == 0 {
        return Err(TypedDependencyError::EmptyPolicy);
    }
    if graph.evaluated_at != policy.evaluation_time {
        return Err(TypedDependencyError::EvaluationTimeMismatch);
    }
    if !policy
        .policy_attestation
        .is_usable_at(policy.evaluation_time)
    {
        return Err(TypedDependencyError::UnverifiedPolicy);
    }

    let node_map = validate_nodes(&graph.nodes)?;
    let mut counters = EdgeCounters::default();
    let adjacency = validate_edges(
        &graph.edges,
        &node_map,
        policy.evaluation_time,
        &mut counters,
    )?;
    ensure_acyclic(&graph.nodes, &graph.edges, policy.evaluation_time)?;

    let base_origin_ids: BTreeSet<&str> = base
        .canonical_supporting_origin_ids
        .iter()
        .map(String::as_str)
        .collect();
    let mut origin_records = BTreeMap::new();
    let mut evidence_roots = BTreeSet::new();
    for record in &graph.origins {
        if !base_origin_ids.contains(record.canonical_origin_id.as_str()) {
            return Err(TypedDependencyError::UnexpectedOriginRecord);
        }
        let node = node_map
            .get(record.evidence_node_id.as_str())
            .ok_or(TypedDependencyError::InvalidOriginNode)?;
        if node.kind != DependencyNodeKind::EvidenceOrigin {
            return Err(TypedDependencyError::InvalidOriginNode);
        }
        if !evidence_roots.insert(record.evidence_node_id.as_str()) {
            return Err(TypedDependencyError::DuplicateEvidenceRoot);
        }
        if record.canonical_origin_id.trim().is_empty()
            || origin_records
                .insert(record.canonical_origin_id.as_str(), record)
                .is_some()
        {
            return Err(TypedDependencyError::DuplicateOriginRecord);
        }
    }

    let required = &policy.required_failure_modes;
    let mut states = Vec::new();

    for canonical_origin_id in &base.canonical_supporting_origin_ids {
        let Some(record) = origin_records.get(canonical_origin_id.as_str()) else {
            states.push(OriginState {
                canonical_origin_id: canonical_origin_id.clone(),
                dependencies: BTreeMap::new(),
                complete_modes: BTreeSet::new(),
                unresolved_modes: required.clone(),
            });
            continue;
        };

        let mut coverage = BTreeMap::new();
        for row in &record.coverage_by_mode {
            if coverage.insert(row.failure_mode, row).is_some() {
                return Err(TypedDependencyError::DuplicateCoverageRecord);
            }
        }

        let mut state = OriginState {
            canonical_origin_id: canonical_origin_id.clone(),
            dependencies: BTreeMap::new(),
            complete_modes: BTreeSet::new(),
            unresolved_modes: BTreeSet::new(),
        };

        for mode in required {
            let Some(row) = coverage.get(mode) else {
                state.unresolved_modes.insert(*mode);
                continue;
            };
            let usable = assess_attestation(
                &row.attestation,
                policy.evaluation_time,
                &mut EdgeCounters::default(),
            )?;
            if row.coverage == LineageCoverage::Complete && usable {
                state.complete_modes.insert(*mode);
            } else {
                state.unresolved_modes.insert(*mode);
            }
        }

        collect_origin_dependencies(
            &record.evidence_node_id,
            &adjacency,
            required,
            policy.evaluation_time,
            &mut state,
        )?;

        states.push(state);
    }

    states.sort_by(|left, right| {
        left.canonical_origin_id.cmp(&right.canonical_origin_id)
    });

    let mut per_mode_independent_origin_lower_bounds = BTreeMap::new();
    let mut all_conflicts = BTreeMap::new();
    for mode in required {
        let eligible: Vec<&OriginState> = states
            .iter()
            .filter(|state| state.complete_for(*mode))
            .collect();
        let one_mode: BTreeSet<FailureMode> = [*mode].into_iter().collect();
        let (adjacency, _shared) = build_conflict_graph(&eligible, &one_mode);
        let selected = select_independent_set(&eligible, &adjacency);
        per_mode_independent_origin_lower_bounds.insert(*mode, selected.selected_origin_ids.len());
        for pair in build_conflict_pairs(&eligible, &one_mode) {
            all_conflicts
                .entry((pair.left_origin_id.clone(), pair.right_origin_id.clone()))
                .and_modify(|existing: &mut ConflictPair| {
                    existing.shared_failure_modes.extend(pair.shared_failure_modes.iter().copied());
                    existing.shared_dependency_node_ids.extend(
                        pair.shared_dependency_node_ids.iter().cloned(),
                    );
                })
                .or_insert(pair);
        }
    }

    let eligible_all: Vec<&OriginState> = states
        .iter()
        .filter(|state| state.complete_for_all(required))
        .collect();
    let (combined_adjacency, shared_dependencies) = build_conflict_graph(&eligible_all, required);
    let independent_set = select_independent_set(&eligible_all, &combined_adjacency);
    let independent_origin_count_lower_bound = independent_set.selected_origin_ids.len();

    let mut unresolved_origin_ids: Vec<String> = states
        .iter()
        .filter(|state| !state.complete_for_all(required))
        .map(|state| state.canonical_origin_id.clone())
        .collect();
    unresolved_origin_ids.sort();

    // A verified OIRB upper bound on supporting origins is also an upper bound
    // on independent groups. If every declared origin is fully resolved and
    // the exact conflict search completed, the exact independence number is
    // a tighter bound. Missing origins or incomplete lineage keep the result
    // conservative.
    let authenticated_origin_upper = if base.upper_bound_status == UpperBoundStatus::Verified {
        base.possible_supporting_origins_upper_bound.map(|value| value as usize)
    } else {
        None
    };
    let all_visible_origins_resolved =
        unresolved_origin_ids.is_empty()
            && states.len() == base.canonical_supporting_origin_ids.len();
    // The exact conflict-graph optimum is an upper bound over the entire
    // claim only when OIRB proves that no additional supporting origins are
    // possible. Otherwise retain OIRB's wider authenticated upper bound.
    let possible_independent_origin_count_upper_bound =
        if all_visible_origins_resolved
            && independent_set.exact
            && authenticated_origin_upper
                == Some(base.canonical_supporting_origin_ids.len())
        {
            Some(independent_origin_count_lower_bound)
        } else {
            authenticated_origin_upper
        };

    if possible_independent_origin_count_upper_bound
        .is_some_and(|upper| upper < independent_origin_count_lower_bound)
    {
        return Err(TypedDependencyError::UpperBoundBelowLowerBound);
    }

    let decision = if independent_origin_count_lower_bound >= policy.minimum_independent_origins {
        TypedDependencyDecision::Sufficient
    } else if possible_independent_origin_count_upper_bound
        .is_some_and(|upper| upper < policy.minimum_independent_origins)
    {
        TypedDependencyDecision::Insufficient
    } else {
        TypedDependencyDecision::Indeterminate
    };

    let mut conflict_pairs: Vec<ConflictPair> = all_conflicts.into_values().collect();
    conflict_pairs.sort_by(|left, right| {
        (&left.left_origin_id, &left.right_origin_id)
            .cmp(&(&right.left_origin_id, &right.right_origin_id))
    });

    Ok(TypedDependencyAssessment {
        schema_version: TYPED_DEPENDENCY_SCHEMA_VERSION,
        claim_digest: base.claim_digest.clone(),
        claim_profile_id: policy.claim_profile_id.clone(),
        claim_class: policy.claim_class.clone(),
        required_failure_modes: required.clone(),
        minimum_independent_origins: policy.minimum_independent_origins,
        supporting_origin_count: base.canonical_supporting_origin_ids.len(),
        independent_origin_count_lower_bound,
        possible_independent_origin_count_upper_bound,
        decision,
        independent_set,
        unresolved_origin_ids,
        per_mode_independent_origin_lower_bounds,
        shared_dependencies,
        conflict_pairs,
        verified_edge_count: counters.verified,
        unverified_edge_count: counters.unverified,
        out_of_scope_edge_count: counters.out_of_scope,
        partially_resolved_edge_count: counters.partial,
    })
}

fn validate_nodes<'a>(
    nodes: &'a [DependencyNode],
) -> Result<BTreeMap<&'a str, &'a DependencyNode>, TypedDependencyError> {
    let mut map = BTreeMap::new();
    for node in nodes {
        if node.node_id.trim().is_empty()
            || map.insert(node.node_id.as_str(), node).is_some()
        {
            return Err(TypedDependencyError::DuplicateNodeId);
        }
    }
    Ok(map)
}

fn validate_edges<'a>(
    edges: &'a [DependencyEdge],
    nodes: &BTreeMap<&str, &DependencyNode>,
    evaluation_time: u64,
    counters: &mut EdgeCounters,
) -> Result<BTreeMap<&'a str, Vec<&'a DependencyEdge>>, TypedDependencyError> {
    let mut ids = BTreeSet::new();
    let mut adjacency: BTreeMap<&str, Vec<&DependencyEdge>> = BTreeMap::new();

    for edge in edges {
        if edge.edge_id.trim().is_empty() || !ids.insert(edge.edge_id.as_str()) {
            return Err(TypedDependencyError::DuplicateEdgeId);
        }
        if edge.from_node_id.trim().is_empty()
            || edge.to_node_id.trim().is_empty()
            || !nodes.contains_key(edge.from_node_id.as_str())
            || !nodes.contains_key(edge.to_node_id.as_str())
        {
            return Err(TypedDependencyError::DanglingEdge);
        }
        if edge.failure_modes.is_empty()
            && edge.relation != DependencyRelation::IndependentlyReplicatedUnder
        {
            return Err(TypedDependencyError::EmptyFailureModes);
        }
        let minimum_modes = minimum_failure_modes_for_relation(edge.relation);
        if !minimum_modes
            .iter()
            .all(|mode| edge.failure_modes.contains(mode))
        {
            return Err(TypedDependencyError::RelationMissingRequiredFailureMode);
        }
        let _ = assess_attestation(&edge.attestation, evaluation_time, counters)?;
        adjacency
            .entry(edge.from_node_id.as_str())
            .or_default()
            .push(edge);
    }

    for values in adjacency.values_mut() {
        values.sort_by(|left, right| left.edge_id.cmp(&right.edge_id));
    }
    Ok(adjacency)
}

fn ensure_acyclic(
    nodes: &[DependencyNode],
    edges: &[DependencyEdge],
    evaluation_time: u64,
) -> Result<(), TypedDependencyError> {
    let mut indegree: BTreeMap<&str, usize> =
        nodes.iter().map(|node| (node.node_id.as_str(), 0)).collect();
    let mut adjacency: BTreeMap<&str, Vec<&str>> = BTreeMap::new();

    for edge in edges {
        let usable = edge.attestation.verification_status == DependencyVerificationStatus::Verified
            && edge.attestation.uncertainty == DependencyUncertainty::Resolved
            && edge.attestation.validity.covers(evaluation_time);
        if usable {
            *indegree.entry(edge.to_node_id.as_str()).or_default() += 1;
            adjacency
                .entry(edge.from_node_id.as_str())
                .or_default()
                .push(edge.to_node_id.as_str());
        }
    }

    let mut queue: VecDeque<&str> = indegree
        .iter()
        .filter_map(|(node, degree)| (*degree == 0).then_some(*node))
        .collect();
    let mut visited = 0usize;
    while let Some(node) = queue.pop_front() {
        visited += 1;
        if let Some(children) = adjacency.get(node) {
            for child in children {
                let degree = indegree.get_mut(child).expect("validated node");
                *degree -= 1;
                if *degree == 0 {
                    queue.push_back(child);
                }
            }
        }
    }
    if visited != nodes.len() {
        return Err(TypedDependencyError::DependencyCycle);
    }
    Ok(())
}

fn collect_origin_dependencies(
    root: &str,
    adjacency: &BTreeMap<&str, Vec<&DependencyEdge>>,
    required: &BTreeSet<FailureMode>,
    evaluation_time: u64,
    state: &mut OriginState,
) -> Result<(), TypedDependencyError> {
    let mut queue: VecDeque<(String, Option<BTreeSet<FailureMode>>)> = VecDeque::new();
    let mut visited = BTreeSet::new();
    queue.push_back((root.to_string(), None));

    while let Some((node_id, inherited_modes)) = queue.pop_front() {
        if !visited.insert((node_id.clone(), inherited_modes.clone())) {
            continue;
        }
        let Some(edges) = adjacency.get(node_id.as_str()) else {
            continue;
        };

        for edge in edges {
            if edge.attestation.verification_status == DependencyVerificationStatus::Invalid {
                return Err(TypedDependencyError::InvalidAttestation);
            }

            let edge_modes: BTreeSet<FailureMode> = edge
                .failure_modes
                .intersection(required)
                .copied()
                .collect();
            // An independently-replicated-under edge is a positive context
            // attestation, not a shared failure dependency. It is retained in
            // the graph but contributes no conflict edge by itself.
            if edge_modes.is_empty() {
                continue;
            }
            let path_modes = match &inherited_modes {
                None => edge_modes,
                Some(previous) => previous.intersection(&edge_modes).copied().collect(),
            };

            let usable = edge.attestation.is_usable_at(evaluation_time);
            if !usable {
                // An unverified or stale edge cannot justify independence.
                // The declared labels are hints only, so unresolved scope is
                // conservatively widened to every mode required by this claim.
                state.unresolved_modes.extend(required.iter().copied());
                continue;
            }

            if path_modes.is_empty() {
                continue;
            }
            for mode in &path_modes {
                state
                    .dependencies
                    .entry(*mode)
                    .or_default()
                    .insert(edge.to_node_id.clone());
            }
            queue.push_back((edge.to_node_id.clone(), Some(path_modes)));
        }
    }
    Ok(())
}

fn build_conflict_graph(
    eligible: &[&OriginState],
    modes: &BTreeSet<FailureMode>,
) -> (Vec<BTreeSet<usize>>, Vec<SharedDependency>) {
    let mut adjacency = vec![BTreeSet::new(); eligible.len()];
    let mut owners: BTreeMap<(FailureMode, String), Vec<usize>> = BTreeMap::new();

    for (index, state) in eligible.iter().enumerate() {
        for mode in modes {
            if let Some(dependencies) = state.dependencies.get(mode) {
                for dependency in dependencies {
                    owners
                        .entry((*mode, dependency.clone()))
                        .or_default()
                        .push(index);
                }
            }
        }
    }

    let mut shared_dependencies = Vec::new();
    for ((mode, dependency_node_id), indices) in owners {
        if indices.len() < 2 {
            continue;
        }
        let mut origin_ids: Vec<String> = indices
            .iter()
            .map(|index| eligible[*index].canonical_origin_id.clone())
            .collect();
        origin_ids.sort();
        origin_ids.dedup();

        for left_position in 0..indices.len() {
            for right_position in (left_position + 1)..indices.len() {
                let left = indices[left_position];
                let right = indices[right_position];
                if left != right {
                    adjacency[left].insert(right);
                    adjacency[right].insert(left);
                }
            }
        }
        shared_dependencies.push(SharedDependency {
            failure_mode: mode,
            dependency_node_id,
            canonical_origin_ids: origin_ids,
        });
    }

    shared_dependencies.sort_by(|left, right| {
        (&left.failure_mode, &left.dependency_node_id)
            .cmp(&(&right.failure_mode, &right.dependency_node_id))
    });
    (adjacency, shared_dependencies)
}

fn build_conflict_pairs(
    eligible: &[&OriginState],
    modes: &BTreeSet<FailureMode>,
) -> Vec<ConflictPair> {
    let mut pairs: BTreeMap<(usize, usize), ConflictPair> = BTreeMap::new();
    for mode in modes {
        let mut owners: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
        for (index, state) in eligible.iter().enumerate() {
            if let Some(dependencies) = state.dependencies.get(mode) {
                for dependency in dependencies {
                    owners.entry(dependency.as_str()).or_default().push(index);
                }
            }
        }
        for (dependency, indices) in owners {
            for left_position in 0..indices.len() {
                for right_position in (left_position + 1)..indices.len() {
                    let left = indices[left_position];
                    let right = indices[right_position];
                    if left == right {
                        continue;
                    }
                    let key = (left.min(right), left.max(right));
                    let entry = pairs.entry(key).or_insert_with(|| ConflictPair {
                        left_origin_id: eligible[key.0].canonical_origin_id.clone(),
                        right_origin_id: eligible[key.1].canonical_origin_id.clone(),
                        shared_failure_modes: BTreeSet::new(),
                        shared_dependency_node_ids: BTreeSet::new(),
                    });
                    entry.shared_failure_modes.insert(*mode);
                    entry.shared_dependency_node_ids.insert(dependency.to_string());
                }
            }
        }
    }
    pairs.into_values().collect()
}

#[derive(Clone, Debug)]
struct Selection {
    indices: Vec<usize>,
    exact: bool,
    explored_nodes: usize,
}

/// Find a conflict-free subset. Small graphs use bounded exact branch-and-bound;
/// large graphs use a deterministic degree-ordered greedy independent set.
/// Both outputs are valid lower bounds. The greedy result is never called
/// maximum and is never used as an upper bound.
fn select_indices(adjacency: &[BTreeSet<usize>]) -> Selection {
    let count = adjacency.len();
    if count > EXACT_SEARCH_ORIGIN_LIMIT {
        let mut order: Vec<usize> = (0..count).collect();
        order.sort_by(|left, right| {
            adjacency[*right]
                .len()
                .cmp(&adjacency[*left].len())
                .then_with(|| left.cmp(right))
        });
        let mut selected = Vec::new();
        for candidate in order {
            if selected
                .iter()
                .all(|chosen| !adjacency[candidate].contains(chosen))
            {
                selected.push(candidate);
            }
        }
        selected.sort_unstable();
        return Selection {
            indices: selected,
            exact: false,
            explored_nodes: count,
        };
    }

    fn search(
        candidates: &[usize],
        adjacency: &[BTreeSet<usize>],
        current: &mut Vec<usize>,
        best: &mut Vec<usize>,
        explored: &mut usize,
        exhausted: &mut bool,
    ) {
        if *explored >= EXACT_SEARCH_NODE_BUDGET {
            *exhausted = true;
            return;
        }
        *explored += 1;
        if current.len() + candidates.len() <= best.len() {
            return;
        }
        if candidates.is_empty() {
            if current.len() > best.len() {
                *best = current.clone();
            }
            return;
        }

        let pivot_position = candidates
            .iter()
            .enumerate()
            .max_by_key(|(_, vertex)| adjacency[**vertex].len())
            .map(|(position, _)| position)
            .unwrap_or(0);
        let pivot = candidates[pivot_position];
        let mut without_pivot = candidates.to_vec();
        without_pivot.remove(pivot_position);

        let include_candidates: Vec<usize> = without_pivot
            .iter()
            .copied()
            .filter(|candidate| !adjacency[pivot].contains(candidate))
            .collect();
        current.push(pivot);
        search(
            &include_candidates,
            adjacency,
            current,
            best,
            explored,
            exhausted,
        );
        current.pop();

        if !*exhausted {
            search(
                &without_pivot,
                adjacency,
                current,
                best,
                explored,
                exhausted,
            );
        }
    }

    let candidates: Vec<usize> = (0..count).collect();
    let mut current = Vec::new();
    let mut best = Vec::new();
    let mut explored = 0usize;
    let mut exhausted = false;
    search(
        &candidates,
        adjacency,
        &mut current,
        &mut best,
        &mut explored,
        &mut exhausted,
    );
    best.sort_unstable();
    Selection {
        indices: best,
        exact: !exhausted,
        explored_nodes: explored,
    }
}

fn select_independent_set(
    eligible: &[&OriginState],
    adjacency: &[BTreeSet<usize>],
) -> IndependentSetSearch {
    let selected = select_indices(adjacency);
    let mut origin_ids: Vec<String> = selected
        .indices
        .iter()
        .map(|index| eligible[*index].canonical_origin_id.clone())
        .collect();
    origin_ids.sort();
    IndependentSetSearch {
        selected_origin_ids: origin_ids,
        exact: selected.exact,
        explored_nodes: selected.explored_nodes,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::independence::{
        AssertionVerificationStatus, EvidenceAssertionReceipt, EvidenceRelation,
        IndependenceDecision, UpperBoundStatus,
    };

    fn verified_attestation(label: &str) -> DependencyAttestation {
        DependencyAttestation {
            evidence_ref: Some(format!("urn:evidence:{label}")),
            issuer_ref: Some("urn:issuer:test".into()),
            signature_ref: Some(format!("urn:signature:{label}")),
            verification_status: DependencyVerificationStatus::Verified,
            uncertainty: DependencyUncertainty::Resolved,
            validity: DependencyValidity::default(),
        }
    }

    fn base_profile(origins: &[&str]) -> EvidenceIndependenceProfile {
        let supporting: Vec<String> = origins.iter().map(|value| (*value).to_string()).collect();
        let receipts = supporting
            .iter()
            .enumerate()
            .map(|(index, origin)| EvidenceAssertionReceipt {
                assertion_id: format!("assertion-{index}"),
                asserted_origin_id: format!("asserted-{origin}"),
                evidence_ref: format!("urn:evidence:{origin}"),
                lineage_proof_ref: Some(format!("urn:lineage:{origin}")),
                verification_status: AssertionVerificationStatus::Verified,
                canonical_origin_id: Some(origin.clone()),
                relation: Some(EvidenceRelation::Supports),
            })
            .collect();

        EvidenceIndependenceProfile {
            schema_version: super::super::independence::EVIDENCE_INDEPENDENCE_PROFILE_SCHEMA_VERSION,
            claim_digest: "sha256:claim-1".into(),
            minimum_supporting_origins: supporting.len().max(1) as u32,
            verified_independent_origins_lower_bound: supporting.len() as u32,
            canonical_supporting_origin_ids: supporting,
            canonical_refuting_origin_ids: Vec::new(),
            canonical_mixed_origin_ids: Vec::new(),
            canonical_contextual_origin_ids: Vec::new(),
            canonical_unclear_origin_ids: Vec::new(),
            evidence_assertions: receipts,
            lineage_coverage: LineageCoverage::Complete,
            possible_supporting_origins_upper_bound: Some(origins.len() as u32),
            upper_bound_status: UpperBoundStatus::Verified,
            decision: IndependenceDecision::Sufficient,
            verifier_profile_ref: Some("urn:verifier:unit".into()),
            policy_profile_ref: Some("urn:policy:unit".into()),
            unverified_assertion_count: 0,
            invalid_assertion_count: 0,
            unclear_relation_assertion_count: 0,
            duplicate_assertion_count: 0,
        }
    }

    fn coverage(mode: FailureMode) -> FailureModeCoverage {
        FailureModeCoverage {
            failure_mode: mode,
            coverage: LineageCoverage::Complete,
            attestation: verified_attestation("coverage"),
        }
    }

    fn all_coverage() -> Vec<FailureModeCoverage> {
        [
            FailureMode::MeasurementValue,
            FailureMode::Calibration,
            FailureMode::Transformation,
            FailureMode::CommonCause,
            FailureMode::Timebase,
            FailureMode::Integrity,
            FailureMode::Availability,
            FailureMode::Custody,
        ]
        .into_iter()
        .map(coverage)
        .collect()
    }

    fn node(id: &str, kind: DependencyNodeKind) -> DependencyNode {
        DependencyNode {
            node_id: id.into(),
            kind,
        }
    }

    fn edge(
        id: &str,
        from: &str,
        to: &str,
        relation: DependencyRelation,
        modes: &[FailureMode],
    ) -> DependencyEdge {
        DependencyEdge {
            edge_id: id.into(),
            from_node_id: from.into(),
            to_node_id: to.into(),
            relation,
            failure_modes: modes.iter().copied().collect(),
            attestation: verified_attestation(id),
        }
    }

    fn graph(
        origins: &[&str],
        edges: Vec<DependencyEdge>,
    ) -> TypedDependencyGraph {
        let mut nodes: Vec<DependencyNode> = origins
            .iter()
            .map(|origin| node(origin, DependencyNodeKind::EvidenceOrigin))
            .collect();
        for edge in &edges {
            for id in [&edge.from_node_id, &edge.to_node_id] {
                if !nodes.iter().any(|item| item.node_id == *id) {
                    nodes.push(node(id, DependencyNodeKind::Instrument));
                }
            }
        }
        let origin_records = origins
            .iter()
            .map(|origin| OriginDependencyRecord {
                canonical_origin_id: (*origin).into(),
                evidence_node_id: (*origin).into(),
                coverage_by_mode: all_coverage(),
            })
            .collect();

        TypedDependencyGraph {
            schema_version: TYPED_DEPENDENCY_SCHEMA_VERSION,
            claim_digest: "sha256:claim-1".into(),
            graph_ref: "urn:graph:unit".into(),
            verifier_profile_ref: "urn:verifier:unit".into(),
            evaluated_at: 100,
            nodes,
            edges,
            origins: origin_records,
        }
    }

    fn policy(modes: &[FailureMode], minimum: usize) -> TypedDependencyPolicy {
        TypedDependencyPolicy {
            schema_version: TYPED_DEPENDENCY_SCHEMA_VERSION,
            claim_profile_id: "urn:claim-profile:temperature".into(),
            claim_class: "static_scalar_measurement".into(),
            required_failure_modes: modes.iter().copied().collect(),
            minimum_independent_origins: minimum,
            evaluation_time: 100,
            policy_attestation: verified_attestation("claim-policy"),
        }
    }

    #[test]
    fn rust_sdk_enforces_every_relation_implied_minimum_failure_mode() {
        let cases = [
            (DependencyRelation::MeasuredBy, FailureMode::MeasurementValue),
            (DependencyRelation::CollectedBy, FailureMode::MeasurementValue),
            (DependencyRelation::DerivedFrom, FailureMode::MeasurementValue),
            (DependencyRelation::CopiedFrom, FailureMode::MeasurementValue),
            (DependencyRelation::SharesUpstreamSource, FailureMode::MeasurementValue),
            (DependencyRelation::ReplayedFrom, FailureMode::MeasurementValue),
            (DependencyRelation::OperatedBy, FailureMode::MeasurementValue),
            (DependencyRelation::CalibratedWith, FailureMode::Calibration),
            (DependencyRelation::TransformedBy, FailureMode::Transformation),
            (DependencyRelation::TrainedOn, FailureMode::Transformation),
            (DependencyRelation::PoweredBy, FailureMode::CommonCause),
            (DependencyRelation::ObservedUnder, FailureMode::CommonCause),
            (DependencyRelation::ClockedBy, FailureMode::Timebase),
            (DependencyRelation::TransportedBy, FailureMode::Availability),
            (DependencyRelation::StoredBy, FailureMode::Custody),
            (DependencyRelation::AuthenticatedBy, FailureMode::Integrity),
        ];

        for (index, (relation, required_mode)) in cases.into_iter().enumerate() {
            let wrong_mode = if required_mode == FailureMode::Availability {
                FailureMode::MeasurementValue
            } else {
                FailureMode::Availability
            };
            let graph = graph(
                &["origin-a"],
                vec![edge(
                    &format!("edge-{index}"),
                    "origin-a",
                    "dependency-a",
                    relation,
                    &[wrong_mode],
                )],
            );
            let result = assess_typed_dependencies(
                &base_profile(&["origin-a"]),
                &graph,
                &policy(&[FailureMode::MeasurementValue], 1),
            );
            assert_eq!(
                result,
                Err(TypedDependencyError::RelationMissingRequiredFailureMode),
                "relation {relation:?} accepted without its implied {required_mode:?} mode"
            );
        }
    }

    #[test]
    fn shared_gateway_does_not_merge_measurements_when_only_value_is_required() {
        let edges = vec![
            edge("a-sensor", "a", "sensor-a", DependencyRelation::MeasuredBy,
                &[FailureMode::MeasurementValue, FailureMode::Availability]),
            edge("b-sensor", "b", "sensor-b", DependencyRelation::MeasuredBy,
                &[FailureMode::MeasurementValue, FailureMode::Availability]),
            edge("a-gateway", "sensor-a", "gateway", DependencyRelation::TransportedBy,
                &[FailureMode::Availability]),
            edge("b-gateway", "sensor-b", "gateway", DependencyRelation::TransportedBy,
                &[FailureMode::Availability]),
        ];
        let result = assess_typed_dependencies(
            &base_profile(&["a", "b"]),
            &graph(&["a", "b"], edges),
            &policy(&[FailureMode::MeasurementValue], 2),
        ).unwrap();
        assert_eq!(result.decision, TypedDependencyDecision::Sufficient);
        assert_eq!(result.independent_origin_count_lower_bound, 2);
    }

    #[test]
    fn shared_gateway_merges_origins_when_availability_is_required() {
        let edges = vec![
            edge("a-sensor", "a", "sensor-a", DependencyRelation::MeasuredBy,
                &[FailureMode::MeasurementValue, FailureMode::Availability]),
            edge("b-sensor", "b", "sensor-b", DependencyRelation::MeasuredBy,
                &[FailureMode::MeasurementValue, FailureMode::Availability]),
            edge("a-gateway", "sensor-a", "gateway", DependencyRelation::TransportedBy,
                &[FailureMode::Availability]),
            edge("b-gateway", "sensor-b", "gateway", DependencyRelation::TransportedBy,
                &[FailureMode::Availability]),
        ];
        let result = assess_typed_dependencies(
            &base_profile(&["a", "b"]),
            &graph(&["a", "b"], edges),
            &policy(&[FailureMode::MeasurementValue, FailureMode::Availability], 2),
        ).unwrap();
        assert_eq!(result.decision, TypedDependencyDecision::Insufficient);
        assert_eq!(result.independent_origin_count_lower_bound, 1);
        assert_eq!(result.shared_dependencies.len(), 1);
    }

    #[test]
    fn independently_replicated_under_shared_protocol_is_not_a_dependency() {
        let mut protocol_edge_a = edge(
            "a-independent-protocol",
            "a",
            "protocol",
            DependencyRelation::IndependentlyReplicatedUnder,
            &[],
        );
        protocol_edge_a.attestation = verified_attestation("a-independent-protocol");
        let mut protocol_edge_b = edge(
            "b-independent-protocol",
            "b",
            "protocol",
            DependencyRelation::IndependentlyReplicatedUnder,
            &[],
        );
        protocol_edge_b.attestation = verified_attestation("b-independent-protocol");
        let graph = graph(&["a", "b"], vec![protocol_edge_a, protocol_edge_b]);
        let result = assess_typed_dependencies(
            &base_profile(&["a", "b"]),
            &graph,
            &policy(&[FailureMode::MeasurementValue], 2),
        ).unwrap();
        assert_eq!(result.independent_origin_count_lower_bound, 2);
        assert_eq!(result.decision, TypedDependencyDecision::Sufficient);
    }

    #[test]
    fn graph_cannot_introduce_non_supporting_origins() {
        let mut graph = graph(&["a"], Vec::new());
        let mut extra = graph.origins[0].clone();
        extra.canonical_origin_id = "not-in-oirb-support".into();
        graph.origins.push(extra);
        assert_eq!(
            assess_typed_dependencies(
                &base_profile(&["a"]),
                &graph,
                &policy(&[FailureMode::MeasurementValue], 1),
            ),
            Err(TypedDependencyError::UnexpectedOriginRecord)
        );
    }

    #[test]
    fn shared_calibration_merges_origins_for_calibration_claims() {
        let edges = vec![
            edge("a-cal", "a", "cal", DependencyRelation::CalibratedWith,
                &[FailureMode::Calibration]),
            edge("b-cal", "b", "cal", DependencyRelation::CalibratedWith,
                &[FailureMode::Calibration]),
        ];
        let result = assess_typed_dependencies(
            &base_profile(&["a", "b"]),
            &graph(&["a", "b"], edges),
            &policy(&[FailureMode::Calibration], 2),
        ).unwrap();
        assert_eq!(result.independent_origin_count_lower_bound, 1);
        assert_eq!(result.decision, TypedDependencyDecision::Insufficient);
    }

    #[test]
    fn nontransitive_conflicts_do_not_collapse_a_and_c() {
        let edges = vec![
            edge("a-x", "a", "x", DependencyRelation::DerivedFrom,
                &[FailureMode::MeasurementValue]),
            edge("b-x", "b", "x", DependencyRelation::DerivedFrom,
                &[FailureMode::MeasurementValue]),
            edge("b-y", "b", "y", DependencyRelation::DerivedFrom,
                &[FailureMode::MeasurementValue]),
            edge("c-y", "c", "y", DependencyRelation::DerivedFrom,
                &[FailureMode::MeasurementValue]),
        ];
        let result = assess_typed_dependencies(
            &base_profile(&["a", "b", "c"]),
            &graph(&["a", "b", "c"], edges),
            &policy(&[FailureMode::MeasurementValue], 2),
        ).unwrap();
        assert_eq!(result.independent_origin_count_lower_bound, 2);
        assert!(result.independent_set.selected_origin_ids.contains(&"a".to_string()));
        assert!(result.independent_set.selected_origin_ids.contains(&"c".to_string()));
    }

    #[test]
    fn missing_origin_record_is_unknown_not_independent() {
        let base = base_profile(&["a", "b"]);
        let graph = graph(&["a"], Vec::new());
        let result = assess_typed_dependencies(
            &base,
            &graph,
            &policy(&[FailureMode::MeasurementValue], 2),
        ).unwrap();
        assert_eq!(result.independent_origin_count_lower_bound, 1);
        assert_eq!(result.possible_independent_origin_count_upper_bound, Some(2));
        assert_eq!(result.decision, TypedDependencyDecision::Indeterminate);
        assert_eq!(result.unresolved_origin_ids, vec!["b"]);
    }

    #[test]
    fn unverified_coverage_defers_instead_of_counting_independence() {
        let mut graph = graph(&["a", "b"], Vec::new());
        let row = graph.origins[0].coverage_by_mode
            .iter_mut()
            .find(|row| row.failure_mode == FailureMode::MeasurementValue)
            .unwrap();
        row.attestation.verification_status = DependencyVerificationStatus::Unverified;
        let result = assess_typed_dependencies(
            &base_profile(&["a", "b"]),
            &graph,
            &policy(&[FailureMode::MeasurementValue], 2),
        ).unwrap();
        assert_eq!(result.decision, TypedDependencyDecision::Indeterminate);
        assert_eq!(result.unresolved_origin_ids, vec!["a"]);
    }

    #[test]
    fn invalid_attestation_rejects() {
        let mut graph = graph(&["a", "b"], vec![
            edge("a-sensor", "a", "sensor", DependencyRelation::MeasuredBy,
                &[FailureMode::MeasurementValue]),
        ]);
        graph.edges[0].attestation.verification_status = DependencyVerificationStatus::Invalid;
        assert_eq!(
            assess_typed_dependencies(
                &base_profile(&["a", "b"]),
                &graph,
                &policy(&[FailureMode::MeasurementValue], 2),
            ),
            Err(TypedDependencyError::InvalidAttestation)
        );
    }

    #[test]
    fn expired_edge_is_unknown_not_independent() {
        let mut graph = graph(&["a", "b"], vec![
            edge("a-sensor", "a", "sensor", DependencyRelation::MeasuredBy,
                &[FailureMode::MeasurementValue]),
        ]);
        graph.edges[0].attestation.validity.valid_until = Some(99);
        graph.origins[0].coverage_by_mode
            .iter_mut()
            .find(|row| row.failure_mode == FailureMode::MeasurementValue)
            .unwrap()
            .coverage = LineageCoverage::Partial;
        let result = assess_typed_dependencies(
            &base_profile(&["a", "b"]),
            &graph,
            &policy(&[FailureMode::MeasurementValue], 2),
        ).unwrap();
        assert_eq!(result.decision, TypedDependencyDecision::Indeterminate);
        assert!(result.unresolved_origin_ids.contains(&"a".to_string()));
    }

    #[test]
    fn duplicate_coverage_record_is_rejected() {
        let mut graph = graph(&["a"], Vec::new());
        graph.origins[0].coverage_by_mode.push(coverage(FailureMode::MeasurementValue));
        assert_eq!(
            assess_typed_dependencies(
                &base_profile(&["a"]),
                &graph,
                &policy(&[FailureMode::MeasurementValue], 1),
            ),
            Err(TypedDependencyError::DuplicateCoverageRecord)
        );
    }

    #[test]
    fn verified_coverage_requires_verification_references() {
        let mut graph = graph(&["a"], Vec::new());
        let row = graph.origins[0].coverage_by_mode
            .iter_mut()
            .find(|row| row.failure_mode == FailureMode::MeasurementValue)
            .unwrap();
        row.attestation.signature_ref = None;
        assert_eq!(
            assess_typed_dependencies(
                &base_profile(&["a"]),
                &graph,
                &policy(&[FailureMode::MeasurementValue], 1),
            ),
            Err(TypedDependencyError::VerifiedAttestationMissingReferences)
        );
    }

    #[test]
    fn typed_policy_cannot_weaken_oirb_minimum() {
        let graph = graph(&["a", "b"], Vec::new());
        let mut policy = policy(&[FailureMode::MeasurementValue], 1);
        assert_eq!(
            assess_typed_dependencies(
                &base_profile(&["a", "b"]),
                &graph,
                &policy,
            ),
            Err(TypedDependencyError::PolicyThresholdBelowOIRB)
        );
    }

    #[test]
    fn typed_graph_must_use_oirb_verifier_profile() {
        let mut graph = graph(&["a"], Vec::new());
        graph.verifier_profile_ref = "urn:verifier:other".into();
        assert_eq!(
            assess_typed_dependencies(
                &base_profile(&["a"]),
                &graph,
                &policy(&[FailureMode::MeasurementValue], 1),
            ),
            Err(TypedDependencyError::VerifierProfileMismatch)
        );
    }

    #[test]
    fn unverified_claim_policy_is_rejected() {
        let graph = graph(&["a"], Vec::new());
        let mut policy = policy(&[FailureMode::MeasurementValue], 1);
        policy.policy_attestation.verification_status = DependencyVerificationStatus::Unverified;
        assert_eq!(
            assess_typed_dependencies(&base_profile(&["a"]), &graph, &policy),
            Err(TypedDependencyError::UnverifiedPolicy)
        );
    }

    #[test]
    fn claim_digest_and_evaluation_time_are_bound() {
        let mut graph = graph(&["a"], Vec::new());
        graph.claim_digest = "sha256:other".into();
        assert_eq!(
            assess_typed_dependencies(
                &base_profile(&["a"]),
                &graph,
                &policy(&[FailureMode::MeasurementValue], 1),
            ),
            Err(TypedDependencyError::ClaimDigestMismatch)
        );
    }

    #[test]
    fn cycles_are_rejected() {
        let edges = vec![
            edge("a-b", "a", "b", DependencyRelation::DerivedFrom,
                &[FailureMode::MeasurementValue]),
            edge("b-a", "b", "a", DependencyRelation::DerivedFrom,
                &[FailureMode::MeasurementValue]),
        ];
        let graph = graph(&["a", "b"], edges);
        assert_eq!(
            assess_typed_dependencies(
                &base_profile(&["a", "b"]),
                &graph,
                &policy(&[FailureMode::MeasurementValue], 1),
            ),
            Err(TypedDependencyError::DependencyCycle)
        );
    }

    #[test]
    fn exact_visible_graph_does_not_shrink_wider_authenticated_upper_bound() {
        let mut base = base_profile(&["a", "b"]);
        base.possible_supporting_origins_upper_bound = Some(3);
        let graph = graph(&["a", "b"], Vec::new());
        let result = assess_typed_dependencies(
            &base,
            &graph,
            &policy(&[FailureMode::MeasurementValue], 3),
        ).unwrap();
        assert_eq!(result.independent_origin_count_lower_bound, 2);
        assert_eq!(result.possible_independent_origin_count_upper_bound, Some(3));
        assert_eq!(result.decision, TypedDependencyDecision::Indeterminate);
    }

    #[test]
    fn no_authenticated_upper_bound_stays_unbounded() {
        let mut base = base_profile(&["a", "b"]);
        base.upper_bound_status = UpperBoundStatus::Unverified;
        base.possible_supporting_origins_upper_bound = None;
        let graph = graph(&["a", "b"], Vec::new());
        let result = assess_typed_dependencies(
            &base,
            &graph,
            &policy(&[FailureMode::MeasurementValue], 3),
        ).unwrap();
        assert_eq!(result.independent_origin_count_lower_bound, 2);
        assert_eq!(result.possible_independent_origin_count_upper_bound, None);
        assert_eq!(result.decision, TypedDependencyDecision::Indeterminate);
    }

    #[test]
    fn input_order_does_not_change_assessment() {
        let edges = vec![
            edge("a-sensor", "a", "sensor-a", DependencyRelation::MeasuredBy,
                &[FailureMode::MeasurementValue]),
            edge("b-sensor", "b", "sensor-b", DependencyRelation::MeasuredBy,
                &[FailureMode::MeasurementValue]),
            edge("a-cal", "sensor-a", "cal", DependencyRelation::CalibratedWith,
                &[FailureMode::Calibration]),
            edge("b-cal", "sensor-b", "cal", DependencyRelation::CalibratedWith,
                &[FailureMode::Calibration]),
        ];
        let mut reverse_edges = edges.clone();
        reverse_edges.reverse();
        let base_a = base_profile(&["a", "b"]);
        let graph_a = graph(&["a", "b"], edges);
        let base_b = base_profile(&["b", "a"]);
        let graph_b = graph(&["b", "a"], reverse_edges);
        let policy = policy(
            &[FailureMode::MeasurementValue, FailureMode::Calibration],
            2,
        );
        let result_a = assess_typed_dependencies(&base_a, &graph_a, &policy).unwrap();
        let result_b = assess_typed_dependencies(&base_b, &graph_b, &policy).unwrap();
        assert_eq!(result_a, result_b);
    }

    #[test]
    fn duplicate_evidence_roots_are_rejected() {
        let mut graph = graph(&["a", "b"], Vec::new());
        graph.origins[1].evidence_node_id = "a".into();
        assert_eq!(
            assess_typed_dependencies(
                &base_profile(&["a", "b"]),
                &graph,
                &policy(&[FailureMode::MeasurementValue], 2),
            ),
            Err(TypedDependencyError::DuplicateEvidenceRoot)
        );
    }

    #[test]
    fn malformed_base_oirb_profile_is_rejected() {
        let mut base = base_profile(&["a"]);
        base.verified_independent_origins_lower_bound = 0;
        assert_eq!(
            assess_typed_dependencies(
                &base,
                &graph(&["a"], Vec::new()),
                &policy(&[FailureMode::MeasurementValue], 1),
            ),
            Err(TypedDependencyError::InvalidBaseProfile)
        );
    }

    #[test]
    fn large_graph_returns_a_valid_non_exact_lower_bound() {
        let names: Vec<String> = (0..25).map(|index| format!("origin-{index:02}")).collect();
        let origin_refs: Vec<&str> = names.iter().map(String::as_str).collect();
        let base = base_profile(&origin_refs);
        let graph = graph(&origin_refs, Vec::new());
        let result = assess_typed_dependencies(
            &base,
            &graph,
            &policy(&[FailureMode::MeasurementValue], 25),
        ).unwrap();
        assert_eq!(result.independent_origin_count_lower_bound, 25);
        assert_eq!(result.possible_independent_origin_count_upper_bound, Some(25));
        assert!(!result.independent_set.exact);
        assert_eq!(result.independent_set.selected_origin_ids.len(), 25);
        assert_eq!(result.decision, TypedDependencyDecision::Sufficient);
    }

    #[test]
    fn complete_independent_origins_qualify() {
        let graph = graph(&["a", "b", "c"], Vec::new());
        let result = assess_typed_dependencies(
            &base_profile(&["a", "b", "c"]),
            &graph,
            &policy(&[FailureMode::MeasurementValue, FailureMode::Calibration], 3),
        ).unwrap();
        assert_eq!(result.independent_origin_count_lower_bound, 3);
        assert_eq!(result.possible_independent_origin_count_upper_bound, Some(3));
        assert_eq!(result.decision, TypedDependencyDecision::Sufficient);
    }
}
