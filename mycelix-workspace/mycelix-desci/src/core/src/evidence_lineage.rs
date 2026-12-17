//! Versioned, claim-scoped evidence-lineage declarations.
//!
//! This module is an additive projection over the existing signed scientific
//! event stream. It does not create a second evidence store, trust root,
//! provenance authority, or statistical fusion engine.
//!
//! A signed lineage snapshot means only that its issuer signed the declared
//! graph. It does not prove that the graph is physically complete or true.
//! Consequently this first profile can return DECLARED_SHARED,
//! NO_DECLARED_COMMON_PATH (issuer-asserted completeness only), or UNKNOWN.
//! It deliberately cannot return INDEPENDENT or qualified-disjoint status.

use crate::{Error, Result};
use crate::scientific_events::{
    ActorId, ArtifactId, ClaimId, ClaimProjection, SignedScientificEvent,
    ScientificEventPayload,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, HashSet};
use uuid::Uuid;

macro_rules! lineage_uuid_id {
    ($name:ident) => {
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
        #[serde(transparent)]
        pub struct $name(pub Uuid);

        impl $name {
            pub fn new() -> Self {
                Self(Uuid::new_v4())
            }
        }

        impl Default for $name {
            fn default() -> Self {
                Self::new()
            }
        }
    };
}

lineage_uuid_id!(LineageSnapshotId);
lineage_uuid_id!(LineageNodeId);
lineage_uuid_id!(LineageEdgeId);

fn validate_identifier(value: &str, label: &str) -> Result<()> {
    let trimmed = value.trim();
    if trimmed.is_empty() || trimmed != value {
        return Err(Error::Validation(format!("{label} must be non-empty and canonical")));
    }
    if value.len() > 512 || value.chars().any(char::is_control) {
        return Err(Error::Validation(format!("{label} is invalid or exceeds 512 bytes")));
    }
    Ok(())
}

fn ensure_sorted_unique<T: Ord>(values: &[T], label: &str) -> Result<()> {
    if values.windows(2).any(|pair| pair[0] >= pair[1]) {
        return Err(Error::Validation(format!(
            "{label} must be strictly sorted and duplicate-free"
        )));
    }
    Ok(())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LineageNodeKindV1 {
    Observer,
    Instrument,
    CalibrationArtifact,
    ReferenceStandard,
    CollectionSession,
    Environment,
    Operator,
    Organization,
    RawDataset,
    PreprocessingPipeline,
    SoftwareBuild,
    Configuration,
    Model,
    Checkpoint,
    TrainingCorpus,
    Transformation,
    EvidenceArtifact,
    Claim,
    TimeSource,
    PowerSupply,
    NetworkGateway,
}

impl LineageNodeKindV1 {
    pub(crate) fn code(self) -> u8 {
        match self {
            Self::Observer => 1,
            Self::Instrument => 2,
            Self::CalibrationArtifact => 3,
            Self::ReferenceStandard => 4,
            Self::CollectionSession => 5,
            Self::Environment => 6,
            Self::Operator => 7,
            Self::Organization => 8,
            Self::RawDataset => 9,
            Self::PreprocessingPipeline => 10,
            Self::SoftwareBuild => 11,
            Self::Configuration => 12,
            Self::Model => 13,
            Self::Checkpoint => 14,
            Self::TrainingCorpus => 15,
            Self::Transformation => 16,
            Self::EvidenceArtifact => 17,
            Self::Claim => 18,
            Self::TimeSource => 19,
            Self::PowerSupply => 20,
            Self::NetworkGateway => 21,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LineageRelationV1 {
    MeasuredBy,
    CalibratedWith,
    CollectedBy,
    DerivedFrom,
    CopiedFrom,
    TransformedBy,
    TrainedOn,
    SharesUpstreamSource,
    ReplayedFrom,
}

impl LineageRelationV1 {
    pub(crate) fn code(self) -> u8 {
        match self {
            Self::MeasuredBy => 1,
            Self::CalibratedWith => 2,
            Self::CollectedBy => 3,
            Self::DerivedFrom => 4,
            Self::CopiedFrom => 5,
            Self::TransformedBy => 6,
            Self::TrainedOn => 7,
            Self::SharesUpstreamSource => 8,
            Self::ReplayedFrom => 9,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LineageFailureModeV1 {
    MeasurementBias,
    CalibrationBias,
    Collection,
    Environment,
    Timebase,
    Processing,
    ModelTraining,
    Integrity,
    Availability,
    Custody,
    Duplication,
}

impl LineageFailureModeV1 {
    pub(crate) fn code(self) -> u8 {
        match self {
            Self::MeasurementBias => 1,
            Self::CalibrationBias => 2,
            Self::Collection => 3,
            Self::Environment => 4,
            Self::Timebase => 5,
            Self::Processing => 6,
            Self::ModelTraining => 7,
            Self::Integrity => 8,
            Self::Availability => 9,
            Self::Custody => 10,
            Self::Duplication => 11,
        }
    }
}

/// One typed node in a claim-scoped dependency graph.
///
/// EvidenceArtifact nodes bind to an artifact already attached to the claim.
/// Other node kinds use opaque owner-native references; they must not copy or
/// redefine the semantics owned by Position, Identity, Time, Calibration, etc.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LineageNodeV1 {
    pub id: LineageNodeId,
    pub kind: LineageNodeKindV1,
    pub owner_ref: Option<String>,
    pub artifact_id: Option<ArtifactId>,
    /// Existing claim artifacts supporting this declaration, if available.
    pub supporting_evidence_ids: Vec<ArtifactId>,
}

impl LineageNodeV1 {
    pub fn validate(&self) -> Result<()> {
        match (self.kind, self.owner_ref.as_deref(), self.artifact_id) {
            (LineageNodeKindV1::EvidenceArtifact, None, Some(_)) => {}
            (LineageNodeKindV1::EvidenceArtifact, _, _) => {
                return Err(Error::Validation(
                    "evidence-artifact nodes require artifact_id and no owner_ref".to_string(),
                ));
            }
            (_, Some(owner_ref), None) => validate_identifier(owner_ref, "lineage owner reference")?,
            _ => {
                return Err(Error::Validation(
                    "non-artifact lineage nodes require owner_ref and no artifact_id".to_string(),
                ));
            }
        }
        ensure_sorted_unique(&self.supporting_evidence_ids, "node supporting evidence IDs")
    }
}

/// An edge points from a dependent object to one of its upstream dependencies.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LineageEdgeV1 {
    pub id: LineageEdgeId,
    pub dependent_node: LineageNodeId,
    pub dependency_node: LineageNodeId,
    pub relation: LineageRelationV1,
    /// The failure dimensions to which this particular relationship is relevant.
    /// These are structural labels, never numerical covariance coefficients.
    pub failure_modes: Vec<LineageFailureModeV1>,
    pub supporting_evidence_ids: Vec<ArtifactId>,
}

impl LineageEdgeV1 {
    pub fn validate(&self) -> Result<()> {
        if self.dependent_node == self.dependency_node {
            return Err(Error::Validation("lineage edge cannot reference itself".to_string()));
        }
        if self.failure_modes.is_empty() {
            return Err(Error::Validation(
                "lineage edge must declare at least one failure mode".to_string(),
            ));
        }
        ensure_sorted_unique(&self.failure_modes, "edge failure modes")?;
        ensure_sorted_unique(&self.supporting_evidence_ids, "edge supporting evidence IDs")
    }
}

/// Signed snapshot carried by the existing DeSci claim event stream.
///
/// inventory_declared_complete_for is an issuer assertion, not a verified
/// completeness certificate. It can support an explanatory
/// NO_DECLARED_COMMON_PATH result only; it can never establish independence.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LineageSnapshotV1 {
    pub id: LineageSnapshotId,
    pub profile_id: String,
    pub profile_version: String,
    pub required_failure_modes: Vec<LineageFailureModeV1>,
    pub inventory_declared_complete_for: Vec<LineageFailureModeV1>,
    pub observation_artifact_ids: Vec<ArtifactId>,
    pub nodes: Vec<LineageNodeV1>,
    pub edges: Vec<LineageEdgeV1>,
}

impl LineageSnapshotV1 {
    pub fn validate(&self) -> Result<()> {
        validate_identifier(&self.profile_id, "lineage profile ID")?;
        validate_identifier(&self.profile_version, "lineage profile version")?;
        if self.required_failure_modes.is_empty() {
            return Err(Error::Validation(
                "lineage profile must require at least one failure mode".to_string(),
            ));
        }
        ensure_sorted_unique(&self.required_failure_modes, "required failure modes")?;
        ensure_sorted_unique(
            &self.inventory_declared_complete_for,
            "declared-complete failure modes",
        )?;
        if self
            .inventory_declared_complete_for
            .iter()
            .any(|mode| !self.required_failure_modes.contains(mode))
        {
            return Err(Error::Validation(
                "declared-complete modes must be a subset of required profile modes".to_string(),
            ));
        }
        if self.observation_artifact_ids.is_empty() {
            return Err(Error::Validation(
                "lineage snapshot must cover at least one observation artifact".to_string(),
            ));
        }
        ensure_sorted_unique(&self.observation_artifact_ids, "observation artifact IDs")?;
        if self.nodes.is_empty() {
            return Err(Error::Validation("lineage snapshot must contain nodes".to_string()));
        }

        let mut node_ids = BTreeSet::new();
        let mut artifact_nodes = BTreeMap::new();
        let mut typed_owner_refs = BTreeSet::new();
        for node in &self.nodes {
            node.validate()?;
            if !node_ids.insert(node.id) {
                return Err(Error::Validation("duplicate lineage node ID".to_string()));
            }
            if let Some(owner_ref) = &node.owner_ref {
                if !typed_owner_refs.insert((node.kind, owner_ref.clone())) {
                    return Err(Error::Validation(
                        "a typed owner reference may map to only one node ID per snapshot"
                            .to_string(),
                    ));
                }
            }
            if let Some(artifact_id) = node.artifact_id {
                if artifact_nodes.insert(artifact_id, node.id).is_some() {
                    return Err(Error::Validation(
                        "an artifact may map to only one evidence node per snapshot".to_string(),
                    ));
                }
            }
        }
        let sorted_node_ids: Vec<_> = self.nodes.iter().map(|node| node.id).collect();
        ensure_sorted_unique(&sorted_node_ids, "lineage nodes")?;
        if self
            .observation_artifact_ids
            .iter()
            .any(|artifact_id| !artifact_nodes.contains_key(artifact_id))
        {
            return Err(Error::Validation(
                "every observation artifact must have an evidence-artifact node".to_string(),
            ));
        }

        let edge_ids: Vec<_> = self.edges.iter().map(|edge| edge.id).collect();
        ensure_sorted_unique(&edge_ids, "lineage edges")?;
        for edge in &self.edges {
            edge.validate()?;
            if !node_ids.contains(&edge.dependent_node) || !node_ids.contains(&edge.dependency_node) {
                return Err(Error::Validation(
                    "lineage edge references a node outside this snapshot".to_string(),
                ));
            }
        }
        Ok(())
    }

    pub(crate) fn encode_canonical(&self, encoder: &mut impl LineageCanonicalEncoder) -> Result<()> {
        encoder.uuid(self.id.0);
        encoder.string(&self.profile_id)?;
        encoder.string(&self.profile_version)?;
        encoder.failure_modes(&self.required_failure_modes)?;
        encoder.failure_modes(&self.inventory_declared_complete_for)?;
        encoder.artifact_ids(&self.observation_artifact_ids)?;
        encoder.u32_len(self.nodes.len())?;
        for node in &self.nodes {
            encoder.uuid(node.id.0);
            encoder.u8(node.kind.code());
            encoder.option_string(node.owner_ref.as_deref())?;
            encoder.option_artifact_id(node.artifact_id);
            encoder.artifact_ids(&node.supporting_evidence_ids)?;
        }
        encoder.u32_len(self.edges.len())?;
        for edge in &self.edges {
            encoder.uuid(edge.id.0);
            encoder.uuid(edge.dependent_node.0);
            encoder.uuid(edge.dependency_node.0);
            encoder.u8(edge.relation.code());
            encoder.failure_modes(&edge.failure_modes)?;
            encoder.artifact_ids(&edge.supporting_evidence_ids)?;
        }
        Ok(())
    }
}

/// Minimal encoder interface implemented by the existing canonical event codec.
pub(crate) trait LineageCanonicalEncoder {
    fn uuid(&mut self, value: Uuid);
    fn string(&mut self, value: &str) -> Result<()>;
    fn u8(&mut self, value: u8);
    fn u32_len(&mut self, len: usize) -> Result<()>;
    fn option_string(&mut self, value: Option<&str>) -> Result<()>;
    fn option_artifact_id(&mut self, value: Option<ArtifactId>);
    fn artifact_ids(&mut self, values: &[ArtifactId]) -> Result<()>;
    fn failure_modes(&mut self, values: &[LineageFailureModeV1]) -> Result<()>;
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RecordedLineageSnapshot {
    pub claim_id: ClaimId,
    pub snapshot: LineageSnapshotV1,
    pub issuer: ActorId,
    pub event_sequence: u64,
}

/// Rebuildable query view over the same signed DeSci event stream.
/// It intentionally preserves the issuer-asserted status of every edge.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LineageProjection {
    pub claim_id: ClaimId,
    pub snapshots: Vec<RecordedLineageSnapshot>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SharedDependency {
    pub node_id: LineageNodeId,
    pub node_kind: LineageNodeKindV1,
    /// Failure modes declared along the left observation's path.
    pub left_failure_modes: Vec<LineageFailureModeV1>,
    /// Failure modes declared along the right observation's path.
    pub right_failure_modes: Vec<LineageFailureModeV1>,
    /// Exact failure-mode overlap. Empty means the shared node's impact
    /// classification differs between paths and requires review.
    pub overlapping_failure_modes: Vec<LineageFailureModeV1>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "disposition", rename_all = "snake_case")]
pub enum LineageDisposition {
    SameEvidence {
        artifact_id: ArtifactId,
    },
    DeclaredShared {
        profile_id: String,
        profile_version: String,
        shared_dependencies: Vec<SharedDependency>,
    },
    NoDeclaredCommonPath {
        profile_id: String,
        profile_version: String,
        inventory_basis: String,
    },
    Unknown {
        reason: LineageUnknownReason,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LineageUnknownReason {
    SnapshotNotFound,
    ArtifactNotCovered,
    InventoryIncomplete,
}

impl LineageProjection {
    /// Rebuilds a claim-scoped lineage projection from the canonical signed
    /// event stream. The regular ClaimProjection is still rebuilt first, so
    /// existing event/signature/hash-chain invariants remain authoritative.
    pub fn rebuild(events: &[SignedScientificEvent]) -> Result<Self> {
        let claim_projection = ClaimProjection::rebuild(events)?;
        let claim_id = claim_projection.claim.id;
        let mut attached_artifacts = HashSet::new();
        let mut snapshots = Vec::new();
        let mut snapshot_ids = HashSet::new();

        for (sequence, event) in events.iter().enumerate() {
            match &event.envelope.payload {
                ScientificEventPayload::EvidenceAttached { artifact, .. } => {
                    attached_artifacts.insert(artifact.id);
                }
                ScientificEventPayload::LineageSnapshotRecorded {
                    claim_id: payload_claim_id,
                    snapshot,
                } => {
                    if *payload_claim_id != claim_id {
                        return Err(Error::Validation(
                            "lineage snapshot belongs to a different claim".to_string(),
                        ));
                    }
                    snapshot.validate()?;
                    if !snapshot_ids.insert(snapshot.id) {
                        return Err(Error::Validation("duplicate lineage snapshot ID".to_string()));
                    }
                    let mut required_artifacts = BTreeSet::new();
                    required_artifacts.extend(snapshot.observation_artifact_ids.iter().copied());
                    for node in &snapshot.nodes {
                        if let Some(artifact_id) = node.artifact_id {
                            required_artifacts.insert(artifact_id);
                        }
                        required_artifacts.extend(node.supporting_evidence_ids.iter().copied());
                    }
                    for edge in &snapshot.edges {
                        required_artifacts.extend(edge.supporting_evidence_ids.iter().copied());
                    }
                    if required_artifacts
                        .iter()
                        .any(|artifact_id| !attached_artifacts.contains(artifact_id))
                    {
                        return Err(Error::Validation(
                            "lineage snapshot references evidence not attached before the snapshot event"
                                .to_string(),
                        ));
                    }
                    snapshots.push(RecordedLineageSnapshot {
                        claim_id,
                        snapshot: snapshot.clone(),
                        issuer: event.envelope.actor.clone(),
                        event_sequence: sequence as u64,
                    });
                }
                _ => {}
            }
        }

        Ok(Self { claim_id, snapshots })
    }

    pub fn snapshot(&self, id: LineageSnapshotId) -> Option<&RecordedLineageSnapshot> {
        self.snapshots.iter().find(|record| record.snapshot.id == id)
    }

    /// Compares two observations under one declared claim profile.
    ///
    /// DECLARED_SHARED is a conservative warning based on signed issuer
    /// declarations. NO_DECLARED_COMMON_PATH is only a statement about the
    /// issuer-declared inventory. Neither result is physical truth or proof
    /// of statistical independence. UNKNOWN is the default when scope or
    /// inventory completeness is missing.
    pub fn compare(
        &self,
        snapshot_id: LineageSnapshotId,
        left: ArtifactId,
        right: ArtifactId,
    ) -> LineageDisposition {
        let record = match self.snapshot(snapshot_id) {
            Some(record) => record,
            None => {
                return LineageDisposition::Unknown {
                    reason: LineageUnknownReason::SnapshotNotFound,
                };
            }
        };
        let snapshot = &record.snapshot;
        if !snapshot.observation_artifact_ids.contains(&left)
            || !snapshot.observation_artifact_ids.contains(&right)
        {
            return LineageDisposition::Unknown {
                reason: LineageUnknownReason::ArtifactNotCovered,
            };
        }
        if left == right {
            return LineageDisposition::SameEvidence { artifact_id: left };
        }

        let left_dependencies = reachable_dependencies(snapshot, left);
        let right_dependencies = reachable_dependencies(snapshot, right);
        let mut shared = Vec::new();
        for (node_id, left_modes) in &left_dependencies {
            if let Some(right_modes) = right_dependencies.get(node_id) {
                let left_modes: Vec<_> = left_modes.iter().copied().collect();
                let right_modes: Vec<_> = right_modes.iter().copied().collect();
                let overlapping_failure_modes: Vec<_> = left_modes
                    .iter()
                    .copied()
                    .filter(|mode| right_modes.contains(mode))
                    .collect();
                let node_kind = snapshot
                    .nodes
                    .iter()
                    .find(|node| node.id == *node_id)
                    .map(|node| node.kind)
                    .expect("reachable dependency must exist in the validated snapshot");
                shared.push(SharedDependency {
                    node_id: *node_id,
                    node_kind,
                    left_failure_modes: left_modes,
                    right_failure_modes: right_modes,
                    overlapping_failure_modes,
                });
            }
        }
        shared.sort_by_key(|dependency| dependency.node_id);
        if !shared.is_empty() {
            return LineageDisposition::DeclaredShared {
                profile_id: snapshot.profile_id.clone(),
                profile_version: snapshot.profile_version.clone(),
                shared_dependencies: shared,
            };
        }

        let complete = snapshot
            .required_failure_modes
            .iter()
            .all(|mode| snapshot.inventory_declared_complete_for.contains(mode));
        if complete {
            LineageDisposition::NoDeclaredCommonPath {
                profile_id: snapshot.profile_id.clone(),
                profile_version: snapshot.profile_version.clone(),
                inventory_basis: "issuer_asserted_complete_inventory; not independently verified"
                    .to_string(),
            }
        } else {
            LineageDisposition::Unknown {
                reason: LineageUnknownReason::InventoryIncomplete,
            }
        }
    }
}

fn reachable_dependencies(
    snapshot: &LineageSnapshotV1,
    artifact_id: ArtifactId,
) -> BTreeMap<LineageNodeId, BTreeSet<LineageFailureModeV1>> {
    let start = snapshot
        .nodes
        .iter()
        .find(|node| node.artifact_id == Some(artifact_id))
        .map(|node| node.id);
    let Some(start) = start else {
        return BTreeMap::new();
    };

    let mut result = BTreeMap::<LineageNodeId, BTreeSet<LineageFailureModeV1>>::new();
    let mut stack = vec![start];
    let mut visited = BTreeSet::new();

    while let Some(node_id) = stack.pop() {
        if !visited.insert(node_id) {
            continue;
        }
        for edge in snapshot.edges.iter().filter(|edge| edge.dependent_node == node_id) {
            let relevant_modes: Vec<_> = edge
                .failure_modes
                .iter()
                .copied()
                .filter(|mode| snapshot.required_failure_modes.contains(mode))
                .collect();
            if relevant_modes.is_empty() {
                continue;
            }
            result
                .entry(edge.dependency_node)
                .or_default()
                .extend(relevant_modes);
            stack.push(edge.dependency_node);
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scientific_events::{
        ArtifactAvailability, AtomicClaim, Attestation, AttestationId, AttestationKind,
        ClaimId, ContentHash, EvidenceArtifact, EvidenceOutcome, ResearchObject,
        ResearchObjectId, ResearchObjectType, ScientificEventEnvelope, ScientificEventPayload,
        SignedScientificEvent,
    };
    use chrono::{TimeZone, Utc};
    use ed25519_dalek::SigningKey;

    fn actor(value: &str) -> ActorId {
        ActorId::new(value).unwrap()
    }

    fn key(seed: u8) -> SigningKey {
        SigningKey::from_bytes(&[seed; 32])
    }

    fn artifact(id: ArtifactId, bytes: &[u8]) -> EvidenceArtifact {
        EvidenceArtifact {
            id,
            content_hash: ContentHash::digest(bytes),
            media_type: "application/json".to_string(),
            locator: format!("artifact:{}", id.0),
            license: Some("CC0-1.0".to_string()),
            availability: ArtifactAvailability::Controlled,
        }
    }

    fn base_stream() -> (ClaimId, Vec<SignedScientificEvent>, ArtifactId, ArtifactId) {
        let claim_id = ClaimId::new();
        let object_id = ResearchObjectId::new();
        let now = Utc.timestamp_opt(1_700_000_000, 0).unwrap();
        let genesis = SignedScientificEvent::sign(
            ScientificEventEnvelope::genesis(
                actor("did:key:issuer"),
                now,
                ScientificEventPayload::ClaimProposed {
                    research_object: ResearchObject {
                        id: object_id,
                        title: "Lineage fixture".to_string(),
                        object_type: ResearchObjectType::Dataset,
                        persistent_identifier: None,
                    },
                    claim: AtomicClaim {
                        id: claim_id,
                        research_object_id: object_id,
                        statement: "Two observations share or do not share a dependency".to_string(),
                        scope: Some("synthetic test".to_string()),
                    },
                },
            ).unwrap(),
            &key(1),
        ).unwrap();
        let mut stream = vec![genesis.clone()];
        let left = ArtifactId::new();
        let right = ArtifactId::new();
        let left_event = SignedScientificEvent::sign(
            ScientificEventEnvelope::next(
                &genesis, actor("did:key:issuer"), now + chrono::Duration::seconds(1),
                ScientificEventPayload::EvidenceAttached { claim_id, artifact: artifact(left, b"left") },
            ).unwrap(),
            &key(1),
        ).unwrap();
        let right_event = SignedScientificEvent::sign(
            ScientificEventEnvelope::next(
                &left_event, actor("did:key:issuer"), now + chrono::Duration::seconds(2),
                ScientificEventPayload::EvidenceAttached { claim_id, artifact: artifact(right, b"right") },
            ).unwrap(),
            &key(1),
        ).unwrap();
        stream.push(left_event);
        stream.push(right_event);
        (claim_id, stream, left, right)
    }

    fn node(id: u8, kind: LineageNodeKindV1, owner_ref: Option<&str>, artifact_id: Option<ArtifactId>) -> LineageNodeV1 {
        LineageNodeV1 {
            id: LineageNodeId(Uuid::from_u128(id as u128)),
            kind,
            owner_ref: owner_ref.map(str::to_string),
            artifact_id,
            supporting_evidence_ids: Vec::new(),
        }
    }

    fn edge(id: u8, dependent: u8, dependency: u8, mode: LineageFailureModeV1) -> LineageEdgeV1 {
        LineageEdgeV1 {
            id: LineageEdgeId(Uuid::from_u128(id as u128)),
            dependent_node: LineageNodeId(Uuid::from_u128(dependent as u128)),
            dependency_node: LineageNodeId(Uuid::from_u128(dependency as u128)),
            relation: LineageRelationV1::MeasuredBy,
            failure_modes: vec![mode],
            supporting_evidence_ids: Vec::new(),
        }
    }

    fn snapshot(left: ArtifactId, right: ArtifactId, shared_sensor: bool, complete: bool) -> LineageSnapshotV1 {
        let mut nodes = vec![
            node(1, LineageNodeKindV1::EvidenceArtifact, None, Some(left)),
            node(2, LineageNodeKindV1::EvidenceArtifact, None, Some(right)),
            node(3, LineageNodeKindV1::Instrument, Some("sensor:shared-or-left"), None),
            node(4, LineageNodeKindV1::Instrument, Some("sensor:right"), None),
        ];
        nodes.sort_by_key(|n| n.id);
        let mut edges = if shared_sensor {
            vec![
                edge(1, 1, 3, LineageFailureModeV1::MeasurementBias),
                edge(2, 2, 3, LineageFailureModeV1::MeasurementBias),
            ]
        } else {
            vec![
                edge(1, 1, 3, LineageFailureModeV1::MeasurementBias),
                edge(2, 2, 4, LineageFailureModeV1::MeasurementBias),
            ]
        };
        edges.sort_by_key(|e| e.id);
        let mut observation_artifact_ids = vec![left, right];
        observation_artifact_ids.sort();
        LineageSnapshotV1 {
            id: LineageSnapshotId::new(),
            profile_id: "static-temperature".to_string(),
            profile_version: "1.0.0".to_string(),
            required_failure_modes: vec![
                LineageFailureModeV1::MeasurementBias,
                LineageFailureModeV1::CalibrationBias,
            ],
            inventory_declared_complete_for: if complete {
                vec![
                    LineageFailureModeV1::MeasurementBias,
                    LineageFailureModeV1::CalibrationBias,
                ]
            } else {
                vec![LineageFailureModeV1::MeasurementBias]
            },
            observation_artifact_ids,
            nodes,
            edges,
        }
    }

    fn with_snapshot(
        mut stream: Vec<SignedScientificEvent>,
        claim_id: ClaimId,
        snapshot: LineageSnapshotV1,
    ) -> Vec<SignedScientificEvent> {
        let previous = stream.last().unwrap().clone();
        let event = SignedScientificEvent::sign(
            ScientificEventEnvelope::next(
                &previous,
                actor("did:key:issuer"),
                previous.envelope.occurred_at + chrono::Duration::seconds(1),
                ScientificEventPayload::LineageSnapshotRecorded { claim_id, snapshot },
            ).unwrap(),
            &key(1),
        ).unwrap();
        stream.push(event);
        stream
    }

    #[test]
    fn shared_sensor_is_reported_as_declared_shared_not_independent() {
        let (claim_id, stream, left, right) = base_stream();
        let snapshot = snapshot(left, right, true, true);
        let id = snapshot.id;
        let events = with_snapshot(stream, claim_id, snapshot);
        let projection = LineageProjection::rebuild(&events).unwrap();
        match projection.compare(id, left, right) {
            LineageDisposition::DeclaredShared { shared_dependencies, .. } => {
                assert_eq!(shared_dependencies.len(), 1);
                assert_eq!(shared_dependencies[0].node_kind, LineageNodeKindV1::Instrument);
                assert_eq!(
                    shared_dependencies[0].overlapping_failure_modes,
                    vec![LineageFailureModeV1::MeasurementBias]
                );
            }
            other => panic!("unexpected disposition: {other:?}"),
        }
    }

    #[test]
    fn common_node_is_reported_even_when_path_failure_mode_labels_disagree() {
        let (claim_id, stream, left, right) = base_stream();
        let mut value = snapshot(left, right, true, true);
        value.edges[1].failure_modes = vec![LineageFailureModeV1::CalibrationBias];
        let id = value.id;
        let events = with_snapshot(stream, claim_id, value);
        let projection = LineageProjection::rebuild(&events).unwrap();
        match projection.compare(id, left, right) {
            LineageDisposition::DeclaredShared { shared_dependencies, .. } => {
                assert_eq!(shared_dependencies.len(), 1);
                assert_eq!(
                    shared_dependencies[0].left_failure_modes,
                    vec![LineageFailureModeV1::MeasurementBias]
                );
                assert_eq!(
                    shared_dependencies[0].right_failure_modes,
                    vec![LineageFailureModeV1::CalibrationBias]
                );
                assert!(shared_dependencies[0].overlapping_failure_modes.is_empty());
            }
            other => panic!("unexpected disposition: {other:?}"),
        }
    }

    #[test]
    fn duplicate_typed_owner_reference_is_rejected() {
        let (_, _, left, right) = base_stream();
        let mut value = snapshot(left, right, false, true);
        value.nodes[3].owner_ref = Some("sensor:shared-or-left".to_string());
        assert!(value.validate().is_err());
    }

    #[test]
    fn every_artifact_node_must_reference_an_already_attached_artifact() {
        let (claim_id, stream, left, right) = base_stream();
        let mut value = snapshot(left, right, true, true);
        let unattached = ArtifactId::new();
        value.nodes.push(node(
            5,
            LineageNodeKindV1::EvidenceArtifact,
            None,
            Some(unattached),
        ));
        value.nodes.sort_by_key(|entry| entry.id);
        let events = with_snapshot(stream, claim_id, value);
        assert!(LineageProjection::rebuild(&events).is_err());
    }

    #[test]
    fn lineage_snapshot_requires_schema_v4_and_is_signature_bound() {
        let (claim_id, stream, left, right) = base_stream();
        let value = snapshot(left, right, true, true);
        let previous = stream.last().unwrap().clone();
        let mut legacy_envelope = ScientificEventEnvelope::next(
            &previous,
            actor("did:key:issuer"),
            previous.envelope.occurred_at + chrono::Duration::seconds(1),
            ScientificEventPayload::LineageSnapshotRecorded {
                claim_id,
                snapshot: value.clone(),
            },
        )
        .unwrap();
        legacy_envelope.schema_version = 3;
        assert!(SignedScientificEvent::sign(legacy_envelope, &key(1)).is_err());

        let events = with_snapshot(stream, claim_id, value);
        let signed = events.last().unwrap();
        assert_eq!(signed.envelope.schema_version, 4);
        signed.verify().unwrap();

        let mut tampered = signed.clone();
        if let ScientificEventPayload::LineageSnapshotRecorded { snapshot, .. } =
            &mut tampered.envelope.payload
        {
            snapshot.profile_version = "1.0.1".to_string();
        } else {
            panic!("expected lineage snapshot event");
        }
        assert!(tampered.verify().is_err());
    }

    #[test]
    fn declared_complete_no_path_is_not_reported_as_independent() {
        let (claim_id, stream, left, right) = base_stream();
        let snapshot = snapshot(left, right, false, true);
        let id = snapshot.id;
        let events = with_snapshot(stream, claim_id, snapshot);
        let projection = LineageProjection::rebuild(&events).unwrap();
        match projection.compare(id, left, right) {
            LineageDisposition::NoDeclaredCommonPath { inventory_basis, .. } => {
                assert!(inventory_basis.contains("not independently verified"));
            }
            other => panic!("unexpected disposition: {other:?}"),
        }
    }

    #[test]
    fn incomplete_inventory_returns_unknown_even_when_no_shared_edge_is_declared() {
        let (claim_id, stream, left, right) = base_stream();
        let snapshot = snapshot(left, right, false, false);
        let id = snapshot.id;
        let events = with_snapshot(stream, claim_id, snapshot);
        let projection = LineageProjection::rebuild(&events).unwrap();
        assert_eq!(
            projection.compare(id, left, right),
            LineageDisposition::Unknown { reason: LineageUnknownReason::InventoryIncomplete }
        );
    }

    #[test]
    fn same_artifact_is_detected_as_duplicate_evidence_only_when_snapshot_covers_it() {
        let (claim_id, stream, left, right) = base_stream();
        let snapshot = snapshot(left, right, true, true);
        let snapshot_id = snapshot.id;
        let events = with_snapshot(stream, claim_id, snapshot);
        let projection = LineageProjection::rebuild(&events).unwrap();
        assert_eq!(
            projection.compare(snapshot_id, left, left),
            LineageDisposition::SameEvidence { artifact_id: left }
        );
        assert_eq!(
            projection.compare(LineageSnapshotId::new(), left, left),
            LineageDisposition::Unknown {
                reason: LineageUnknownReason::SnapshotNotFound
            }
        );
    }

    #[test]
    fn snapshot_must_follow_all_referenced_artifact_attachments() {
        let (claim_id, mut stream, left, right) = base_stream();
        let mut value = snapshot(left, right, true, true);
        value.nodes[0].supporting_evidence_ids = vec![ArtifactId::new()];
        let event = {
            let previous = stream.last().unwrap().clone();
            SignedScientificEvent::sign(
                ScientificEventEnvelope::next(
                    &previous,
                    actor("did:key:issuer"),
                    previous.envelope.occurred_at + chrono::Duration::seconds(1),
                    ScientificEventPayload::LineageSnapshotRecorded { claim_id, snapshot: value },
                ).unwrap(),
                &key(1),
            ).unwrap()
        };
        stream.push(event);
        assert!(LineageProjection::rebuild(&stream).is_err());
    }

    #[test]
    fn legacy_identity_level_replication_count_is_unchanged() {
        let (claim_id, mut stream, left, right) = base_stream();
        let previous = stream.last().unwrap().clone();
        let org = crate::scientific_events::OrganizationId::new("ror:external-lab").unwrap();
        let attestation = crate::scientific_events::Attestation {
            id: AttestationId::new(),
            claim_id,
            kind: AttestationKind::IndependentReplication { outcome: EvidenceOutcome::Supports },
            evidence_ids: vec![left],
            statement: Some("Identity-level source assertion".to_string()),
            protocol_reference: Some("protocol:v1".to_string()),
        };
        let attestation_event = SignedScientificEvent::sign(
            ScientificEventEnvelope::next(
                &previous,
                actor("did:key:reviewer"),
                previous.envelope.occurred_at + chrono::Duration::seconds(1),
                ScientificEventPayload::AttestationRecorded { attestation },
            ).unwrap().with_acting_organization(org),
            &key(2),
        ).unwrap();
        stream.push(attestation_event);
        let before = ClaimProjection::rebuild(&stream).unwrap().evidence_profile.supportive_independent_replication_count;

        let snapshot = snapshot(left, right, true, true);
        stream = with_snapshot(stream, claim_id, snapshot);
        let after = ClaimProjection::rebuild(&stream).unwrap().evidence_profile.supportive_independent_replication_count;
        assert_eq!(before, after);
        assert_eq!(before, 1);
    }
}
