#![forbid(unsafe_code)]
//! Owner-side reference exporter for ASSURE-DEPENDENCY-PROJECTION-001.
//!
//! This crate validates a caller-supplied, immutable graph snapshot and emits
//! role-bound dependency closure, ordered path witnesses, and exact
//! multi-valued fault-domain inventories. It does not authenticate source
//! bytes, infer relation semantics, or calculate common-cause cut sets.
//!
//! Edge direction is always dependent -> dependency. A closure policy must
//! explicitly classify every relation as a dependency edge, correlation-only
//! evidence, independence evidence, unknown, or unsupported.

pub mod circuit_diff;
pub mod content_address;
pub mod durable_circuit;
pub mod invalidation;
pub mod record_commitment;
pub mod witness_dag;

use std::collections::{BTreeMap, BTreeSet};

pub const SCHEMA_ID: &str = "mycelix.assure-dependency-projection";
pub const SCHEMA_VERSION: &str = "0.1.0";
pub const MAX_ROLE_BINDINGS: usize = 256;
pub const MAX_INPUT_NODES: usize = 100_000;
pub const MAX_INPUT_EDGES: usize = 500_000;
pub const MAX_INPUT_EVIDENCE_REFS: usize = 500_000;
pub const MAX_IDENTITIES_PER_NODE: usize = 64;

#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub enum FaultDomainDimension {
    EvaluatorIdentity,
    EvaluatorProfileIdentity,
    ImplementationLineage,
    SpecificationLineage,
    ExpectedAnswerLineage,
    TestCorpusLineage,
    SourceEvidenceLineage,
    ToolchainDistribution,
    RepositoryControl,
    ExecutionProvider,
    RunnerImage,
    Runtime,
    InputAcquisition,
    OperatorControl,
    TrustRoot,
}

impl FaultDomainDimension {
    pub const ALL: [Self; 15] = [
        Self::EvaluatorIdentity,
        Self::EvaluatorProfileIdentity,
        Self::ImplementationLineage,
        Self::SpecificationLineage,
        Self::ExpectedAnswerLineage,
        Self::TestCorpusLineage,
        Self::SourceEvidenceLineage,
        Self::ToolchainDistribution,
        Self::RepositoryControl,
        Self::ExecutionProvider,
        Self::RunnerImage,
        Self::Runtime,
        Self::InputAcquisition,
        Self::OperatorControl,
        Self::TrustRoot,
    ];
}

#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct CanonicalIdentity {
    pub dimension: FaultDomainDimension,
    pub identity_sha256: String,
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum DependencyEffect {
    ClaimCritical,
    EvidentiaryLineage,
    Optional,
    RedundantOrFallback,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Currentness {
    Current,
    Stale,
    Revoked,
    Superseded,
    Unknown,
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum RelationKind {
    SameArtifact,
    SameIssuer,
    SameTrustRoot,
    SameOperator,
    SameUpstreamData,
    DerivedFrom,
    MirrorOrRepublish,
    PotentiallyCorrelated,
    DependencyUnknown,
    IndependenceEstablishedForProfile,
    OperatedBy,
    ControlledBy,
    VerifiedBy,
    TrustedBy,
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum RelationDisposition {
    FollowAsDependency,
    CorrelationOnly,
    IndependenceEvidence,
    Unknown,
    Unsupported,
}

impl RelationKind {
    pub const ALL: [Self; 14] = [
        Self::SameArtifact,
        Self::SameIssuer,
        Self::SameTrustRoot,
        Self::SameOperator,
        Self::SameUpstreamData,
        Self::DerivedFrom,
        Self::MirrorOrRepublish,
        Self::PotentiallyCorrelated,
        Self::DependencyUnknown,
        Self::IndependenceEstablishedForProfile,
        Self::OperatedBy,
        Self::ControlledBy,
        Self::VerifiedBy,
        Self::TrustedBy,
    ];
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RelationRule {
    pub relation: RelationKind,
    pub disposition: RelationDisposition,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RelationPolicy {
    pub policy_id: String,
    pub version: String,
    pub sha256: String,
    pub rules: Vec<RelationRule>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TimeQuality {
    Exact,
    Bounded,
    Unknown,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DisclosureMode {
    OpaqueCommitments,
    AuthorizedIdentifiers,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TimeInterval {
    /// Inclusive Unix seconds.
    pub from_unix: u64,
    /// Exclusive Unix seconds; None means unbounded.
    pub until_unix_exclusive: Option<u64>,
}

impl TimeInterval {
    pub fn contains(&self, time: u64) -> bool {
        time >= self.from_unix && self.until_unix_exclusive.is_none_or(|until| time < until)
    }

    fn validate(&self) -> Result<(), ProjectionError> {
        if self
            .until_unix_exclusive
            .is_some_and(|until| until <= self.from_unix)
        {
            return Err(ProjectionError::InvalidTimeInterval);
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct SourceEvidence {
    pub id: String,
    pub sha256: String,
    pub registry_id: String,
    pub registry_version: String,
    pub record_version: String,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SnapshotHeader {
    pub schema_id: String,
    pub schema_version: String,
    pub graph_id: String,
    pub graph_schema_version: String,
    pub graph_snapshot_id: String,
    pub graph_snapshot_sha256: String,
    pub source_registry_id: String,
    pub source_registry_version: String,
    pub claim_id: String,
    pub profile_id: String,
    pub profile_version: String,
    pub profile_sha256: String,
    pub subject_id: String,
    pub subject_sha256: String,
    pub policy_sha256: String,
    pub relation_policy_sha256: String,
    pub snapshot_transaction_time_unix: u64,
    pub as_of_valid_time_unix: u64,
    pub time_quality: TimeQuality,
    pub closure_policy_id: String,
    pub closure_policy_version: String,
    pub disclosure_mode: DisclosureMode,
    pub max_depth: usize,
    pub max_nodes_per_binding: usize,
    pub max_edges_per_binding: usize,
    pub max_witnesses_per_binding: usize,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RoleBinding {
    pub binding_id: String,
    pub role_id: String,
    pub root_node_ids: Vec<String>,
    pub currentness: Currentness,
    pub valid_time: TimeInterval,
    pub recorded_time: TimeInterval,
    pub source_evidence: Vec<SourceEvidence>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DependencyNode {
    pub node_id: String,
    /// Namespaced, graph-owner node type. Consumers must not equate this with
    /// their own domain-specific dependency categories.
    pub node_type: String,
    pub identities: Vec<CanonicalIdentity>,
    pub effect: DependencyEffect,
    pub currentness: Currentness,
    pub valid_time: TimeInterval,
    pub recorded_time: TimeInterval,
    pub source_evidence: Vec<SourceEvidence>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DependencyEdge {
    pub edge_id: String,
    pub edge_version: String,
    /// Edge direction is dependent -> dependency.
    pub dependent_node_id: String,
    pub dependency_node_id: String,
    pub relation: RelationKind,
    pub currentness: Currentness,
    pub valid_time: TimeInterval,
    pub recorded_time: TimeInterval,
    pub source_evidence: Vec<SourceEvidence>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CoverageDisposition {
    Complete,
    PartialKnownWithUnknownRemainder { rationale: String },
    Unknown { rationale: String },
    NotApplicable { rationale: String },
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RoleDimensionCoverage {
    pub binding_id: String,
    pub dimension: FaultDomainDimension,
    pub disposition: CoverageDisposition,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GraphSnapshot {
    pub header: SnapshotHeader,
    pub relation_policy: RelationPolicy,
    pub role_bindings: Vec<RoleBinding>,
    pub nodes: Vec<DependencyNode>,
    pub edges: Vec<DependencyEdge>,
    pub coverage: Vec<RoleDimensionCoverage>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProjectionDisposition {
    Complete,
    Incomplete,
    Unsupported,
    BudgetExceeded,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProjectionIssueCode {
    BindingNotCurrent,
    BindingOutsideSnapshot,
    RootNotCurrent,
    RootOutsideSnapshot,
    NodeNotCurrent,
    NodeOutsideSnapshot,
    EdgeNotCurrent,
    EdgeOutsideSnapshot,
    UnknownRelation,
    UnsupportedRelation,
    UnknownDependencyRemainder,
    DepthBudgetExceeded,
    NodeBudgetExceeded,
    EdgeBudgetExceeded,
    WitnessBudgetExceeded,
    IncompleteDeclaredCoverage,
    UnknownTimeQuality,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ProjectionIssue {
    pub code: ProjectionIssueCode,
    pub binding_id: String,
    pub node_id: Option<String>,
    pub edge_id: Option<String>,
    pub dimension: Option<FaultDomainDimension>,
    pub detail: String,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WitnessStatus {
    StructurallyConsistent,
    ContainsUnresolvedDependency,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PathWitness {
    pub witness_id: String,
    pub binding_id: String,
    pub role_id: String,
    pub root_node_id: String,
    pub terminal_node_id: String,
    pub ordered_node_ids: Vec<String>,
    pub ordered_edge_ids: Vec<String>,
    pub source_evidence: Vec<SourceEvidence>,
    pub status: WitnessStatus,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct IdentityInventoryEntry {
    pub identity_sha256: String,
    pub effect_classes: Vec<DependencyEffect>,
    pub source_node_ids: Vec<String>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RoleDimensionInventory {
    pub binding_id: String,
    pub role_id: String,
    pub dimension: FaultDomainDimension,
    pub identities: Vec<IdentityInventoryEntry>,
    pub completeness: CoverageDisposition,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BindingProjection {
    pub binding_id: String,
    pub role_id: String,
    /// Exact owner-side RoleBinding record used to derive this projection.
    /// A future canonical serializer can hash these exact fields; consumers
    /// must not reconstruct role authority from the summary fields above.
    pub role_binding: RoleBinding,
    pub closure_node_ids: Vec<String>,
    pub closure_edge_ids: Vec<String>,
    pub correlation_edge_ids: Vec<String>,
    pub independence_evidence_edge_ids: Vec<String>,
    pub blocked_node_ids: Vec<String>,
    pub blocked_edge_ids: Vec<String>,
    pub witnesses: Vec<PathWitness>,
    pub inventories: Vec<RoleDimensionInventory>,
    pub disposition: ProjectionDisposition,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ProjectionReceipt {
    pub header: SnapshotHeader,
    /// Exact relation policy used by the owner to select closure edges.
    /// Consumers must verify its digest against the header before reuse.
    pub relation_policy: RelationPolicy,
    pub disposition: ProjectionDisposition,
    pub bindings: Vec<BindingProjection>,
    /// Nodes used by closure witnesses or referenced by admitted correlation/
    /// independence-evidence edges. Consumers distinguish them via the
    /// binding-level node/edge ID sets.
    pub selected_nodes: Vec<DependencyNode>,
    /// Dependency, correlation and independence-evidence edge records.
    pub selected_edges: Vec<DependencyEdge>,
    pub issues: Vec<ProjectionIssue>,
    pub source_authentication_performed: bool,
    pub cut_set_analysis_performed: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProjectionError {
    InvalidHeader,
    InvalidIdentifier,
    InvalidDigest,
    InvalidTimeInterval,
    DuplicateBinding,
    DuplicateRoot,
    DuplicateNode,
    DuplicateEdge,
    DuplicateCoverage,
    DanglingEdge,
    DanglingRoot,
    MissingRoleCoverage,
    InvalidCoverage,
    NotApplicableHasIdentity,
    EmptyEvidence,
    InvalidEvidence,
    DependencyCycle,
    OrphanNode,
    ZeroBudget,
    InputGraphTooLarge,
    TooManyEvidenceReferences,
}

#[derive(Clone, Debug)]
struct PathState {
    root: String,
    nodes: Vec<String>,
    edges: Vec<String>,
}

fn valid_id(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 256
        && value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'_' | b':' | b'-' | b'/'))
}

fn valid_digest(value: &str) -> bool {
    value.len() == 64 && value.bytes().all(|b| b.is_ascii_hexdigit())
}

fn validate_evidence(items: &[SourceEvidence]) -> Result<(), ProjectionError> {
    if items.is_empty() {
        return Err(ProjectionError::EmptyEvidence);
    }
    for item in items {
        if !valid_id(&item.id)
            || !valid_id(&item.registry_id)
            || !valid_id(&item.registry_version)
            || !valid_id(&item.record_version)
        {
            return Err(ProjectionError::InvalidEvidence);
        }
        if !valid_digest(&item.sha256) {
            return Err(ProjectionError::InvalidEvidence);
        }
    }
    Ok(())
}

fn validate_header(header: &SnapshotHeader) -> Result<(), ProjectionError> {
    for id in [
        &header.schema_id,
        &header.schema_version,
        &header.graph_id,
        &header.graph_schema_version,
        &header.graph_snapshot_id,
        &header.source_registry_id,
        &header.source_registry_version,
        &header.claim_id,
        &header.profile_id,
        &header.profile_version,
        &header.subject_id,
        &header.closure_policy_id,
        &header.closure_policy_version,
    ] {
        if !valid_id(id) {
            return Err(ProjectionError::InvalidHeader);
        }
    }
    for digest in [
        &header.graph_snapshot_sha256,
        &header.profile_sha256,
        &header.subject_sha256,
        &header.policy_sha256,
        &header.relation_policy_sha256,
    ] {
        if !valid_digest(digest) {
            return Err(ProjectionError::InvalidDigest);
        }
    }
    if header.schema_id != SCHEMA_ID || header.schema_version != SCHEMA_VERSION {
        return Err(ProjectionError::InvalidHeader);
    }
    if header.max_depth == 0
        || header.max_nodes_per_binding == 0
        || header.max_edges_per_binding == 0
        || header.max_witnesses_per_binding == 0
    {
        return Err(ProjectionError::ZeroBudget);
    }
    if header.max_depth > 4_096
        || header.max_nodes_per_binding > MAX_INPUT_NODES
        || header.max_edges_per_binding > MAX_INPUT_EDGES
        || header.max_witnesses_per_binding > 1_000_000
    {
        return Err(ProjectionError::InputGraphTooLarge);
    }
    Ok(())
}

fn active(valid: &TimeInterval, recorded: &TimeInterval, header: &SnapshotHeader) -> bool {
    valid.contains(header.as_of_valid_time_unix)
        && recorded.contains(header.snapshot_transaction_time_unix)
}

fn validate_snapshot(graph: &GraphSnapshot) -> Result<(), ProjectionError> {
    validate_header(&graph.header)?;
    if graph.role_bindings.is_empty()
        || graph.role_bindings.len() > MAX_ROLE_BINDINGS
        || graph.nodes.is_empty()
        || graph.nodes.len() > MAX_INPUT_NODES
        || graph.edges.len() > MAX_INPUT_EDGES
    {
        return Err(ProjectionError::InputGraphTooLarge);
    }
    if !valid_id(&graph.relation_policy.policy_id)
        || !valid_id(&graph.relation_policy.version)
        || !valid_digest(&graph.relation_policy.sha256)
        || graph.relation_policy.sha256 != graph.header.relation_policy_sha256
    {
        return Err(ProjectionError::InvalidHeader);
    }
    let mut relation_rules = BTreeSet::new();
    for rule in &graph.relation_policy.rules {
        if !relation_rules.insert(rule.relation) {
            return Err(ProjectionError::InvalidHeader);
        }
    }
    if relation_rules.len() != RelationKind::ALL.len()
        || RelationKind::ALL
            .iter()
            .any(|kind| !relation_rules.contains(kind))
    {
        return Err(ProjectionError::InvalidHeader);
    }

    let mut total_evidence_refs = 0usize;
    let mut bindings = BTreeSet::new();
    for binding in &graph.role_bindings {
        if !valid_id(&binding.binding_id)
            || !valid_id(&binding.role_id)
            || binding.root_node_ids.is_empty()
            || binding.root_node_ids.iter().any(|id| !valid_id(id))
        {
            return Err(ProjectionError::InvalidIdentifier);
        }
        if !bindings.insert(binding.binding_id.as_str()) {
            return Err(ProjectionError::DuplicateBinding);
        }
        let unique_roots: BTreeSet<_> = binding.root_node_ids.iter().collect();
        if unique_roots.len() != binding.root_node_ids.len() {
            return Err(ProjectionError::DuplicateRoot);
        }
        binding.valid_time.validate()?;
        binding.recorded_time.validate()?;
        validate_evidence(&binding.source_evidence)?;
        total_evidence_refs = total_evidence_refs.saturating_add(binding.source_evidence.len());
    }

    let mut nodes = BTreeSet::new();
    for node in &graph.nodes {
        if !valid_id(&node.node_id) || !valid_id(&node.node_type) {
            return Err(ProjectionError::InvalidIdentifier);
        }
        if !nodes.insert(node.node_id.as_str()) {
            return Err(ProjectionError::DuplicateNode);
        }
        node.valid_time.validate()?;
        node.recorded_time.validate()?;
        validate_evidence(&node.source_evidence)?;
        total_evidence_refs = total_evidence_refs.saturating_add(node.source_evidence.len());
        if node.identities.len() > MAX_IDENTITIES_PER_NODE {
            return Err(ProjectionError::InputGraphTooLarge);
        }
        let mut identity_keys = BTreeSet::new();
        for identity in &node.identities {
            if !valid_digest(&identity.identity_sha256) {
                return Err(ProjectionError::InvalidDigest);
            }
            if !identity_keys.insert((identity.dimension, identity.identity_sha256.as_str())) {
                return Err(ProjectionError::DuplicateNode);
            }
        }
    }

    let node_ids: BTreeSet<_> = graph.nodes.iter().map(|n| n.node_id.as_str()).collect();
    let mut edges = BTreeSet::new();
    for edge in &graph.edges {
        if !valid_id(&edge.edge_id)
            || !valid_id(&edge.edge_version)
            || !node_ids.contains(edge.dependent_node_id.as_str())
            || !node_ids.contains(edge.dependency_node_id.as_str())
        {
            return Err(ProjectionError::DanglingEdge);
        }
        if !edges.insert(edge.edge_id.as_str()) {
            return Err(ProjectionError::DuplicateEdge);
        }
        edge.valid_time.validate()?;
        edge.recorded_time.validate()?;
        validate_evidence(&edge.source_evidence)?;
        total_evidence_refs = total_evidence_refs.saturating_add(edge.source_evidence.len());
    }
    if total_evidence_refs > MAX_INPUT_EVIDENCE_REFS {
        return Err(ProjectionError::TooManyEvidenceReferences);
    }

    let mut coverage = BTreeSet::new();
    for item in &graph.coverage {
        if !bindings.contains(item.binding_id.as_str()) {
            return Err(ProjectionError::MissingRoleCoverage);
        }
        if !coverage.insert((item.binding_id.as_str(), item.dimension)) {
            return Err(ProjectionError::DuplicateCoverage);
        }
        match &item.disposition {
            CoverageDisposition::PartialKnownWithUnknownRemainder { rationale }
            | CoverageDisposition::Unknown { rationale }
            | CoverageDisposition::NotApplicable { rationale } => {
                if rationale.trim().is_empty()
                    || rationale.len() > 2048
                    || rationale.chars().any(char::is_control)
                {
                    return Err(ProjectionError::InvalidCoverage);
                }
            }
            CoverageDisposition::Complete => {}
        }
    }
    if graph.coverage.len() != graph.role_bindings.len() * FaultDomainDimension::ALL.len() {
        return Err(ProjectionError::MissingRoleCoverage);
    }
    for binding in &graph.role_bindings {
        for dimension in FaultDomainDimension::ALL {
            if !coverage.contains(&(binding.binding_id.as_str(), dimension)) {
                return Err(ProjectionError::MissingRoleCoverage);
            }
        }
        for root in &binding.root_node_ids {
            if !node_ids.contains(root.as_str()) {
                return Err(ProjectionError::DanglingRoot);
            }
        }
    }
    Ok(())
}

fn is_acyclic(
    nodes: &BTreeMap<&str, &DependencyNode>,
    edges: &[&DependencyEdge],
    relation_policy: &BTreeMap<RelationKind, RelationDisposition>,
    header: &SnapshotHeader,
) -> bool {
    let mut adjacency: BTreeMap<&str, Vec<&str>> =
        nodes.keys().map(|id| (*id, Vec::new())).collect();
    let mut indegree: BTreeMap<&str, usize> = nodes.keys().map(|id| (*id, 0)).collect();

    for edge in edges {
        let endpoints_current = nodes
            .get(edge.dependent_node_id.as_str())
            .is_some_and(|node| node.currentness == Currentness::Current)
            && nodes
                .get(edge.dependency_node_id.as_str())
                .is_some_and(|node| node.currentness == Currentness::Current);
        if relation_policy.get(&edge.relation) != Some(&RelationDisposition::FollowAsDependency)
            || edge.currentness != Currentness::Current
            || !endpoints_current
            || !active(&edge.valid_time, &edge.recorded_time, header)
        {
            continue;
        }
        adjacency
            .entry(edge.dependent_node_id.as_str())
            .or_default()
            .push(edge.dependency_node_id.as_str());
        *indegree
            .entry(edge.dependency_node_id.as_str())
            .or_default() += 1;
    }

    let mut ready: BTreeSet<&str> = indegree
        .iter()
        .filter_map(|(id, degree)| (*degree == 0).then_some(*id))
        .collect();
    let mut visited = 0usize;
    while let Some(node) = ready.pop_first() {
        visited += 1;
        if let Some(next) = adjacency.get(node) {
            for target in next {
                let degree = indegree.get_mut(target).expect("target node was validated");
                *degree -= 1;
                if *degree == 0 {
                    ready.insert(target);
                }
            }
        }
    }
    visited == nodes.len()
}

fn issue(
    issues: &mut Vec<ProjectionIssue>,
    code: ProjectionIssueCode,
    binding: &str,
    node: Option<&str>,
    edge: Option<&str>,
    dimension: Option<FaultDomainDimension>,
    detail: &str,
) {
    issues.push(ProjectionIssue {
        code,
        binding_id: binding.to_owned(),
        node_id: node.map(str::to_owned),
        edge_id: edge.map(str::to_owned),
        dimension,
        detail: detail.to_owned(),
    });
}

fn path_witness_id(binding_id: &str, ordinal: usize) -> String {
    format!("witness-{}-{ordinal:08}", binding_id)
}

fn merge_evidence(
    nodes: &[&DependencyNode],
    edges: &[&DependencyEdge],
    binding: &RoleBinding,
) -> Vec<SourceEvidence> {
    let mut refs = BTreeSet::new();
    refs.extend(binding.source_evidence.iter().cloned());
    for node in nodes {
        refs.extend(node.source_evidence.iter().cloned());
    }
    for edge in edges {
        refs.extend(edge.source_evidence.iter().cloned());
    }
    refs.into_iter().collect()
}

fn make_inventories(
    binding: &RoleBinding,
    reached_nodes: &BTreeSet<String>,
    node_map: &BTreeMap<&str, &DependencyNode>,
    coverage_map: &BTreeMap<(String, FaultDomainDimension), CoverageDisposition>,
    uncertain_dimensions: &BTreeSet<FaultDomainDimension>,
) -> Result<Vec<RoleDimensionInventory>, ProjectionError> {
    let mut by_dimension: BTreeMap<
        FaultDomainDimension,
        BTreeMap<String, (BTreeSet<DependencyEffect>, BTreeSet<String>)>,
    > = BTreeMap::new();

    for node_id in reached_nodes {
        let node = node_map
            .get(node_id.as_str())
            .ok_or(ProjectionError::DanglingRoot)?;
        for identity in &node.identities {
            let entry = by_dimension
                .entry(identity.dimension)
                .or_default()
                .entry(identity.identity_sha256.clone())
                .or_default();
            entry.0.insert(node.effect);
            entry.1.insert(node.node_id.clone());
        }
    }

    let mut inventories = Vec::with_capacity(FaultDomainDimension::ALL.len());
    for dimension in FaultDomainDimension::ALL {
        let identity_map = by_dimension.remove(&dimension).unwrap_or_default();
        let identity_set: BTreeSet<_> = identity_map.keys().cloned().collect();
        let declared = coverage_map
            .get(&(binding.binding_id.clone(), dimension))
            .ok_or(ProjectionError::MissingRoleCoverage)?;

        let mut completeness = declared.clone();
        if uncertain_dimensions.contains(&dimension) {
            completeness = if identity_set.is_empty() {
                CoverageDisposition::Unknown {
                    rationale: "Owner closure contains an unresolved dependency path; no identity is promoted as complete.".into(),
                }
            } else {
                CoverageDisposition::PartialKnownWithUnknownRemainder {
                    rationale: "Known identities are retained; an unresolved owner path may add further identities.".into(),
                }
            };
        }

        match &completeness {
            CoverageDisposition::Complete if identity_set.is_empty() => {
                return Err(ProjectionError::InvalidCoverage);
            }
            CoverageDisposition::PartialKnownWithUnknownRemainder { .. }
                if identity_set.is_empty() =>
            {
                return Err(ProjectionError::InvalidCoverage);
            }
            CoverageDisposition::Unknown { .. } if !identity_set.is_empty() => {
                return Err(ProjectionError::InvalidCoverage);
            }
            CoverageDisposition::NotApplicable { .. } if !identity_set.is_empty() => {
                return Err(ProjectionError::NotApplicableHasIdentity);
            }
            _ => {}
        }

        let identities = identity_map
            .into_iter()
            .map(
                |(identity_sha256, (effects, node_ids))| IdentityInventoryEntry {
                    identity_sha256,
                    effect_classes: effects.into_iter().collect(),
                    source_node_ids: node_ids.into_iter().collect(),
                },
            )
            .collect();

        inventories.push(RoleDimensionInventory {
            binding_id: binding.binding_id.clone(),
            role_id: binding.role_id.clone(),
            dimension,
            identities,
            completeness,
        });
    }
    Ok(inventories)
}

fn disposition_from_issues(issues: &[ProjectionIssue]) -> ProjectionDisposition {
    if issues
        .iter()
        .any(|i| i.code == ProjectionIssueCode::UnsupportedRelation)
    {
        ProjectionDisposition::Unsupported
    } else if issues.iter().any(|i| {
        matches!(
            i.code,
            ProjectionIssueCode::DepthBudgetExceeded
                | ProjectionIssueCode::NodeBudgetExceeded
                | ProjectionIssueCode::EdgeBudgetExceeded
                | ProjectionIssueCode::WitnessBudgetExceeded
        )
    }) {
        ProjectionDisposition::BudgetExceeded
    } else if issues.is_empty() {
        ProjectionDisposition::Complete
    } else {
        ProjectionDisposition::Incomplete
    }
}

/// Project one exact bitemporal graph snapshot to role-bound closure records.
/// All intervals are half-open. The exporter preserves every encountered path
/// up to explicit depth/node/edge/witness budgets. If a budget is reached, it
/// returns the known prefix with a non-PASS disposition and downgrades affected
/// inventories rather than presenting a partial closure as complete.
pub fn project(graph: &GraphSnapshot) -> Result<ProjectionReceipt, ProjectionError> {
    validate_snapshot(graph)?;

    let header = graph.header.clone();
    let node_map: BTreeMap<&str, &DependencyNode> = graph
        .nodes
        .iter()
        .map(|n| (n.node_id.as_str(), n))
        .collect();
    let edge_map: BTreeMap<&str, &DependencyEdge> = graph
        .edges
        .iter()
        .map(|e| (e.edge_id.as_str(), e))
        .collect();

    let active_nodes: BTreeMap<&str, &DependencyNode> = graph
        .nodes
        .iter()
        .filter(|n| active(&n.valid_time, &n.recorded_time, &header))
        .map(|n| (n.node_id.as_str(), n))
        .collect();

    let mut adjacency: BTreeMap<&str, Vec<&DependencyEdge>> = BTreeMap::new();
    for edge in &graph.edges {
        if active(&edge.valid_time, &edge.recorded_time, &header) {
            adjacency
                .entry(edge.dependent_node_id.as_str())
                .or_default()
                .push(edge);
        }
    }
    for outgoing in adjacency.values_mut() {
        outgoing.sort_by(|a, b| a.edge_id.cmp(&b.edge_id));
    }

    let relation_policy: BTreeMap<_, _> = graph
        .relation_policy
        .rules
        .iter()
        .map(|rule| (rule.relation, rule.disposition))
        .collect();
    let active_edges: Vec<_> = graph
        .edges
        .iter()
        .filter(|e| active(&e.valid_time, &e.recorded_time, &header))
        .collect();
    if !is_acyclic(&active_nodes, &active_edges, &relation_policy, &header) {
        return Err(ProjectionError::DependencyCycle);
    }

    let mut coverage_map = BTreeMap::new();
    for item in &graph.coverage {
        coverage_map.insert(
            (item.binding_id.clone(), item.dimension),
            item.disposition.clone(),
        );
    }

    let mut issues = Vec::new();
    let mut binding_projections = Vec::new();
    let mut all_closure_nodes = BTreeSet::new();
    let mut all_related_nodes = BTreeSet::new();
    let mut all_closure_edges = BTreeSet::new();
    let mut all_correlation_edges = BTreeSet::new();
    let mut all_independence_edges = BTreeSet::new();
    let mut all_blocked_nodes = BTreeSet::new();
    let mut all_blocked_edges = BTreeSet::new();

    let mut bindings = graph.role_bindings.iter().collect::<Vec<_>>();
    bindings.sort_by(|a, b| a.binding_id.cmp(&b.binding_id));

    for binding in bindings {
        let mut local_issues = Vec::new();
        let mut uncertain_dimensions = BTreeSet::new();
        let binding_active = active(&binding.valid_time, &binding.recorded_time, &header);
        if header.time_quality != TimeQuality::Exact {
            uncertain_dimensions.extend(FaultDomainDimension::ALL);
            issue(
                &mut local_issues,
                ProjectionIssueCode::UnknownTimeQuality,
                &binding.binding_id,
                None,
                None,
                None,
                "Snapshot/as-of time quality is bounded or unknown; exact temporal completeness cannot be claimed.",
            );
        }
        if !binding_active || binding.currentness != Currentness::Current {
            uncertain_dimensions.extend(FaultDomainDimension::ALL);
            let code = if !binding_active {
                ProjectionIssueCode::BindingOutsideSnapshot
            } else {
                ProjectionIssueCode::BindingNotCurrent
            };
            issue(
                &mut local_issues,
                code,
                &binding.binding_id,
                None,
                None,
                None,
                "Role binding is outside the selected bitemporal snapshot or not current.",
            );
        }

        let mut reached_nodes = BTreeSet::new();
        let mut used_edges = BTreeSet::new();
        let mut discovered_edges = BTreeSet::new();
        let mut correlation_edges = BTreeSet::new();
        let mut independence_edges = BTreeSet::new();
        let mut related_node_ids = BTreeSet::new();
        let mut blocked_node_ids = BTreeSet::new();
        let mut blocked_edge_ids = BTreeSet::new();
        let mut witnesses = Vec::new();
        let mut unsupported = false;
        let mut budget_exceeded = false;

        if binding_active && binding.currentness == Currentness::Current {
            let mut roots = binding.root_node_ids.clone();
            roots.sort();
            roots.dedup();

            'roots: for root in roots {
                let Some(root_node) = active_nodes.get(root.as_str()).copied() else {
                    uncertain_dimensions.extend(FaultDomainDimension::ALL);
                    blocked_node_ids.insert(root.clone());
                    issue(
                        &mut local_issues,
                        ProjectionIssueCode::RootOutsideSnapshot,
                        &binding.binding_id,
                        Some(&root),
                        None,
                        None,
                        "Root node is not present in the selected bitemporal snapshot.",
                    );
                    continue;
                };
                if root_node.currentness != Currentness::Current {
                    blocked_node_ids.insert(root_node.node_id.clone());
                    issue(
                        &mut local_issues,
                        ProjectionIssueCode::RootNotCurrent,
                        &binding.binding_id,
                        Some(&root),
                        None,
                        None,
                        "Root node is stale, revoked, superseded or unknown.",
                    );
                    uncertain_dimensions.extend(FaultDomainDimension::ALL);
                    continue;
                }

                if root_node.identities.is_empty() {
                    uncertain_dimensions.extend(FaultDomainDimension::ALL);
                }
                let mut stack = vec![PathState {
                    root: root.clone(),
                    nodes: vec![root.clone()],
                    edges: Vec::new(),
                }];

                while let Some(path) = stack.pop() {
                    if witnesses.len() >= header.max_witnesses_per_binding {
                        issue(
                            &mut local_issues,
                            ProjectionIssueCode::WitnessBudgetExceeded,
                            &binding.binding_id,
                            path.nodes.last().map(String::as_str),
                            path.edges.last().map(String::as_str),
                            None,
                            "Path-witness budget exhausted; emitted witnesses are not a complete closure.",
                        );
                        budget_exceeded = true;
                        uncertain_dimensions.extend(FaultDomainDimension::ALL);
                        break 'roots;
                    }

                    let terminal = path
                        .nodes
                        .last()
                        .expect("path always contains its root")
                        .clone();
                    if !reached_nodes.contains(&terminal)
                        && reached_nodes.len() >= header.max_nodes_per_binding
                    {
                        issue(
                            &mut local_issues,
                            ProjectionIssueCode::NodeBudgetExceeded,
                            &binding.binding_id,
                            Some(&terminal),
                            path.edges.last().map(String::as_str),
                            None,
                            "Unique-node budget reached before emitting the next node witness.",
                        );
                        budget_exceeded = true;
                        uncertain_dimensions.extend(FaultDomainDimension::ALL);
                        break 'roots;
                    }
                    let path_nodes = path
                        .nodes
                        .iter()
                        .filter_map(|id| node_map.get(id.as_str()).copied())
                        .collect::<Vec<_>>();
                    let path_edges = path
                        .edges
                        .iter()
                        .filter_map(|id| edge_map.get(id.as_str()).copied())
                        .collect::<Vec<_>>();
                    let evidence = merge_evidence(&path_nodes, &path_edges, binding);
                    used_edges.extend(path.edges.iter().cloned());

                    let ordinal = witnesses.len() + 1;
                    witnesses.push(PathWitness {
                        witness_id: path_witness_id(&binding.binding_id, ordinal),
                        binding_id: binding.binding_id.clone(),
                        role_id: binding.role_id.clone(),
                        root_node_id: path.root.clone(),
                        terminal_node_id: terminal.clone(),
                        ordered_node_ids: path.nodes.clone(),
                        ordered_edge_ids: path.edges.clone(),
                        source_evidence: evidence,
                        status: WitnessStatus::StructurallyConsistent,
                    });
                    reached_nodes.insert(terminal.clone());
                    if node_map
                        .get(terminal.as_str())
                        .is_some_and(|n| n.identities.is_empty())
                    {
                        uncertain_dimensions.extend(FaultDomainDimension::ALL);
                    }

                    let outgoing = adjacency
                        .get(terminal.as_str())
                        .cloned()
                        .unwrap_or_default();
                    let mut push_paths = Vec::new();

                    for edge in outgoing {
                        let edge_disposition = relation_policy
                            .get(&edge.relation)
                            .copied()
                            .ok_or(ProjectionError::InvalidHeader)?;
                        match edge_disposition {
                            RelationDisposition::CorrelationOnly
                            | RelationDisposition::IndependenceEvidence => {
                                let target =
                                    active_nodes.get(edge.dependency_node_id.as_str()).copied();
                                let edge_is_current = edge.currentness == Currentness::Current;
                                let target_is_current = target
                                    .is_some_and(|node| node.currentness == Currentness::Current);
                                if edge_is_current && target_is_current {
                                    if edge_disposition == RelationDisposition::CorrelationOnly {
                                        correlation_edges.insert(edge.edge_id.clone());
                                    } else {
                                        independence_edges.insert(edge.edge_id.clone());
                                    }
                                    related_node_ids.insert(edge.dependent_node_id.clone());
                                    related_node_ids.insert(edge.dependency_node_id.clone());
                                } else {
                                    blocked_edge_ids.insert(edge.edge_id.clone());
                                    blocked_node_ids.insert(edge.dependency_node_id.clone());
                                    if let Some(target_node) = target {
                                        uncertain_dimensions.extend(
                                            target_node
                                                .identities
                                                .iter()
                                                .map(|identity| identity.dimension),
                                        );
                                    } else {
                                        uncertain_dimensions.extend(FaultDomainDimension::ALL);
                                    }
                                    let (code, detail) = if !edge_is_current {
                                        (
                                            ProjectionIssueCode::EdgeNotCurrent,
                                            "Correlation/independence evidence edge is not current in the selected snapshot.",
                                        )
                                    } else if target.is_none() {
                                        (
                                            ProjectionIssueCode::NodeOutsideSnapshot,
                                            "Correlation/independence target is outside the selected bitemporal snapshot.",
                                        )
                                    } else {
                                        (
                                            ProjectionIssueCode::NodeNotCurrent,
                                            "Correlation/independence target is not current in the selected snapshot.",
                                        )
                                    };
                                    issue(
                                        &mut local_issues,
                                        code,
                                        &binding.binding_id,
                                        Some(&terminal),
                                        Some(&edge.edge_id),
                                        None,
                                        detail,
                                    );
                                }
                                continue;
                            }
                            RelationDisposition::Unknown => {
                                blocked_edge_ids.insert(edge.edge_id.clone());
                                blocked_node_ids.insert(edge.dependency_node_id.clone());
                                issue(
                                    &mut local_issues,
                                    ProjectionIssueCode::UnknownRelation,
                                    &binding.binding_id,
                                    Some(&terminal),
                                    Some(&edge.edge_id),
                                    None,
                                    "Relation semantics are unresolved by the pinned relation policy.",
                                );
                                uncertain_dimensions.extend(FaultDomainDimension::ALL);
                                continue;
                            }
                            RelationDisposition::Unsupported => {
                                blocked_edge_ids.insert(edge.edge_id.clone());
                                blocked_node_ids.insert(edge.dependency_node_id.clone());
                                issue(
                                    &mut local_issues,
                                    ProjectionIssueCode::UnsupportedRelation,
                                    &binding.binding_id,
                                    Some(&terminal),
                                    Some(&edge.edge_id),
                                    None,
                                    "Relation is outside this projection version's supported policy.",
                                );
                                unsupported = true;
                                uncertain_dimensions.extend(FaultDomainDimension::ALL);
                                continue;
                            }
                            RelationDisposition::FollowAsDependency => {}
                        }

                        if edge.currentness != Currentness::Current {
                            blocked_edge_ids.insert(edge.edge_id.clone());
                            blocked_node_ids.insert(edge.dependency_node_id.clone());
                            issue(
                                &mut local_issues,
                                ProjectionIssueCode::EdgeNotCurrent,
                                &binding.binding_id,
                                Some(&terminal),
                                Some(&edge.edge_id),
                                None,
                                "Dependency edge is stale, revoked, superseded or unknown.",
                            );
                            if let Some(target) = node_map.get(edge.dependency_node_id.as_str()) {
                                for id in &target.identities {
                                    uncertain_dimensions.insert(id.dimension);
                                }
                            } else {
                                uncertain_dimensions.extend(FaultDomainDimension::ALL);
                            }
                            continue;
                        }

                        let Some(target) =
                            active_nodes.get(edge.dependency_node_id.as_str()).copied()
                        else {
                            blocked_edge_ids.insert(edge.edge_id.clone());
                            blocked_node_ids.insert(edge.dependency_node_id.clone());
                            issue(
                                &mut local_issues,
                                ProjectionIssueCode::NodeOutsideSnapshot,
                                &binding.binding_id,
                                Some(&edge.dependency_node_id),
                                Some(&edge.edge_id),
                                None,
                                "Dependency node is outside the selected bitemporal snapshot.",
                            );
                            uncertain_dimensions.extend(FaultDomainDimension::ALL);
                            continue;
                        };
                        if target.currentness != Currentness::Current {
                            blocked_edge_ids.insert(edge.edge_id.clone());
                            blocked_node_ids.insert(target.node_id.clone());
                            issue(
                                &mut local_issues,
                                ProjectionIssueCode::NodeNotCurrent,
                                &binding.binding_id,
                                Some(&target.node_id),
                                Some(&edge.edge_id),
                                None,
                                "Dependency node is stale, revoked, superseded or unknown.",
                            );
                            for id in &target.identities {
                                uncertain_dimensions.insert(id.dimension);
                            }
                            continue;
                        }

                        if path.nodes.contains(&target.node_id) {
                            return Err(ProjectionError::DependencyCycle);
                        }
                        if path.edges.len() >= header.max_depth {
                            issue(
                                &mut local_issues,
                                ProjectionIssueCode::DepthBudgetExceeded,
                                &binding.binding_id,
                                Some(&terminal),
                                Some(&edge.edge_id),
                                None,
                                "Maximum closure depth reached before dependency edge was traversed.",
                            );
                            budget_exceeded = true;
                            uncertain_dimensions.extend(FaultDomainDimension::ALL);
                            continue;
                        }
                        if !discovered_edges.contains(&edge.edge_id)
                            && discovered_edges.len() >= header.max_edges_per_binding
                        {
                            issue(
                                &mut local_issues,
                                ProjectionIssueCode::EdgeBudgetExceeded,
                                &binding.binding_id,
                                Some(&terminal),
                                Some(&edge.edge_id),
                                None,
                                "Unique-edge budget exhausted; closure is incomplete.",
                            );
                            budget_exceeded = true;
                            uncertain_dimensions.extend(FaultDomainDimension::ALL);
                            continue;
                        }

                        discovered_edges.insert(edge.edge_id.clone());
                        let mut next = path.clone();
                        next.nodes.push(target.node_id.clone());
                        next.edges.push(edge.edge_id.clone());
                        push_paths.push(next);
                    }

                    for next in push_paths.into_iter().rev() {
                        stack.push(next);
                    }
                    if budget_exceeded {
                        break 'roots;
                    }
                }
            }
        }

        all_closure_nodes.extend(reached_nodes.iter().cloned());
        all_related_nodes.extend(related_node_ids.iter().cloned());
        all_closure_edges.extend(used_edges.iter().cloned());
        all_correlation_edges.extend(correlation_edges.iter().cloned());
        all_independence_edges.extend(independence_edges.iter().cloned());
        all_blocked_nodes.extend(blocked_node_ids.iter().cloned());
        all_blocked_edges.extend(blocked_edge_ids.iter().cloned());

        let inventories = make_inventories(
            binding,
            &reached_nodes,
            &node_map,
            &coverage_map,
            &uncertain_dimensions,
        )?;

        if inventories.iter().any(|item| {
            !matches!(
                item.completeness,
                CoverageDisposition::Complete | CoverageDisposition::NotApplicable { .. }
            )
        }) {
            issue(
                &mut local_issues,
                ProjectionIssueCode::IncompleteDeclaredCoverage,
                &binding.binding_id,
                None,
                None,
                None,
                "One or more role/dimension inventories are partial or unknown.",
            );
        }

        let local_disposition = disposition_from_issues(&local_issues);
        issues.extend(local_issues);

        let mut role_binding = binding.clone();
        role_binding.root_node_ids.sort();
        binding_projections.push(BindingProjection {
            binding_id: binding.binding_id.clone(),
            role_id: binding.role_id.clone(),
            role_binding,
            closure_node_ids: reached_nodes.into_iter().collect(),
            closure_edge_ids: used_edges.into_iter().collect(),
            correlation_edge_ids: correlation_edges.into_iter().collect(),
            independence_evidence_edge_ids: independence_edges.into_iter().collect(),
            blocked_node_ids: blocked_node_ids.into_iter().collect(),
            blocked_edge_ids: blocked_edge_ids.into_iter().collect(),
            witnesses,
            inventories,
            disposition: if unsupported {
                ProjectionDisposition::Unsupported
            } else if budget_exceeded {
                ProjectionDisposition::BudgetExceeded
            } else {
                local_disposition
            },
        });
    }

    // Keep every exact record referenced by dependency, correlation,
    // independence or blocked-edge evidence. These related records are
    // committed separately and do not become dependency traversal edges.
    let selected_node_ids: BTreeSet<String> = all_closure_nodes
        .union(&all_related_nodes)
        .chain(all_blocked_nodes.iter())
        .cloned()
        .collect();

    // An input snapshot for a bounded projection must be the exact relevant
    // subgraph, not a bag containing silently ignored active nodes.
    let orphaned: Vec<_> = active_nodes
        .keys()
        .filter(|id| !selected_node_ids.contains(**id))
        .copied()
        .collect();
    if !orphaned.is_empty() {
        if binding_projections
            .iter()
            .all(|binding| binding.disposition == ProjectionDisposition::Complete)
        {
            return Err(ProjectionError::OrphanNode);
        }
        // An incomplete/unsupported/budget-limited binding can leave a
        // downstream remainder outside the emitted prefix. Preserve that
        // remainder as an explicit non-PASS issue rather than converting
        // budget exhaustion into a malformed-input error.
        for binding in binding_projections
            .iter_mut()
            .filter(|binding| binding.disposition != ProjectionDisposition::Complete)
        {
            for node_id in &orphaned {
                issues.push(ProjectionIssue {
                    code: ProjectionIssueCode::UnknownDependencyRemainder,
                    binding_id: binding.binding_id.clone(),
                    node_id: Some((*node_id).to_owned()),
                    edge_id: None,
                    dimension: None,
                    detail: "Active graph nodes remain outside the emitted closure prefix because this binding is incomplete, unsupported or budget-limited.".into(),
                });
            }
        }
    }

    let selected_nodes = selected_node_ids
        .iter()
        .filter_map(|id| node_map.get(id.as_str()).map(|node| (*node).clone()))
        .collect::<Vec<_>>();
    let selected_edge_ids: BTreeSet<_> = all_closure_edges
        .union(&all_correlation_edges)
        .cloned()
        .chain(all_independence_edges.iter().cloned())
        .chain(all_blocked_edges.iter().cloned())
        .collect();
    let selected_edges = selected_edge_ids
        .iter()
        .filter_map(|id| edge_map.get(id.as_str()).map(|edge| (*edge).clone()))
        .collect::<Vec<_>>();

    let disposition = disposition_from_issues(&issues);
    Ok(ProjectionReceipt {
        header,
        relation_policy: graph.relation_policy.clone(),
        disposition,
        bindings: binding_projections,
        selected_nodes,
        selected_edges,
        issues,
        source_authentication_performed: false,
        cut_set_analysis_performed: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::content_address::Sha256Digest;
    use crate::witness_dag::{CircuitContext, CircuitError, WitnessCircuit};

    fn d(c: char) -> String {
        std::iter::repeat_n(c, 64).collect()
    }

    fn evidence(id: &str, c: char) -> SourceEvidence {
        SourceEvidence {
            id: id.into(),
            sha256: d(c),
            registry_id: "lexnet-registry".into(),
            registry_version: "v1".into(),
            record_version: "1".into(),
        }
    }

    fn interval() -> TimeInterval {
        TimeInterval {
            from_unix: 0,
            until_unix_exclusive: None,
        }
    }

    fn header() -> SnapshotHeader {
        SnapshotHeader {
            schema_id: SCHEMA_ID.into(),
            schema_version: SCHEMA_VERSION.into(),
            graph_id: "graph-1".into(),
            graph_schema_version: "lexnet-030-v1".into(),
            graph_snapshot_id: "snapshot-1".into(),
            graph_snapshot_sha256: d('a'),
            source_registry_id: "lexnet-registry".into(),
            source_registry_version: "v1".into(),
            claim_id: "claim-1".into(),
            profile_id: "profile-1".into(),
            profile_version: "1".into(),
            profile_sha256: d('b'),
            subject_id: "subject-1".into(),
            subject_sha256: d('c'),
            policy_sha256: d('d'),
            relation_policy_sha256: d('e'),
            snapshot_transaction_time_unix: 100,
            as_of_valid_time_unix: 100,
            time_quality: TimeQuality::Exact,
            closure_policy_id: "closure-policy-1".into(),
            closure_policy_version: "1".into(),
            disclosure_mode: DisclosureMode::OpaqueCommitments,
            max_depth: 32,
            max_nodes_per_binding: 100,
            max_edges_per_binding: 100,
            max_witnesses_per_binding: 1000,
        }
    }

    fn node(id: &str, dim: FaultDomainDimension, identity: char) -> DependencyNode {
        DependencyNode {
            node_id: id.into(),
            node_type: "lexnet:evidence-source".into(),
            identities: vec![CanonicalIdentity {
                dimension: dim,
                identity_sha256: d(identity),
            }],
            effect: DependencyEffect::ClaimCritical,
            currentness: Currentness::Current,
            valid_time: interval(),
            recorded_time: interval(),
            source_evidence: vec![evidence(&format!("source-{id}"), 'f')],
        }
    }

    fn edge(id: &str, dependent: &str, dependency: &str) -> DependencyEdge {
        DependencyEdge {
            edge_id: id.into(),
            edge_version: "1".into(),
            dependent_node_id: dependent.into(),
            dependency_node_id: dependency.into(),
            relation: RelationKind::DerivedFrom,
            currentness: Currentness::Current,
            valid_time: interval(),
            recorded_time: interval(),
            source_evidence: vec![evidence(&format!("edge-{id}"), '9')],
        }
    }

    fn binding() -> RoleBinding {
        RoleBinding {
            binding_id: "binding-a".into(),
            role_id: "verifier-a".into(),
            root_node_ids: vec!["root".into()],
            currentness: Currentness::Current,
            valid_time: interval(),
            recorded_time: interval(),
            source_evidence: vec![evidence("binding-source", '8')],
        }
    }

    fn graph(nodes: Vec<DependencyNode>, edges: Vec<DependencyEdge>) -> GraphSnapshot {
        let binding = binding();
        let used_dimensions: BTreeSet<_> = nodes
            .iter()
            .flat_map(|node| node.identities.iter().map(|identity| identity.dimension))
            .collect();
        let coverage = FaultDomainDimension::ALL
            .into_iter()
            .map(|dimension| RoleDimensionCoverage {
                binding_id: binding.binding_id.clone(),
                dimension,
                disposition: if used_dimensions.contains(&dimension) {
                    CoverageDisposition::Complete
                } else {
                    CoverageDisposition::NotApplicable {
                        rationale: "Excluded by this exact claim profile.".into(),
                    }
                },
            })
            .collect();
        let relation_policy = RelationPolicy {
            policy_id: "lexnet-relation-policy-1".into(),
            version: "1".into(),
            sha256: d('e'),
            rules: RelationKind::ALL
                .into_iter()
                .map(|relation| RelationRule {
                    relation,
                    disposition: match relation {
                        RelationKind::PotentiallyCorrelated => RelationDisposition::CorrelationOnly,
                        RelationKind::IndependenceEstablishedForProfile => {
                            RelationDisposition::IndependenceEvidence
                        }
                        RelationKind::DependencyUnknown => RelationDisposition::Unknown,
                        _ => RelationDisposition::FollowAsDependency,
                    },
                })
                .collect(),
        };
        GraphSnapshot {
            header: header(),
            relation_policy,
            role_bindings: vec![binding],
            nodes,
            edges,
            coverage,
        }
    }

    struct ProjectionTestDigest;

    impl Sha256Digest for ProjectionTestDigest {
        fn sha256(&self, bytes: &[u8]) -> [u8; 32] {
            let mut output = [0u8; 32];
            for (index, byte) in bytes.iter().enumerate() {
                let slot = index % 32;
                output[slot] = output[slot]
                    .wrapping_mul(33)
                    .wrapping_add(*byte)
                    .wrapping_add(index as u8);
            }
            output
        }
    }

    fn align_test_policy_header(receipt: &mut ProjectionReceipt) {
        receipt.header.relation_policy_sha256 = receipt.relation_policy.sha256.clone();
    }

    fn witness_context(receipt: &ProjectionReceipt, binding_id: &str) -> CircuitContext {
        let binding = receipt
            .bindings
            .iter()
            .find(|item| item.binding_id == binding_id)
            .expect("test binding exists");
        CircuitContext {
            binding_id: binding_id.into(),
            snapshot_header_sha256: d('1'),
            role_binding_sha256: d('2'),
            role_root_node_ids: binding.role_binding.root_node_ids.clone(),
            graph_snapshot_sha256: receipt.header.graph_snapshot_sha256.clone(),
            relation_policy_sha256: receipt.relation_policy.sha256.clone(),
            relation_policy_record_sha256: d('3'),
            projection_records_sha256: d('4'),
            as_of_valid_time_unix: receipt.header.as_of_valid_time_unix,
            snapshot_transaction_time_unix: receipt.header.snapshot_transaction_time_unix,
        }
    }

    #[test]
    fn owner_projection_receipt_builds_exact_scoped_witness_circuit() {
        let mut receipt = project(&graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("branch-a", FaultDomainDimension::Runtime, '2'),
                node("branch-b", FaultDomainDimension::TrustRoot, '3'),
                node("sink", FaultDomainDimension::ExecutionProvider, '4'),
            ],
            vec![
                edge("e-root-a", "root", "branch-a"),
                edge("e-root-b", "root", "branch-b"),
                edge("e-a-sink", "branch-a", "sink"),
                edge("e-b-sink", "branch-b", "sink"),
            ],
        ))
        .unwrap();
        align_test_policy_header(&mut receipt);

        let circuit = WitnessCircuit::build_from_projection_with_digest(
            &receipt,
            "binding-a",
            &ProjectionTestDigest,
        )
        .unwrap();

        assert_eq!(
            circuit.represented_path_count("root", "sink").unwrap(),
            crate::witness_dag::PathCount {
                value: 2,
                overflowed: false
            },
        );
        let expanded = circuit.expand("root", "sink", 8).unwrap();
        assert!(!expanded.truncated);
        let actual: BTreeSet<_> = expanded
            .paths
            .iter()
            .map(|path| (path.ordered_node_ids.clone(), path.ordered_edge_ids.clone()))
            .collect();
        let expected: BTreeSet<_> = receipt.bindings[0]
            .witnesses
            .iter()
            .filter(|witness| witness.terminal_node_id == "sink")
            .map(|witness| {
                (
                    witness.ordered_node_ids.clone(),
                    witness.ordered_edge_ids.clone(),
                )
            })
            .collect();
        assert_eq!(actual, expected);
        assert_eq!(receipt.bindings[0].role_binding.root_node_ids, vec!["root"]);
        assert_eq!(
            receipt.relation_policy.sha256,
            receipt.header.relation_policy_sha256
        );
        assert!(!receipt.source_authentication_performed);
    }

    #[test]
    fn changing_selected_node_record_rebinds_scope_without_changing_path_structure() {
        let mut receipt = project(&graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e1", "root", "source")],
        ))
        .unwrap();
        align_test_policy_header(&mut receipt);

        let first = WitnessCircuit::build_from_projection_with_digest(
            &receipt,
            "binding-a",
            &ProjectionTestDigest,
        )
        .unwrap();

        let mut changed = receipt.clone();
        changed
            .selected_nodes
            .iter_mut()
            .find(|item| item.node_id == "source")
            .unwrap()
            .node_type = "lexnet:changed-source-type".into();

        let second = WitnessCircuit::build_from_projection_with_digest(
            &changed,
            "binding-a",
            &ProjectionTestDigest,
        )
        .unwrap();

        assert_eq!(first.expression_nodes(), second.expression_nodes());
        let first_scope = first
            .content_addressed(&ProjectionTestDigest)
            .unwrap()
            .scope_id();
        let second_scope = second
            .content_addressed(&ProjectionTestDigest)
            .unwrap()
            .scope_id();
        assert_ne!(first_scope, second_scope);
    }

    #[test]
    fn circuit_adapter_rejects_incomplete_owner_projection() {
        let mut g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("branch-a", FaultDomainDimension::Runtime, '2'),
                node("branch-b", FaultDomainDimension::TrustRoot, '3'),
            ],
            vec![
                edge("e-root-a", "root", "branch-a"),
                edge("e-root-b", "root", "branch-b"),
            ],
        );
        g.header.max_witnesses_per_binding = 1;
        let mut receipt = project(&g).unwrap();
        align_test_policy_header(&mut receipt);
        assert_ne!(
            receipt.bindings[0].disposition,
            ProjectionDisposition::Complete
        );

        assert_eq!(
            WitnessCircuit::build_from_projection_with_digest(
                &receipt,
                "binding-a",
                &ProjectionTestDigest,
            ),
            Err(CircuitError::ProjectionIncomplete),
        );
    }

    #[test]
    fn circuit_adapter_rejects_relation_policy_laundering() {
        let mut receipt = project(&graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e1", "root", "source")],
        ))
        .unwrap();
        align_test_policy_header(&mut receipt);
        let rule = receipt
            .relation_policy
            .rules
            .iter_mut()
            .find(|rule| rule.relation == RelationKind::DerivedFrom)
            .unwrap();
        rule.disposition = RelationDisposition::CorrelationOnly;

        assert_eq!(
            WitnessCircuit::build_from_projection_with_digest(
                &receipt,
                "binding-a",
                &ProjectionTestDigest,
            ),
            Err(CircuitError::ProjectionRelationNotAdmitted),
        );
    }

    #[test]
    fn circuit_adapter_rejects_owner_policy_digest_header_mismatch() {
        let mut receipt = project(&graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e1", "root", "source")],
        ))
        .unwrap();
        receipt.header.relation_policy_sha256 = d('f');

        assert_eq!(
            WitnessCircuit::build_from_projection_with_digest(
                &receipt,
                "binding-a",
                &ProjectionTestDigest,
            ),
            Err(CircuitError::InvalidProjectionCommitment),
        );
    }

    #[test]
    fn circuit_adapter_rejects_snapshot_and_role_scope_mismatches() {
        let receipt = project(&graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e1", "root", "source")],
        ))
        .unwrap();
        let mut wrong_snapshot = witness_context(&receipt, "binding-a");
        wrong_snapshot.as_of_valid_time_unix += 1;
        assert_eq!(
            WitnessCircuit::build_from_projection(&receipt, "binding-a", wrong_snapshot),
            Err(CircuitError::ProjectionContextMismatch),
        );

        let mut wrong_roots = witness_context(&receipt, "binding-a");
        wrong_roots.role_root_node_ids = vec!["source".into()];
        assert_eq!(
            WitnessCircuit::build_from_projection(&receipt, "binding-a", wrong_roots),
            Err(CircuitError::RoleRootSetMismatch),
        );
    }

    #[test]
    fn duplicate_role_binding_roots_are_rejected_by_owner() {
        let mut g = graph(
            vec![node("root", FaultDomainDimension::EvaluatorIdentity, '1')],
            vec![],
        );
        g.role_bindings[0].root_node_ids.push("root".into());
        assert_eq!(project(&g), Err(ProjectionError::DuplicateRoot));
    }

    #[test]
    fn exports_exact_root_to_source_path_and_source_records() {
        let receipt = project(&graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e1", "root", "source")],
        ))
        .unwrap();
        assert_eq!(receipt.disposition, ProjectionDisposition::Complete);
        let witness = receipt.bindings[0]
            .witnesses
            .iter()
            .find(|w| w.terminal_node_id == "source")
            .unwrap();
        assert_eq!(witness.ordered_node_ids, vec!["root", "source"]);
        assert_eq!(witness.ordered_edge_ids, vec!["e1"]);
        assert!(witness.source_evidence.iter().any(|e| e.id == "edge-e1"));
        assert!(
            witness
                .source_evidence
                .iter()
                .any(|e| e.id == "source-source")
        );
        assert!(!receipt.source_authentication_performed);
    }

    #[test]
    fn multiple_identities_in_one_dimension_survive_without_composite_digest() {
        let mut source_b = node("source-b", FaultDomainDimension::TrustRoot, '3');
        source_b.identities.push(CanonicalIdentity {
            dimension: FaultDomainDimension::ExecutionProvider,
            identity_sha256: d('4'),
        });
        let mut source_a = node("source-a", FaultDomainDimension::TrustRoot, '2');
        source_a.identities.push(CanonicalIdentity {
            dimension: FaultDomainDimension::ExecutionProvider,
            identity_sha256: d('5'),
        });
        let g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                source_a,
                source_b,
            ],
            vec![
                edge("e-a", "root", "source-a"),
                edge("e-b", "root", "source-b"),
            ],
        );

        let receipt = project(&g).unwrap();
        let inventory = receipt.bindings[0]
            .inventories
            .iter()
            .find(|i| i.dimension == FaultDomainDimension::ExecutionProvider)
            .unwrap();
        assert_eq!(inventory.identities.len(), 2);
    }

    #[test]
    fn alias_paths_remain_visible_but_identity_is_deduplicated() {
        let g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("alias-a", FaultDomainDimension::Runtime, '2'),
                node("alias-b", FaultDomainDimension::Runtime, '2'),
            ],
            vec![
                edge("e-a", "root", "alias-a"),
                edge("e-b", "root", "alias-b"),
            ],
        );
        let receipt = project(&g).unwrap();
        let runtime = receipt.bindings[0]
            .inventories
            .iter()
            .find(|i| i.dimension == FaultDomainDimension::Runtime)
            .unwrap();
        assert_eq!(runtime.identities.len(), 1);
        assert_eq!(runtime.identities[0].source_node_ids.len(), 2);
        let paths = receipt.bindings[0]
            .witnesses
            .iter()
            .filter(|w| w.terminal_node_id.starts_with("alias-"))
            .count();
        assert_eq!(paths, 2);
    }

    #[test]
    fn same_digest_in_different_dimensions_remains_distinct() {
        let mut g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e1", "root", "source")],
        );
        let s = g.nodes.iter_mut().find(|n| n.node_id == "source").unwrap();
        s.identities.push(CanonicalIdentity {
            dimension: FaultDomainDimension::Runtime,
            identity_sha256: d('2'),
        });
        g.coverage
            .iter_mut()
            .find(|item| item.dimension == FaultDomainDimension::Runtime)
            .unwrap()
            .disposition = CoverageDisposition::Complete;

        let receipt = project(&g).unwrap();
        let a = receipt.bindings[0]
            .inventories
            .iter()
            .find(|i| i.dimension == FaultDomainDimension::TrustRoot)
            .unwrap();
        let b = receipt.bindings[0]
            .inventories
            .iter()
            .find(|i| i.dimension == FaultDomainDimension::Runtime)
            .unwrap();
        assert_eq!(
            a.identities[0].identity_sha256,
            b.identities[0].identity_sha256
        );
    }

    #[test]
    fn known_identity_plus_unknown_remainder_cannot_pass() {
        let mut g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e1", "root", "source")],
        );
        g.coverage
            .iter_mut()
            .find(|item| item.dimension == FaultDomainDimension::TrustRoot)
            .unwrap()
            .disposition = CoverageDisposition::PartialKnownWithUnknownRemainder {
            rationale: "Unresolved upstream trust-root relationship.".into(),
        };
        let receipt = project(&g).unwrap();
        assert_eq!(receipt.disposition, ProjectionDisposition::Incomplete);
        let inv = receipt.bindings[0]
            .inventories
            .iter()
            .find(|i| i.dimension == FaultDomainDimension::TrustRoot)
            .unwrap();
        assert!(matches!(
            inv.completeness,
            CoverageDisposition::PartialKnownWithUnknownRemainder { .. }
        ));
        assert_eq!(inv.identities.len(), 1);
    }

    #[test]
    fn stale_dependency_edge_is_reported_and_inventory_abstains() {
        let mut e = edge("e1", "root", "source");
        e.currentness = Currentness::Stale;
        let g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![e],
        );

        let receipt = project(&g).unwrap();
        assert_eq!(receipt.disposition, ProjectionDisposition::Incomplete);
        assert!(
            receipt
                .issues
                .iter()
                .any(|i| i.code == ProjectionIssueCode::EdgeNotCurrent)
        );
        assert_eq!(receipt.bindings[0].blocked_node_ids, vec!["source"]);
        assert_eq!(receipt.bindings[0].blocked_edge_ids, vec!["e1"]);
        assert!(receipt.selected_edges.iter().any(|e| e.edge_id == "e1"));
    }

    #[test]
    fn bitemporal_selection_uses_both_valid_and_transaction_time() {
        let mut old = edge("old", "root", "old-source");
        old.valid_time.until_unix_exclusive = Some(50);
        let mut old_source = node("old-source", FaultDomainDimension::TrustRoot, '2');
        old_source.valid_time.until_unix_exclusive = Some(50);
        let mut g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                old_source,
                node("new-source", FaultDomainDimension::TrustRoot, '3'),
            ],
            vec![old, edge("new", "root", "new-source")],
        );
        g.header.as_of_valid_time_unix = 100;
        g.header.snapshot_transaction_time_unix = 100;

        let receipt = project(&g).unwrap();
        let inv = receipt.bindings[0]
            .inventories
            .iter()
            .find(|i| i.dimension == FaultDomainDimension::TrustRoot)
            .unwrap();
        assert_eq!(inv.identities.len(), 1);
        assert_eq!(inv.identities[0].identity_sha256, d('3'));
    }

    #[test]
    fn unknown_relation_policy_downgrades_coverage() {
        let mut e = edge("e1", "root", "source");
        e.relation = RelationKind::DependencyUnknown;
        let g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![e],
        );
        let receipt = project(&g).unwrap();
        assert_eq!(receipt.disposition, ProjectionDisposition::Incomplete);
        assert!(
            receipt
                .issues
                .iter()
                .any(|i| i.code == ProjectionIssueCode::UnknownRelation)
        );
    }

    #[test]
    fn correlation_edge_is_not_silently_traversed_as_a_dependency() {
        let mut e = edge("e1", "root", "source");
        e.relation = RelationKind::PotentiallyCorrelated;
        let mut g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![e],
        );
        g.coverage
            .iter_mut()
            .find(|item| item.dimension == FaultDomainDimension::TrustRoot)
            .unwrap()
            .disposition = CoverageDisposition::NotApplicable {
            rationale: "Correlation-only edges are not dependency closure.".into(),
        };
        let receipt = project(&g).unwrap();
        assert_eq!(receipt.disposition, ProjectionDisposition::Complete);
        assert!(
            receipt.bindings[0]
                .closure_node_ids
                .contains(&"root".into())
        );
        assert!(
            !receipt.bindings[0]
                .closure_node_ids
                .contains(&"source".into())
        );
        assert_eq!(receipt.bindings[0].correlation_edge_ids, vec!["e1"]);
        assert!(
            receipt
                .selected_edges
                .iter()
                .any(|edge| edge.edge_id == "e1")
        );
        assert!(
            receipt
                .selected_nodes
                .iter()
                .any(|node| node.node_id == "source")
        );
    }

    #[test]
    fn current_correlation_edge_to_expired_node_is_incomplete() {
        let mut expired = node("source", FaultDomainDimension::TrustRoot, '2');
        expired.valid_time.until_unix_exclusive = Some(50);
        let mut e = edge("e1", "root", "source");
        e.relation = RelationKind::PotentiallyCorrelated;
        let mut g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                expired,
            ],
            vec![e],
        );
        g.coverage
            .iter_mut()
            .find(|item| item.dimension == FaultDomainDimension::TrustRoot)
            .unwrap()
            .disposition = CoverageDisposition::NotApplicable {
            rationale: "Correlation target is not an active dependency.".into(),
        };
        let receipt = project(&g).unwrap();
        assert_eq!(receipt.disposition, ProjectionDisposition::Incomplete);
        assert_eq!(receipt.bindings[0].blocked_edge_ids, vec!["e1"]);
        assert_eq!(receipt.bindings[0].blocked_node_ids, vec!["source"]);
        assert!(
            receipt
                .selected_edges
                .iter()
                .any(|edge| edge.edge_id == "e1")
        );
    }

    #[test]
    fn cycle_and_dangling_edges_fail_closed() {
        let g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e1", "root", "source"), edge("e2", "source", "root")],
        );
        assert_eq!(project(&g), Err(ProjectionError::DependencyCycle));

        let mut bad = graph(
            vec![node("root", FaultDomainDimension::EvaluatorIdentity, '1')],
            vec![],
        );
        bad.edges.push(edge("missing", "root", "absent"));
        assert_eq!(project(&bad), Err(ProjectionError::DanglingEdge));
    }

    #[test]
    fn witness_budget_never_publishes_complete_inventory() {
        let mut root = node("root", FaultDomainDimension::EvaluatorIdentity, '1');
        root.identities.push(CanonicalIdentity {
            dimension: FaultDomainDimension::Runtime,
            identity_sha256: d('6'),
        });
        let mut g = graph(
            vec![
                root,
                node("a", FaultDomainDimension::Runtime, '2'),
                node("b", FaultDomainDimension::Runtime, '3'),
            ],
            vec![edge("e-a", "root", "a"), edge("e-b", "root", "b")],
        );

        g.header.max_witnesses_per_binding = 1;
        let receipt = project(&g).unwrap();
        assert_eq!(receipt.disposition, ProjectionDisposition::BudgetExceeded);
        assert_eq!(receipt.bindings[0].closure_node_ids, vec!["root"]);
        assert_eq!(receipt.bindings[0].witnesses.len(), 1);
        assert!(
            receipt
                .issues
                .iter()
                .any(|issue| issue.code == ProjectionIssueCode::UnknownDependencyRemainder)
        );
        let inv = receipt.bindings[0]
            .inventories
            .iter()
            .find(|i| i.dimension == FaultDomainDimension::Runtime)
            .unwrap();
        assert!(matches!(
            inv.completeness,
            CoverageDisposition::PartialKnownWithUnknownRemainder { .. }
        ));
    }

    #[test]
    fn input_order_does_not_change_projection_semantics() {
        let mut g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("a", FaultDomainDimension::Runtime, '2'),
                node("b", FaultDomainDimension::TrustRoot, '3'),
            ],
            vec![edge("e-a", "root", "a"), edge("e-b", "root", "b")],
        );

        let first = project(&g).unwrap();
        g.nodes.reverse();
        g.edges.reverse();
        g.role_bindings.reverse();
        g.coverage.reverse();
        let second = project(&g).unwrap();
        assert_eq!(first, second);
    }

    #[test]
    fn bounded_or_unknown_time_cannot_produce_complete_projection() {
        let mut g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e1", "root", "source")],
        );
        g.header.time_quality = TimeQuality::Bounded;
        let receipt = project(&g).unwrap();
        assert_eq!(receipt.disposition, ProjectionDisposition::Incomplete);
        assert_eq!(
            receipt.bindings[0].disposition,
            ProjectionDisposition::Incomplete
        );
        assert!(
            receipt
                .issues
                .iter()
                .any(|issue| issue.code == ProjectionIssueCode::UnknownTimeQuality)
        );
    }

    #[test]
    fn unsupported_relation_is_retained_but_never_promoted() {
        let mut e = edge("e1", "root", "source");
        e.relation = RelationKind::MirrorOrRepublish;
        let mut g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("source", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![e],
        );
        g.relation_policy
            .rules
            .iter_mut()
            .find(|rule| rule.relation == RelationKind::MirrorOrRepublish)
            .unwrap()
            .disposition = RelationDisposition::Unsupported;
        g.header.relation_policy_sha256 = d('6');
        g.relation_policy.sha256 = d('6');
        let receipt = project(&g).unwrap();
        assert_eq!(receipt.disposition, ProjectionDisposition::Unsupported);
        assert!(
            receipt.bindings[0]
                .blocked_edge_ids
                .contains(&"e1".to_owned())
        );
        assert!(
            receipt
                .selected_edges
                .iter()
                .any(|edge| edge.edge_id == "e1")
        );
    }

    #[test]
    fn unreferenced_node_fails_when_projection_is_otherwise_complete() {
        let mut orphan = node("orphan", FaultDomainDimension::TrustRoot, '2');
        orphan.identities.clear();
        let g = graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                orphan,
            ],
            vec![],
        );
        assert_eq!(project(&g), Err(ProjectionError::OrphanNode));
    }

    #[test]
    fn input_budget_limits_reject_unbounded_policy_before_walk() {
        let mut g = graph(
            vec![node("root", FaultDomainDimension::EvaluatorIdentity, '1')],
            vec![],
        );
        g.header.max_depth = 4_097;
        assert_eq!(project(&g), Err(ProjectionError::InputGraphTooLarge));
    }

    #[test]
    fn owner_projection_never_promotes_ten_thousand_adversarial_mutations_to_complete() {
        fn next(state: &mut u64) -> u64 {
            *state ^= *state << 13;
            *state ^= *state >> 7;
            *state ^= *state << 17;
            *state
        }

        let mut state = 0xD1B5_4A32_D192_ED03_u64;
        for case_index in 0..10_000usize {
            let mutation = case_index % 32;
            let noise = next(&mut state);
            let mut g = graph(
                vec![
                    node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                    node("source", FaultDomainDimension::TrustRoot, '2'),
                ],
                vec![edge("e1", "root", "source")],
            );

            match mutation {
                0..=3 => {
                    g.nodes[1].currentness = [
                        Currentness::Stale,
                        Currentness::Revoked,
                        Currentness::Superseded,
                        Currentness::Unknown,
                    ][mutation];
                }
                4..=7 => {
                    g.edges[0].currentness = [
                        Currentness::Stale,
                        Currentness::Revoked,
                        Currentness::Superseded,
                        Currentness::Unknown,
                    ][mutation - 4];
                }
                8 => g.header.time_quality = TimeQuality::Bounded,
                9 => g.header.time_quality = TimeQuality::Unknown,
                10 => g.edges[0].relation = RelationKind::DependencyUnknown,
                11 => {
                    g.relation_policy
                        .rules
                        .iter_mut()
                        .find(|rule| rule.relation == RelationKind::DerivedFrom)
                        .unwrap()
                        .disposition = RelationDisposition::Unknown;
                }
                12 => {
                    g.relation_policy
                        .rules
                        .iter_mut()
                        .find(|rule| rule.relation == RelationKind::DerivedFrom)
                        .unwrap()
                        .disposition = RelationDisposition::Unsupported;
                }
                13 => {
                    g.coverage
                        .iter_mut()
                        .find(|item| item.dimension == FaultDomainDimension::TrustRoot)
                        .unwrap()
                        .disposition = CoverageDisposition::PartialKnownWithUnknownRemainder {
                        rationale: format!("generated unresolved remainder {noise}"),
                    };
                }
                14 => {
                    g.coverage
                        .iter_mut()
                        .find(|item| item.dimension == FaultDomainDimension::TrustRoot)
                        .unwrap()
                        .disposition = CoverageDisposition::Unknown {
                        rationale: format!("generated unknown coverage {noise}"),
                    };
                }
                15 => g.nodes[1].valid_time.until_unix_exclusive = Some(100),
                16 => g.edges[0].valid_time.until_unix_exclusive = Some(100),
                17 => g.nodes[1].recorded_time.until_unix_exclusive = Some(100),
                18 => g.edges[0].recorded_time.until_unix_exclusive = Some(100),
                19 => g.nodes[1].source_evidence.clear(),
                20 => g.edges[0].source_evidence.clear(),
                21 => g.header.max_witnesses_per_binding = 0,
                22 => g.header.max_depth = 0,
                23 => g.edges.push(edge("cycle", "source", "root")),
                24 => g.edges.push(edge("dangling", "root", "missing")),
                25 => g.role_bindings[0].currentness = Currentness::Revoked,
                26 => g.role_bindings[0].valid_time.until_unix_exclusive = Some(100),
                27 => g.role_bindings[0].recorded_time.until_unix_exclusive = Some(100),
                28 => g.role_bindings[0].root_node_ids.push("root".into()),
                29 => g.relation_policy.sha256 = d('f'),
                30 => g.header.relation_policy_sha256 = d('f'),
                31 => {
                    g.relation_policy
                        .rules
                        .iter_mut()
                        .find(|rule| rule.relation == RelationKind::DerivedFrom)
                        .unwrap()
                        .disposition = RelationDisposition::CorrelationOnly;
                }
                _ => unreachable!(),
            }

            match project(&g) {
                Err(_) => {}
                Ok(receipt) => {
                    assert_ne!(
                        receipt.disposition,
                        ProjectionDisposition::Complete,
                        "mutation case {case_index} ({mutation}) reached top-level Complete"
                    );
                    assert!(
                        receipt.bindings.iter().all(|binding| {
                            binding.disposition != ProjectionDisposition::Complete
                        }),
                        "mutation case {case_index} ({mutation}) retained a Complete binding"
                    );
                }
            }
        }
    }

    struct CircuitTestDigest;

    impl crate::content_address::Sha256Digest for CircuitTestDigest {
        fn sha256(&self, bytes: &[u8]) -> [u8; 32] {
            let mut lanes = [
                0xcbf2_9ce4_8422_2325_u64,
                0x9e37_79b9_7f4a_7c15_u64,
                0x6a09_e667_f3bc_c908_u64,
                0xbb67_ae85_84ca_a73b_u64,
            ];
            for (index, byte) in bytes.iter().enumerate() {
                let lane = index % lanes.len();
                lanes[lane] ^= u64::from(*byte) + (index as u64).rotate_left(17);
                lanes[lane] = lanes[lane]
                    .wrapping_mul(0x100_0000_01b3)
                    .rotate_left(((index % 63) + 1) as u32);
            }
            let mut output = [0u8; 32];
            for (index, lane) in lanes.into_iter().enumerate() {
                output[index * 8..(index + 1) * 8].copy_from_slice(&lane.to_be_bytes());
            }
            output
        }
    }

    #[test]
    fn compressed_circuit_from_owner_receipt_matches_every_explicit_witness() {
        let receipt = project(&graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("left", FaultDomainDimension::Runtime, '2'),
                node("right", FaultDomainDimension::TrustRoot, '3'),
                node("shared", FaultDomainDimension::ExecutionProvider, '4'),
                node("leaf", FaultDomainDimension::RepositoryControl, '5'),
            ],
            vec![
                edge("e-root-left", "root", "left"),
                edge("e-root-right", "root", "right"),
                edge("e-left-shared", "left", "shared"),
                edge("e-right-shared", "right", "shared"),
                edge("e-shared-leaf", "shared", "leaf"),
            ],
        ))
        .unwrap();

        let binding = receipt
            .bindings
            .iter()
            .find(|item| item.binding_id == "binding-a")
            .unwrap();
        assert_eq!(binding.disposition, ProjectionDisposition::Complete);

        let circuit = crate::witness_dag::WitnessCircuit::build_from_projection_with_digest(
            &receipt,
            "binding-a",
            &CircuitTestDigest,
        )
        .unwrap();

        assert_eq!(
            circuit.represented_path_count("root", "leaf").unwrap(),
            crate::witness_dag::PathCount {
                value: 2,
                overflowed: false
            }
        );

        for terminal in &binding.closure_node_ids {
            let expected: BTreeSet<_> = binding
                .witnesses
                .iter()
                .filter(|witness| witness.terminal_node_id == *terminal)
                .map(|witness| {
                    (
                        witness.ordered_node_ids.clone(),
                        witness.ordered_edge_ids.clone(),
                    )
                })
                .collect();

            let expansion = circuit.expand("root", terminal, 256).unwrap();
            assert!(!expansion.truncated, "unexpected truncation for {terminal}");
            let actual: BTreeSet<_> = expansion
                .paths
                .iter()
                .map(|path| (path.ordered_node_ids.clone(), path.ordered_edge_ids.clone()))
                .collect();
            assert_eq!(actual, expected, "path mismatch for {terminal}");
        }

        let addressed = circuit.content_addressed(&CircuitTestDigest).unwrap();
        let reference = addressed.terminal_reference("root", "leaf").unwrap();
        assert_eq!(
            reference.expression_id(),
            addressed.terminal_content_id("root", "leaf").unwrap()
        );
    }

    #[test]
    fn compressed_circuit_rejects_incomplete_owner_binding() {
        let receipt = project(&graph(
            vec![node("root", FaultDomainDimension::EvaluatorIdentity, '1')],
            vec![],
        ))
        .unwrap();
        let context = crate::record_commitment::circuit_context_from_projection(
            &receipt,
            "binding-a",
            &CircuitTestDigest,
        )
        .unwrap();
        let mut incomplete = receipt.clone();
        incomplete.bindings[0].disposition = ProjectionDisposition::Incomplete;

        assert_eq!(
            crate::witness_dag::WitnessCircuit::build_from_projection(
                &incomplete,
                "binding-a",
                context,
            ),
            Err(crate::witness_dag::CircuitError::ProjectionIncomplete)
        );
    }

    #[test]
    fn compressed_circuit_rejects_role_root_mismatch_in_owner_receipt() {
        let receipt = project(&graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("leaf", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e-root-leaf", "root", "leaf")],
        ))
        .unwrap();
        let context = crate::record_commitment::circuit_context_from_projection(
            &receipt,
            "binding-a",
            &CircuitTestDigest,
        )
        .unwrap();
        let mut mismatched = receipt.clone();
        mismatched.bindings[0].role_binding.root_node_ids = vec!["leaf".into()];

        assert_eq!(
            crate::witness_dag::WitnessCircuit::build_from_projection(
                &mismatched,
                "binding-a",
                context,
            ),
            Err(crate::witness_dag::CircuitError::RoleRootSetMismatch)
        );
    }

    #[test]
    fn compressed_circuit_rejects_unreachable_nodes_in_declared_closure() {
        let receipt = project(&graph(
            vec![
                node("root", FaultDomainDimension::EvaluatorIdentity, '1'),
                node("leaf", FaultDomainDimension::TrustRoot, '2'),
            ],
            vec![edge("e-root-leaf", "root", "leaf")],
        ))
        .unwrap();
        let context = crate::record_commitment::circuit_context_from_projection(
            &receipt,
            "binding-a",
            &CircuitTestDigest,
        )
        .unwrap();
        let mut inconsistent = receipt.clone();
        inconsistent.bindings[0]
            .closure_node_ids
            .push("unreachable".into());
        inconsistent
            .selected_nodes
            .push(node("unreachable", FaultDomainDimension::Runtime, '6'));

        assert_eq!(
            crate::witness_dag::WitnessCircuit::build_from_projection(
                &inconsistent,
                "binding-a",
                context,
            ),
            Err(crate::witness_dag::CircuitError::ProjectionRecordMismatch)
        );
    }

    #[test]
    fn source_authentication_and_cut_sets_are_explicitly_not_performed() {
        let g = graph(
            vec![node("root", FaultDomainDimension::EvaluatorIdentity, '1')],
            vec![],
        );
        let receipt = project(&g).unwrap();
        assert!(!receipt.source_authentication_performed);
        assert!(!receipt.cut_set_analysis_performed);
    }
}
