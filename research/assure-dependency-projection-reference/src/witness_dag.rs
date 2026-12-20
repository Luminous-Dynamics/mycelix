//! Compressed root-bound witness DAG prototype (ASSURE projection v0.2 research).
//!
//! The circuit represents exact path families without materializing every
//! concrete path. It is a structural provenance object only: Choice does not
//! imply statistical independence, and this module does not authenticate
//! selected graph records.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

pub type ExprId = u64;

#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum ExprNode {
    Root {
        binding_id: String,
        root_node_id: String,
        graph_snapshot_sha256: String,
        relation_policy_sha256: String,
        as_of_valid_time_unix: u64,
        snapshot_transaction_time_unix: u64,
    },
    Extend {
        parent: ExprId,
        edge_id: String,
        edge_version: String,
        target_node_id: String,
    },
    Choice {
        alternatives: Vec<ExprId>,
    },
}

#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct InputEdge {
    pub edge_id: String,
    pub edge_version: String,
    pub dependent_node_id: String,
    pub dependency_node_id: String,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ConcretePath {
    pub binding_id: String,
    pub root_node_id: String,
    pub ordered_node_ids: Vec<String>,
    pub ordered_edge_ids: Vec<String>,
    pub ordered_edge_versions: Vec<String>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PathCount {
    /// Saturates at u128::MAX. Check overflowed before treating value as exact.
    pub value: u128,
    pub overflowed: bool,
}

impl PathCount {
    fn one() -> Self {
        Self {
            value: 1,
            overflowed: false,
        }
    }

    fn add(self, other: Self) -> Self {
        match self.value.checked_add(other.value) {
            Some(value) => Self {
                value,
                overflowed: self.overflowed || other.overflowed,
            },
            None => Self {
                value: u128::MAX,
                overflowed: true,
            },
        }
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Expansion {
    pub paths: Vec<ConcretePath>,
    /// True means at least one represented path was not materialized.
    pub truncated: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CircuitError {
    InvalidIdentifier,
    EmptyTopology,
    DuplicateNode,
    DuplicateEdge,
    InvalidContextDigest,
    ProjectionBindingNotFound,
    ProjectionIncomplete,
    ProjectionContextMismatch,
    ProjectionRecordMismatch,
    ProjectionRelationNotAdmitted,
    InvalidProjectionCommitment,
    ProjectionCycle,
    EmptyProjection,
    EmptyRoots,
    EmptyRoleRoots,
    DuplicateRoot,
    DuplicateRoleRoot,
    RoleRootSetMismatch,
    DanglingEdge,
    EdgeNotTopological,
    MissingRoot,
    UnknownExpression,
    ZeroBudget,
    ExpressionIdOverflow,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CircuitContext {
    pub binding_id: String,
    /// Canonical SHA-256 of the complete SnapshotHeader, including claim,
    /// profile, subject, policy, disclosure, time quality and budget fields.
    pub snapshot_header_sha256: String,
    /// Canonical SHA-256 of the complete RoleBinding, including role, roots,
    /// currentness, intervals and source-evidence references.
    pub role_binding_sha256: String,
    /// Root node IDs decoded from that same RoleBinding. `build` requires
    /// exact set equality with the roots it is asked to traverse. This checks
    /// caller consistency; it does not authenticate the supplied digest.
    pub role_root_node_ids: Vec<String>,
    pub graph_snapshot_sha256: String,
    /// Owner-declared RelationPolicy digest from LEX-NET.
    pub relation_policy_sha256: String,
    /// Independent digest of the full RelationPolicy record under this
    /// reference's versioned canonical serialization.
    pub relation_policy_record_sha256: String,
    /// Digest of the exact complete owner-projected closure node and edge records.
    pub projection_records_sha256: String,
    pub as_of_valid_time_unix: u64,
    pub snapshot_transaction_time_unix: u64,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct WitnessCircuit {
    context: CircuitContext,
    expressions: Vec<ExprNode>,
    interned: BTreeMap<ExprNode, ExprId>,
    terminal_expressions: BTreeMap<(String, String), ExprId>,
}

impl WitnessCircuit {
    /// Build circuits for one or more roots in a previously validated DAG.
    /// The topological order must put each dependent before its dependencies.
    /// Roots and edges are normalized to make input order irrelevant.
    pub fn build(
        context: CircuitContext,
        roots: &[String],
        topological_nodes: &[String],
        edges: &[InputEdge],
    ) -> Result<Self, CircuitError> {
        if !valid_id(&context.binding_id)
            || roots.iter().any(|value| !valid_id(value))
            || topological_nodes.iter().any(|value| !valid_id(value))
            || edges.iter().any(|edge| {
                !valid_id(&edge.edge_id)
                    || !valid_id(&edge.edge_version)
                    || !valid_id(&edge.dependent_node_id)
                    || !valid_id(&edge.dependency_node_id)
            })
        {
            return Err(CircuitError::InvalidIdentifier);
        }
        if !valid_digest(&context.snapshot_header_sha256)
            || !valid_digest(&context.role_binding_sha256)
            || context
                .role_root_node_ids
                .iter()
                .any(|value| !valid_id(value))
            || !valid_digest(&context.graph_snapshot_sha256)
            || !valid_digest(&context.relation_policy_sha256)
            || !valid_digest(&context.relation_policy_record_sha256)
            || !valid_digest(&context.projection_records_sha256)
        {
            return Err(CircuitError::InvalidContextDigest);
        }
        if topological_nodes.is_empty() {
            return Err(CircuitError::EmptyTopology);
        }

        let positions: BTreeMap<&str, usize> = topological_nodes
            .iter()
            .enumerate()
            .map(|(index, node)| (node.as_str(), index))
            .collect();
        if positions.len() != topological_nodes.len() {
            return Err(CircuitError::DuplicateNode);
        }

        let mut edge_ids = BTreeSet::new();
        for edge in edges {
            if !edge_ids.insert(edge.edge_id.as_str()) {
                return Err(CircuitError::DuplicateEdge);
            }
            let from = positions
                .get(edge.dependent_node_id.as_str())
                .ok_or(CircuitError::DanglingEdge)?;
            let to = positions
                .get(edge.dependency_node_id.as_str())
                .ok_or(CircuitError::DanglingEdge)?;
            if from >= to {
                return Err(CircuitError::EdgeNotTopological);
            }
        }

        let mut normalized_roots = roots.to_vec();
        normalized_roots.sort();
        if normalized_roots.is_empty() {
            return Err(CircuitError::EmptyRoots);
        }
        if normalized_roots.windows(2).any(|pair| pair[0] == pair[1]) {
            return Err(CircuitError::DuplicateRoot);
        }

        let mut declared_role_roots = context.role_root_node_ids.clone();
        declared_role_roots.sort();
        if declared_role_roots.is_empty() {
            return Err(CircuitError::EmptyRoleRoots);
        }
        if declared_role_roots
            .windows(2)
            .any(|pair| pair[0] == pair[1])
        {
            return Err(CircuitError::DuplicateRoleRoot);
        }
        if normalized_roots != declared_role_roots {
            return Err(CircuitError::RoleRootSetMismatch);
        }

        if normalized_roots
            .iter()
            .any(|root| !positions.contains_key(root.as_str()))
        {
            return Err(CircuitError::MissingRoot);
        }

        let mut outgoing: BTreeMap<&str, Vec<&InputEdge>> = BTreeMap::new();
        for edge in edges {
            outgoing
                .entry(edge.dependent_node_id.as_str())
                .or_default()
                .push(edge);
        }
        for items in outgoing.values_mut() {
            items.sort_by(|left, right| left.edge_id.cmp(&right.edge_id));
        }

        let mut circuit = Self {
            context: context.clone(),
            expressions: Vec::new(),
            interned: BTreeMap::new(),
            terminal_expressions: BTreeMap::new(),
        };

        for root in normalized_roots {
            let mut incoming: BTreeMap<String, Vec<ExprId>> = BTreeMap::new();
            for node_id in topological_nodes {
                let expression = if node_id == &root {
                    circuit.intern(ExprNode::Root {
                        binding_id: context.binding_id.clone(),
                        root_node_id: root.clone(),
                        graph_snapshot_sha256: context.graph_snapshot_sha256.clone(),
                        relation_policy_sha256: context.relation_policy_sha256.clone(),
                        as_of_valid_time_unix: context.as_of_valid_time_unix,
                        snapshot_transaction_time_unix: context.snapshot_transaction_time_unix,
                    })?
                } else {
                    let Some(mut candidates) = incoming.remove(node_id) else {
                        continue;
                    };
                    candidates.sort();
                    candidates.dedup();
                    match candidates.as_slice() {
                        [] => continue,
                        [single] => *single,
                        _ => circuit.intern(ExprNode::Choice {
                            alternatives: candidates,
                        })?,
                    }
                };

                circuit
                    .terminal_expressions
                    .insert((root.clone(), node_id.clone()), expression);

                if let Some(outgoing_edges) = outgoing.get(node_id.as_str()) {
                    for edge in outgoing_edges {
                        let extended = circuit.intern(ExprNode::Extend {
                            parent: expression,
                            edge_id: edge.edge_id.clone(),
                            edge_version: edge.edge_version.clone(),
                            target_node_id: edge.dependency_node_id.clone(),
                        })?;
                        incoming
                            .entry(edge.dependency_node_id.clone())
                            .or_default()
                            .push(extended);
                    }
                }
            }
        }

        Ok(circuit)
    }

    /// Derive the complete header/role/policy commitments from the exact
    /// receipt using an injected SHA-256 provider, then build the circuit.
    /// The provider must be vetted; hashing is not source authentication.
    pub fn build_from_projection_with_digest<D: crate::content_address::Sha256Digest>(
        receipt: &crate::ProjectionReceipt,
        binding_id: &str,
        digest: &D,
    ) -> Result<Self, CircuitError> {
        let context =
            crate::record_commitment::circuit_context_from_projection(receipt, binding_id, digest)
                .map_err(|error| {
                    match error {
            crate::record_commitment::RecordCommitmentError::BindingNotFound => {
                CircuitError::ProjectionBindingNotFound
            }
            crate::record_commitment::RecordCommitmentError::IncompleteProjection => {
                CircuitError::ProjectionIncomplete
            }
            crate::record_commitment::RecordCommitmentError::BindingSummaryMismatch
            | crate::record_commitment::RecordCommitmentError::RelationPolicyDigestMismatch => {
                CircuitError::ProjectionContextMismatch
            }
            _ => CircuitError::InvalidProjectionCommitment,
        }
                })?;
        Self::build_from_projection(receipt, binding_id, context)
    }

    /// Build a compressed circuit only from an owner-produced, complete
    /// projection receipt. This adapter never re-traverses the source graph:
    /// it consumes exactly the closure node/edge IDs emitted by `project()`,
    /// checks the pinned relation policy and snapshot context, then derives a
    /// deterministic dependent-before-dependency topological order.
    ///
    /// The caller still supplies canonical SnapshotHeader and RoleBinding
    /// digests. Their authentication is not performed by this adapter.
    pub(crate) fn build_from_projection(
        receipt: &crate::ProjectionReceipt,
        binding_id: &str,
        context: CircuitContext,
    ) -> Result<Self, CircuitError> {
        let binding = receipt
            .bindings
            .iter()
            .find(|item| item.binding_id == binding_id)
            .ok_or(CircuitError::ProjectionBindingNotFound)?;

        if binding.disposition != crate::ProjectionDisposition::Complete {
            return Err(CircuitError::ProjectionIncomplete);
        }
        if context.binding_id != binding_id
            || context.graph_snapshot_sha256 != receipt.header.graph_snapshot_sha256
            || context.relation_policy_sha256 != receipt.header.relation_policy_sha256
            || context.relation_policy_sha256 != receipt.relation_policy.sha256
            || context.as_of_valid_time_unix != receipt.header.as_of_valid_time_unix
            || context.snapshot_transaction_time_unix
                != receipt.header.snapshot_transaction_time_unix
            || receipt.relation_policy.sha256 != receipt.header.relation_policy_sha256
            || binding.role_binding.binding_id != binding.binding_id
            || binding.role_binding.role_id != binding.role_id
            || binding.role_binding.currentness != crate::Currentness::Current
            || !binding
                .role_binding
                .valid_time
                .contains(receipt.header.as_of_valid_time_unix)
            || !binding
                .role_binding
                .recorded_time
                .contains(receipt.header.snapshot_transaction_time_unix)
        {
            return Err(CircuitError::ProjectionContextMismatch);
        }

        let mut roots = binding.role_binding.root_node_ids.clone();
        roots.sort();
        let mut context_roots = context.role_root_node_ids.clone();
        context_roots.sort();
        if roots.is_empty() || context_roots != roots {
            return Err(CircuitError::RoleRootSetMismatch);
        }

        let closure_nodes: BTreeSet<String> = binding.closure_node_ids.iter().cloned().collect();
        if closure_nodes.is_empty() {
            return Err(CircuitError::EmptyProjection);
        }
        if closure_nodes.len() != binding.closure_node_ids.len() {
            return Err(CircuitError::DuplicateNode);
        }
        if roots.iter().any(|root| !closure_nodes.contains(root)) {
            return Err(CircuitError::MissingRoot);
        }

        let selected_nodes: BTreeMap<&str, &crate::DependencyNode> = receipt
            .selected_nodes
            .iter()
            .map(|node| (node.node_id.as_str(), node))
            .collect();
        if selected_nodes.len() != receipt.selected_nodes.len() {
            return Err(CircuitError::DuplicateNode);
        }
        for node_id in &closure_nodes {
            let node = selected_nodes
                .get(node_id.as_str())
                .ok_or(CircuitError::ProjectionRecordMismatch)?;
            if node.currentness != crate::Currentness::Current
                || !node
                    .valid_time
                    .contains(receipt.header.as_of_valid_time_unix)
                || !node
                    .recorded_time
                    .contains(receipt.header.snapshot_transaction_time_unix)
            {
                return Err(CircuitError::ProjectionContextMismatch);
            }
        }

        let mut rules = BTreeMap::new();
        for rule in &receipt.relation_policy.rules {
            if rules.insert(rule.relation, rule.disposition).is_some() {
                return Err(CircuitError::ProjectionRelationNotAdmitted);
            }
        }
        if rules.len() != crate::RelationKind::ALL.len()
            || crate::RelationKind::ALL
                .iter()
                .any(|kind| !rules.contains_key(kind))
        {
            return Err(CircuitError::ProjectionRelationNotAdmitted);
        }

        let closure_edge_ids: BTreeSet<String> = binding.closure_edge_ids.iter().cloned().collect();
        if closure_edge_ids.len() != binding.closure_edge_ids.len() {
            return Err(CircuitError::DuplicateEdge);
        }

        let selected_edges: BTreeMap<&str, &crate::DependencyEdge> = receipt
            .selected_edges
            .iter()
            .map(|edge| (edge.edge_id.as_str(), edge))
            .collect();
        if selected_edges.len() != receipt.selected_edges.len() {
            return Err(CircuitError::DuplicateEdge);
        }

        let mut input_edges = Vec::with_capacity(closure_edge_ids.len());
        let mut indegree: BTreeMap<String, usize> = closure_nodes
            .iter()
            .cloned()
            .map(|node_id| (node_id, 0))
            .collect();
        let mut outgoing: BTreeMap<String, Vec<String>> = BTreeMap::new();

        for edge_id in &closure_edge_ids {
            let edge = selected_edges
                .get(edge_id.as_str())
                .ok_or(CircuitError::ProjectionRecordMismatch)?;
            if rules.get(&edge.relation) != Some(&crate::RelationDisposition::FollowAsDependency) {
                return Err(CircuitError::ProjectionRelationNotAdmitted);
            }
            if edge.currentness != crate::Currentness::Current
                || !edge
                    .valid_time
                    .contains(receipt.header.as_of_valid_time_unix)
                || !edge
                    .recorded_time
                    .contains(receipt.header.snapshot_transaction_time_unix)
                || !closure_nodes.contains(&edge.dependent_node_id)
                || !closure_nodes.contains(&edge.dependency_node_id)
            {
                return Err(CircuitError::ProjectionContextMismatch);
            }

            let target_indegree = indegree
                .get_mut(&edge.dependency_node_id)
                .ok_or(CircuitError::ProjectionRecordMismatch)?;
            *target_indegree = target_indegree
                .checked_add(1)
                .ok_or(CircuitError::ProjectionRecordMismatch)?;
            outgoing
                .entry(edge.dependent_node_id.clone())
                .or_default()
                .push(edge.dependency_node_id.clone());
            input_edges.push(InputEdge {
                edge_id: edge.edge_id.clone(),
                edge_version: edge.edge_version.clone(),
                dependent_node_id: edge.dependent_node_id.clone(),
                dependency_node_id: edge.dependency_node_id.clone(),
            });
        }

        let mut ready: BTreeSet<String> = indegree
            .iter()
            .filter_map(|(node_id, degree)| (*degree == 0).then_some(node_id.clone()))
            .collect();
        let mut topological_nodes = Vec::with_capacity(closure_nodes.len());

        while let Some(node_id) = ready.pop_first() {
            topological_nodes.push(node_id.clone());
            if let Some(dependencies) = outgoing.get(&node_id) {
                for dependency in dependencies {
                    let degree = indegree
                        .get_mut(dependency)
                        .ok_or(CircuitError::ProjectionRecordMismatch)?;
                    *degree = degree
                        .checked_sub(1)
                        .ok_or(CircuitError::ProjectionRecordMismatch)?;
                    if *degree == 0 {
                        ready.insert(dependency.clone());
                    }
                }
            }
        }

        if topological_nodes.len() != closure_nodes.len() {
            return Err(CircuitError::ProjectionCycle);
        }

        let mut reachable: BTreeSet<String> = roots.iter().cloned().collect();
        let mut pending: VecDeque<String> = roots.iter().cloned().collect();
        while let Some(node_id) = pending.pop_front() {
            if let Some(dependencies) = outgoing.get(&node_id) {
                for dependency in dependencies {
                    if reachable.insert(dependency.clone()) {
                        pending.push_back(dependency.clone());
                    }
                }
            }
        }
        if reachable != closure_nodes {
            return Err(CircuitError::ProjectionRecordMismatch);
        }

        Self::build(context, &roots, &topological_nodes, &input_edges)
    }

    pub(crate) fn from_validated_components(
        context: CircuitContext,
        expressions: Vec<ExprNode>,
        terminal_expressions: BTreeMap<(String, String), ExprId>,
    ) -> Result<Self, CircuitError> {
        if expressions.is_empty() || terminal_expressions.is_empty() {
            return Err(CircuitError::EmptyTopology);
        }
        let mut interned = BTreeMap::new();
        let mut roots = BTreeSet::new();

        for (index, expression) in expressions.iter().enumerate() {
            match expression {
                ExprNode::Root {
                    binding_id,
                    root_node_id,
                    graph_snapshot_sha256,
                    relation_policy_sha256,
                    as_of_valid_time_unix,
                    snapshot_transaction_time_unix,
                } => {
                    if binding_id != &context.binding_id
                        || graph_snapshot_sha256 != &context.graph_snapshot_sha256
                        || relation_policy_sha256 != &context.relation_policy_sha256
                        || as_of_valid_time_unix != &context.as_of_valid_time_unix
                        || snapshot_transaction_time_unix != &context.snapshot_transaction_time_unix
                        || !valid_id(root_node_id)
                        || !roots.insert(root_node_id.clone())
                    {
                        return Err(CircuitError::ProjectionContextMismatch);
                    }
                }
                ExprNode::Extend {
                    parent,
                    edge_id,
                    edge_version,
                    target_node_id,
                } => {
                    let parent_index =
                        usize::try_from(*parent).map_err(|_| CircuitError::UnknownExpression)?;
                    if parent_index >= index
                        || !valid_id(edge_id)
                        || !valid_id(edge_version)
                        || !valid_id(target_node_id)
                    {
                        return Err(CircuitError::UnknownExpression);
                    }
                }
                ExprNode::Choice { alternatives } => {
                    if alternatives.len() < 2
                        || alternatives.windows(2).any(|pair| pair[0] >= pair[1])
                    {
                        return Err(CircuitError::UnknownExpression);
                    }
                    let mut unique = BTreeSet::new();
                    for alternative in alternatives {
                        let alternative_index = usize::try_from(*alternative)
                            .map_err(|_| CircuitError::UnknownExpression)?;
                        if alternative_index >= index || !unique.insert(*alternative) {
                            return Err(CircuitError::UnknownExpression);
                        }
                    }
                }
            }

            let expr_id = u64::try_from(index).map_err(|_| CircuitError::ExpressionIdOverflow)?;
            if interned.insert(expression.clone(), expr_id).is_some() {
                return Err(CircuitError::DuplicateNode);
            }
        }

        let mut expected_roots = context.role_root_node_ids.clone();
        expected_roots.sort();
        let actual_roots: Vec<_> = roots.into_iter().collect();
        if expected_roots.is_empty()
            || expected_roots.windows(2).any(|pair| pair[0] == pair[1])
            || actual_roots != expected_roots
        {
            return Err(CircuitError::RoleRootSetMismatch);
        }

        for ((root, terminal), expression_id) in &terminal_expressions {
            if !valid_id(root) || !valid_id(terminal) {
                return Err(CircuitError::InvalidIdentifier);
            }
            let index =
                usize::try_from(*expression_id).map_err(|_| CircuitError::UnknownExpression)?;
            if index >= expressions.len() || !expected_roots.contains(root) {
                return Err(CircuitError::UnknownExpression);
            }
        }

        Ok(Self {
            context,
            expressions,
            interned,
            terminal_expressions,
        })
    }

    fn intern(&mut self, node: ExprNode) -> Result<ExprId, CircuitError> {
        if let Some(id) = self.interned.get(&node) {
            return Ok(*id);
        }
        let id = u64::try_from(self.expressions.len())
            .map_err(|_| CircuitError::ExpressionIdOverflow)?;
        self.expressions.push(node.clone());
        self.interned.insert(node, id);
        Ok(id)
    }

    pub fn binding_id(&self) -> &str {
        &self.context.binding_id
    }

    pub fn context(&self) -> &CircuitContext {
        &self.context
    }

    pub fn terminal_expressions(&self) -> &BTreeMap<(String, String), ExprId> {
        &self.terminal_expressions
    }

    pub fn expression_count(&self) -> usize {
        self.expressions.len()
    }

    pub fn expression_nodes(&self) -> &[ExprNode] {
        &self.expressions
    }

    pub fn expression_for(&self, root: &str, terminal: &str) -> Option<ExprId> {
        self.terminal_expressions
            .get(&(root.to_owned(), terminal.to_owned()))
            .copied()
    }

    pub fn represented_path_count(
        &self,
        root: &str,
        terminal: &str,
    ) -> Result<PathCount, CircuitError> {
        let expression = self
            .expression_for(root, terminal)
            .ok_or(CircuitError::UnknownExpression)?;
        self.count_from(expression, &mut BTreeMap::new())
    }

    fn count_from(
        &self,
        expression: ExprId,
        memo: &mut BTreeMap<ExprId, PathCount>,
    ) -> Result<PathCount, CircuitError> {
        if let Some(value) = memo.get(&expression) {
            return Ok(*value);
        }
        let node = self
            .expressions
            .get(expression as usize)
            .ok_or(CircuitError::UnknownExpression)?;
        let count = match node {
            ExprNode::Root { .. } => PathCount::one(),
            ExprNode::Extend { parent, .. } => self.count_from(*parent, memo)?,
            ExprNode::Choice { alternatives } => {
                let mut total = PathCount {
                    value: 0,
                    overflowed: false,
                };
                for child in alternatives {
                    total = total.add(self.count_from(*child, memo)?);
                }
                total
            }
        };
        memo.insert(expression, count);
        Ok(count)
    }

    /// Expand at most limit concrete paths. The stored circuit size does not
    /// depend on the number of paths represented.
    pub fn expand(
        &self,
        root: &str,
        terminal: &str,
        limit: usize,
    ) -> Result<Expansion, CircuitError> {
        if limit == 0 {
            return Err(CircuitError::ZeroBudget);
        }
        let expression = self
            .expression_for(root, terminal)
            .ok_or(CircuitError::UnknownExpression)?;
        let mut paths = Vec::new();
        let truncated = self.expand_from(expression, limit, &mut paths)?;
        Ok(Expansion { paths, truncated })
    }

    fn expand_from(
        &self,
        expression: ExprId,
        limit: usize,
        output: &mut Vec<ConcretePath>,
    ) -> Result<bool, CircuitError> {
        if output.len() >= limit {
            return Ok(true);
        }
        let node = self
            .expressions
            .get(expression as usize)
            .ok_or(CircuitError::UnknownExpression)?
            .clone();
        match node {
            ExprNode::Root {
                binding_id,
                root_node_id,
                ..
            } => {
                output.push(ConcretePath {
                    binding_id,
                    root_node_id: root_node_id.clone(),
                    ordered_node_ids: vec![root_node_id],
                    ordered_edge_ids: Vec::new(),
                    ordered_edge_versions: Vec::new(),
                });
                Ok(false)
            }
            ExprNode::Extend {
                parent,
                edge_id,
                edge_version,
                target_node_id,
            } => {
                let start = output.len();
                let truncated = self.expand_from(parent, limit, output)?;
                for path in &mut output[start..] {
                    path.ordered_edge_ids.push(edge_id.clone());
                    path.ordered_edge_versions.push(edge_version.clone());
                    path.ordered_node_ids.push(target_node_id.clone());
                }
                Ok(truncated)
            }
            ExprNode::Choice { alternatives } => {
                let mut truncated = false;
                for (index, alternative) in alternatives.iter().enumerate() {
                    if output.len() >= limit {
                        return Ok(true);
                    }
                    truncated |= self.expand_from(*alternative, limit, output)?;
                    if output.len() >= limit && index + 1 < alternatives.len() {
                        return Ok(true);
                    }
                }
                Ok(truncated)
            }
        }
    }
}

fn valid_digest(value: &str) -> bool {
    value.len() == 64 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
}

fn valid_id(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 256
        && value.bytes().all(|byte| {
            byte.is_ascii_alphanumeric() || matches!(byte, b'.' | b'_' | b':' | b'-' | b'/')
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn edge(id: &str, from: &str, to: &str) -> InputEdge {
        InputEdge {
            edge_id: id.into(),
            edge_version: "1".into(),
            dependent_node_id: from.into(),
            dependency_node_id: to.into(),
        }
    }

    fn build(
        roots: &[String],
        nodes: &[String],
        edges: &[InputEdge],
    ) -> Result<WitnessCircuit, CircuitError> {
        WitnessCircuit::build(
            CircuitContext {
                binding_id: "binding-1".into(),
                snapshot_header_sha256: "c".repeat(64),
                role_binding_sha256: "d".repeat(64),
                role_root_node_ids: roots.to_vec(),
                graph_snapshot_sha256: "a".repeat(64),
                relation_policy_sha256: "b".repeat(64),
                relation_policy_record_sha256: "e".repeat(64),
                projection_records_sha256: "f".repeat(64),
                as_of_valid_time_unix: 100,
                snapshot_transaction_time_unix: 100,
            },
            roots,
            nodes,
            edges,
        )
    }

    #[test]
    fn expands_all_paths_exactly_for_a_small_diamond() {
        let graph = build(
            &["root".into()],
            &["root".into(), "a".into(), "b".into(), "sink".into()],
            &[
                edge("e-root-a", "root", "a"),
                edge("e-root-b", "root", "b"),
                edge("e-a-sink", "a", "sink"),
                edge("e-b-sink", "b", "sink"),
            ],
        )
        .unwrap();
        assert_eq!(
            graph.represented_path_count("root", "sink").unwrap(),
            PathCount {
                value: 2,
                overflowed: false
            }
        );
        let expanded = graph.expand("root", "sink", 10).unwrap();
        assert!(!expanded.truncated);
        assert_eq!(expanded.paths.len(), 2);
        assert_eq!(
            expanded.paths[0].ordered_node_ids,
            vec!["root", "a", "sink"]
        );
        assert_eq!(
            expanded.paths[1].ordered_node_ids,
            vec!["root", "b", "sink"]
        );
    }

    #[test]
    fn exponential_path_family_is_compact_and_bounded() {
        let layers = 40usize;
        let mut nodes = vec!["root".to_owned()];
        let mut edges = Vec::new();
        let mut parent = "root".to_owned();
        for index in 0..layers {
            let left = format!("l{index}");
            let right = format!("r{index}");
            let merge = format!("m{index}");
            nodes.extend([left.clone(), right.clone(), merge.clone()]);
            edges.push(edge(&format!("a{index}"), &parent, &left));
            edges.push(edge(&format!("b{index}"), &parent, &right));
            edges.push(edge(&format!("c{index}"), &left, &merge));
            edges.push(edge(&format!("d{index}"), &right, &merge));
            parent = merge;
        }
        let circuit = build(&["root".into()], &nodes, &edges).unwrap();
        let count = circuit.represented_path_count("root", &parent).unwrap();
        assert_eq!(
            count,
            PathCount {
                value: 1u128 << layers,
                overflowed: false
            }
        );
        assert!(circuit.expression_count() <= 8 * (nodes.len() + edges.len()));
        let expansion = circuit.expand("root", &parent, 3).unwrap();
        assert_eq!(expansion.paths.len(), 3);
        assert!(expansion.truncated);
    }

    #[test]
    fn roots_are_never_merged_across_bindings() {
        let circuit = build(
            &["root-a".into(), "root-b".into()],
            &["root-a".into(), "root-b".into(), "sink".into()],
            &[
                edge("a-sink", "root-a", "sink"),
                edge("b-sink", "root-b", "sink"),
            ],
        )
        .unwrap();
        let from_a = circuit.expand("root-a", "sink", 10).unwrap();
        let from_b = circuit.expand("root-b", "sink", 10).unwrap();
        assert_eq!(from_a.paths[0].root_node_id, "root-a");
        assert_eq!(from_b.paths[0].root_node_id, "root-b");
        assert_eq!(from_a.paths[0].ordered_edge_ids, vec!["a-sink"]);
        assert_eq!(from_b.paths[0].ordered_edge_ids, vec!["b-sink"]);
    }

    #[test]
    fn deterministic_under_edge_and_root_input_order() {
        let roots = vec!["root-a".into(), "root-b".into()];
        let nodes = vec![
            "root-a".into(),
            "root-b".into(),
            "a".into(),
            "b".into(),
            "sink".into(),
        ];
        let edges = vec![
            edge("a-a", "root-a", "a"),
            edge("a-b", "root-a", "b"),
            edge("b-a", "root-b", "a"),
            edge("b-b", "root-b", "b"),
            edge("a-s", "a", "sink"),
            edge("b-s", "b", "sink"),
        ];
        let first = build(&roots, &nodes, &edges).unwrap();
        let mut reversed = edges.clone();
        reversed.reverse();
        let mut reversed_roots = roots.clone();
        reversed_roots.reverse();
        let second = build(&reversed_roots, &nodes, &reversed).unwrap();
        assert_eq!(first, second);
    }

    #[test]
    fn empty_root_set_is_rejected() {
        assert_eq!(
            build(&[], &["unbound-node".into()], &[]),
            Err(CircuitError::EmptyRoots)
        );
    }

    #[test]
    fn projection_roots_must_equal_the_role_binding_root_set() {
        let context = CircuitContext {
            binding_id: "binding-1".into(),
            snapshot_header_sha256: "c".repeat(64),
            role_binding_sha256: "d".repeat(64),
            role_root_node_ids: vec!["root".into()],
            graph_snapshot_sha256: "a".repeat(64),
            relation_policy_sha256: "b".repeat(64),
            relation_policy_record_sha256: "e".repeat(64),
            projection_records_sha256: "f".repeat(64),
            as_of_valid_time_unix: 100,
            snapshot_transaction_time_unix: 100,
        };

        assert_eq!(
            WitnessCircuit::build(
                context,
                &["other".into()],
                &["root".into(), "other".into()],
                &[],
            ),
            Err(CircuitError::RoleRootSetMismatch)
        );
    }

    #[test]
    fn duplicate_role_binding_roots_are_rejected() {
        let context = CircuitContext {
            binding_id: "binding-1".into(),
            snapshot_header_sha256: "c".repeat(64),
            role_binding_sha256: "d".repeat(64),
            role_root_node_ids: vec!["root".into(), "root".into()],
            graph_snapshot_sha256: "a".repeat(64),
            relation_policy_sha256: "b".repeat(64),
            relation_policy_record_sha256: "e".repeat(64),
            projection_records_sha256: "f".repeat(64),
            as_of_valid_time_unix: 100,
            snapshot_transaction_time_unix: 100,
        };

        assert_eq!(
            WitnessCircuit::build(context, &["root".into()], &["root".into()], &[],),
            Err(CircuitError::DuplicateRoleRoot)
        );
    }

    #[test]
    fn duplicate_projection_roots_are_rejected() {
        assert_eq!(
            build(&["root".into(), "root".into()], &["root".into()], &[],),
            Err(CircuitError::DuplicateRoot)
        );
    }

    #[test]
    fn incomplete_or_invalid_topology_is_rejected() {
        assert_eq!(
            build(
                &["root".into()],
                &["root".into()],
                &[edge("e", "root", "missing")]
            ),
            Err(CircuitError::DanglingEdge)
        );
        assert_eq!(
            build(
                &["root".into()],
                &["root".into(), "dep".into()],
                &[edge("e", "dep", "root")]
            ),
            Err(CircuitError::EdgeNotTopological)
        );
    }

    #[test]
    fn circuit_expansion_matches_exhaustive_paths_for_small_layered_graphs() {
        fn walk(
            node: &str,
            adjacency: &BTreeMap<String, Vec<InputEdge>>,
            nodes: &mut Vec<String>,
            edges: &mut Vec<String>,
            out: &mut Vec<(Vec<String>, Vec<String>)>,
        ) {
            if !adjacency.contains_key(node) || adjacency[node].is_empty() {
                out.push((nodes.clone(), edges.clone()));
                return;
            }
            for edge in &adjacency[node] {
                nodes.push(edge.dependency_node_id.clone());
                edges.push(edge.edge_id.clone());
                walk(&edge.dependency_node_id, adjacency, nodes, edges, out);
                nodes.pop();
                edges.pop();
            }
        }

        for layers in 1..=6usize {
            let mut nodes = vec!["root".to_owned()];
            let mut edges = Vec::new();
            let mut parent = "root".to_owned();
            for index in 0..layers {
                let left = format!("l{index}");
                let right = format!("r{index}");
                let merge = format!("m{index}");
                nodes.extend([left.clone(), right.clone(), merge.clone()]);
                edges.push(edge(&format!("a{index}"), &parent, &left));
                edges.push(edge(&format!("b{index}"), &parent, &right));
                edges.push(edge(&format!("c{index}"), &left, &merge));
                edges.push(edge(&format!("d{index}"), &right, &merge));
                parent = merge;
            }
            let circuit = build(&["root".into()], &nodes, &edges).unwrap();
            let mut adjacency: BTreeMap<String, Vec<InputEdge>> = BTreeMap::new();
            for item in &edges {
                adjacency
                    .entry(item.dependent_node_id.clone())
                    .or_default()
                    .push(item.clone());
            }
            for outgoing in adjacency.values_mut() {
                outgoing.sort_by(|a, b| a.edge_id.cmp(&b.edge_id));
            }
            let mut expected = Vec::new();
            walk(
                "root",
                &adjacency,
                &mut vec!["root".into()],
                &mut Vec::new(),
                &mut expected,
            );
            let actual = circuit.expand("root", &parent, 1usize << layers).unwrap();
            assert!(!actual.truncated);
            let mut actual_pairs: Vec<_> = actual
                .paths
                .iter()
                .map(|path| (path.ordered_node_ids.clone(), path.ordered_edge_ids.clone()))
                .collect();
            actual_pairs.sort();
            expected.sort();
            assert_eq!(actual_pairs, expected);
        }
    }

    #[test]
    fn circuit_matches_explicit_dfs_on_ten_thousand_deterministic_dags() {
        fn next(state: &mut u64) -> u64 {
            *state ^= *state << 13;
            *state ^= *state >> 7;
            *state ^= *state << 17;
            *state
        }

        fn walk(
            current: &str,
            target: &str,
            adjacency: &BTreeMap<String, Vec<InputEdge>>,
            nodes: &mut Vec<String>,
            edge_ids: &mut Vec<String>,
            output: &mut BTreeSet<(Vec<String>, Vec<String>)>,
        ) {
            if current == target {
                output.insert((nodes.clone(), edge_ids.clone()));
                return;
            }
            if let Some(outgoing) = adjacency.get(current) {
                for edge in outgoing {
                    nodes.push(edge.dependency_node_id.clone());
                    edge_ids.push(edge.edge_id.clone());
                    walk(
                        &edge.dependency_node_id,
                        target,
                        adjacency,
                        nodes,
                        edge_ids,
                        output,
                    );
                    nodes.pop();
                    edge_ids.pop();
                }
            }
        }

        let mut state = 0x9e37_79b9_7f4a_7c15_u64;
        for case_index in 0..10_000usize {
            let node_count = 3 + (next(&mut state) % 6) as usize;
            let nodes: Vec<String> = (0..node_count)
                .map(|index| format!("n{index:02}"))
                .collect();
            let mut edges = Vec::new();

            for from in 0..node_count {
                for to in (from + 1)..node_count {
                    if next(&mut state) % 100 < 32 {
                        edges.push(edge(
                            &format!("c{case_index:05}-e{from:02}-{to:02}"),
                            &nodes[from],
                            &nodes[to],
                        ));
                    }
                }
            }

            let mut adjacency: BTreeMap<String, Vec<InputEdge>> = BTreeMap::new();
            for item in &edges {
                adjacency
                    .entry(item.dependent_node_id.clone())
                    .or_default()
                    .push(item.clone());
            }
            for outgoing in adjacency.values_mut() {
                outgoing.sort_by(|left, right| left.edge_id.cmp(&right.edge_id));
            }

            let roots = vec![nodes[0].clone()];
            let circuit = build(&roots, &nodes, &edges).unwrap();

            for target in &nodes {
                let mut expected = BTreeSet::new();
                walk(
                    &nodes[0],
                    target,
                    &adjacency,
                    &mut vec![nodes[0].clone()],
                    &mut Vec::new(),
                    &mut expected,
                );

                if expected.is_empty() {
                    assert_eq!(
                        circuit.expand(&nodes[0], target, 128),
                        Err(CircuitError::UnknownExpression),
                        "case {case_index}, unreachable target {target}"
                    );
                    continue;
                }

                let actual = circuit.expand(&nodes[0], target, 128).unwrap();
                assert!(
                    !actual.truncated,
                    "case {case_index}, target {target} unexpectedly truncated"
                );
                let actual_paths: BTreeSet<_> = actual
                    .paths
                    .iter()
                    .map(|path| (path.ordered_node_ids.clone(), path.ordered_edge_ids.clone()))
                    .collect();

                assert_eq!(
                    actual_paths, expected,
                    "case {case_index}, target {target}, nodes={nodes:?}, edges={edges:?}"
                );
                assert_eq!(
                    circuit
                        .represented_path_count(&nodes[0], target)
                        .unwrap()
                        .value as usize,
                    expected.len(),
                    "case {case_index}, path count for {target}"
                );
            }
        }
    }

    #[test]
    fn path_count_saturates_and_marks_overflow() {
        let layers = 130usize;
        let mut nodes = vec!["root".to_owned()];
        let mut edges = Vec::new();
        let mut parent = "root".to_owned();
        for index in 0..layers {
            let left = format!("l{index}");
            let right = format!("r{index}");
            let merge = format!("m{index}");
            nodes.extend([left.clone(), right.clone(), merge.clone()]);
            edges.push(edge(&format!("a{index}"), &parent, &left));
            edges.push(edge(&format!("b{index}"), &parent, &right));
            edges.push(edge(&format!("c{index}"), &left, &merge));
            edges.push(edge(&format!("d{index}"), &right, &merge));
            parent = merge;
        }
        let circuit = build(&["root".into()], &nodes, &edges).unwrap();
        assert_eq!(
            circuit.represented_path_count("root", &parent).unwrap(),
            PathCount {
                value: u128::MAX,
                overflowed: true
            }
        );
    }

    #[test]
    fn expansion_budget_does_not_claim_completeness() {
        let circuit = build(
            &["root".into()],
            &["root".into(), "a".into(), "b".into(), "sink".into()],
            &[
                edge("e-root-a", "root", "a"),
                edge("e-root-b", "root", "b"),
                edge("e-a-sink", "a", "sink"),
                edge("e-b-sink", "b", "sink"),
            ],
        )
        .unwrap();
        let expansion = circuit.expand("root", "sink", 1).unwrap();
        assert_eq!(expansion.paths.len(), 1);
        assert!(expansion.truncated);
        assert_eq!(
            circuit
                .represented_path_count("root", "sink")
                .unwrap()
                .value,
            2
        );
    }
}
