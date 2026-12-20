//! Conservative reverse dependency-cone impact analysis.
//!
//! This module computes which role-root/terminal path families may be affected
//! by changed nodes and edge IDs, using the union of previous and next
//! dependency snapshots. It is an invalidation planner/reference oracle only:
//! it does not mutate a cache, rebuild a circuit, authenticate sources, or
//! claim that any gate was actually reused.

use crate::witness_dag::InputEdge;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct RootTerminalSet {
    pub binding_id: String,
    pub root_node_id: String,
    pub previous_terminal_node_ids: BTreeSet<String>,
    pub next_terminal_node_ids: BTreeSet<String>,
}

#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum ImpactCause {
    Node(String),
    Edge(String),
    GlobalSemantics,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AffectedTerminal {
    pub binding_id: String,
    pub root_node_id: String,
    pub terminal_node_id: String,
    pub causes: Vec<ImpactCause>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AffectedClaimRoot {
    pub binding_id: String,
    pub root_node_id: String,
    /// Reverse dependency cone: the changed record and its upstream consumers
    /// that depend on it, including this root when its claim is affected.
    pub affected_consumer_node_ids: Vec<String>,
    pub causes: Vec<ImpactCause>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct InvalidationPlan {
    /// Scope/authority changes require all old references to be reissued with
    /// the next ScopeId, but need not by themselves change structural IDs.
    pub reissue_all_bindings: Vec<String>,
    /// Global semantic changes require a full owner projection/circuit rebuild.
    pub full_rebuild_bindings: Vec<String>,
    /// Terminal path families whose structural witness expressions intersect a change.
    pub affected_terminals: Vec<AffectedTerminal>,
    /// Upstream role roots/claims whose transitive dependency closure includes a change.
    pub affected_claim_roots: Vec<AffectedClaimRoot>,
}

#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct ChangedEdgeEndpoints {
    pub edge_id: String,
    pub dependent_node_id: String,
    pub dependency_node_id: String,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum InvalidationError {
    InvalidIdentifier,
    DuplicateEdgeIdInSnapshot,
    DuplicateRootTerminalSet,
    UnknownChangedEdge(String),
    UnknownScopeBinding(String),
}

/// The union dependency graph of the previous and next complete snapshots.
///
/// Edge orientation remains dependent -> dependency. For an updated dependency
/// record, path families ending at that node and its downstream dependencies
/// are affected. For an updated edge, path families beginning with that edge's
/// dependency endpoint and downstream dependencies are affected, but only for
/// roots that can reach the edge's dependent endpoint in either snapshot.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ReverseDependencyIndex {
    /// Forward adjacency, dependent -> dependency, used to find changed path suffixes.
    adjacency: BTreeMap<String, BTreeSet<String>>,
    /// Reverse adjacency, dependency -> dependent, used to find impacted consumers/claims.
    reverse_adjacency: BTreeMap<String, BTreeSet<String>>,
    changed_edge_endpoints: BTreeMap<String, BTreeSet<ChangedEdgeEndpoints>>,
}

impl ReverseDependencyIndex {
    pub fn from_snapshots(
        previous_edges: &[InputEdge],
        next_edges: &[InputEdge],
    ) -> Result<Self, InvalidationError> {
        let mut adjacency: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        let mut changed_edge_endpoints: BTreeMap<String, BTreeSet<ChangedEdgeEndpoints>> =
            BTreeMap::new();

        add_snapshot_edges(previous_edges, &mut adjacency, &mut changed_edge_endpoints)?;
        add_snapshot_edges(next_edges, &mut adjacency, &mut changed_edge_endpoints)?;

        let mut reverse_adjacency: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for (dependent, dependencies) in &adjacency {
            for dependency in dependencies {
                reverse_adjacency
                    .entry(dependency.clone())
                    .or_default()
                    .insert(dependent.clone());
            }
        }

        Ok(Self {
            adjacency,
            reverse_adjacency,
            changed_edge_endpoints,
        })
    }

    /// Compute a conservative impact plan over role-root terminal maps.
    ///
    /// Metadata/policy/role/time changes belong in scope_changed_binding_ids
    /// or global_semantics_changed, not in the graph edge delta. Such a change
    /// reissues references independently from structural path invalidation.
    pub fn plan(
        &self,
        roots: &[RootTerminalSet],
        changed_node_ids: &BTreeSet<String>,
        changed_edge_ids: &BTreeSet<String>,
        scope_changed_binding_ids: &BTreeSet<String>,
        global_semantics_changed: bool,
    ) -> Result<InvalidationPlan, InvalidationError> {
        let mut by_binding_root = BTreeSet::new();
        let mut known_bindings = BTreeSet::new();

        for root in roots {
            if !valid_identifier(&root.binding_id)
                || !valid_identifier(&root.root_node_id)
                || root
                    .previous_terminal_node_ids
                    .iter()
                    .chain(root.next_terminal_node_ids.iter())
                    .any(|node_id| !valid_identifier(node_id))
            {
                return Err(InvalidationError::InvalidIdentifier);
            }
            if !by_binding_root.insert((root.binding_id.clone(), root.root_node_id.clone())) {
                return Err(InvalidationError::DuplicateRootTerminalSet);
            }
            known_bindings.insert(root.binding_id.clone());
        }

        for binding_id in scope_changed_binding_ids {
            if !known_bindings.contains(binding_id) {
                return Err(InvalidationError::UnknownScopeBinding(binding_id.clone()));
            }
        }

        for node_id in changed_node_ids {
            if !valid_identifier(node_id) {
                return Err(InvalidationError::InvalidIdentifier);
            }
        }

        for edge_id in changed_edge_ids {
            if !valid_identifier(edge_id) {
                return Err(InvalidationError::InvalidIdentifier);
            }
            if !self.changed_edge_endpoints.contains_key(edge_id) {
                return Err(InvalidationError::UnknownChangedEdge(edge_id.clone()));
            }
        }

        let mut reissue_all_bindings = scope_changed_binding_ids
            .iter()
            .cloned()
            .collect::<Vec<_>>();
        let mut full_rebuild_bindings = Vec::new();

        if global_semantics_changed {
            full_rebuild_bindings = known_bindings.iter().cloned().collect();
            reissue_all_bindings = known_bindings.iter().cloned().collect();
            return Ok(InvalidationPlan {
                reissue_all_bindings,
                full_rebuild_bindings,
                affected_terminals: Vec::new(),
                affected_claim_roots: roots
                    .iter()
                    .map(|root| AffectedClaimRoot {
                        binding_id: root.binding_id.clone(),
                        root_node_id: root.root_node_id.clone(),
                        affected_consumer_node_ids: Vec::new(),
                        causes: vec![ImpactCause::GlobalSemantics],
                    })
                    .collect(),
            });
        }

        let mut terminal_reasons: BTreeMap<(String, String, String), BTreeSet<ImpactCause>> =
            BTreeMap::new();
        let mut claim_reasons: BTreeMap<(String, String), BTreeMap<ImpactCause, BTreeSet<String>>> =
            BTreeMap::new();

        for root in roots {
            let reachable_from_root = self.reachable_from(&root.root_node_id);
            if reachable_from_root.is_empty() {
                continue;
            }

            let mut terminals = root.previous_terminal_node_ids.clone();
            terminals.extend(root.next_terminal_node_ids.iter().cloned());

            for changed_node_id in changed_node_ids {
                if reachable_from_root.contains(changed_node_id) {
                    let cone = self.reachable_from(changed_node_id);
                    let cause = ImpactCause::Node(changed_node_id.clone());
                    record_affected(
                        &mut terminal_reasons,
                        &root.binding_id,
                        &root.root_node_id,
                        &terminals,
                        &cone,
                        cause.clone(),
                    );
                    let consumers = self.consumers_of(changed_node_id);
                    if consumers.contains(&root.root_node_id) {
                        claim_reasons
                            .entry((root.binding_id.clone(), root.root_node_id.clone()))
                            .or_default()
                            .entry(cause)
                            .or_default()
                            .extend(consumers);
                    }
                }
            }

            for edge_id in changed_edge_ids {
                let endpoints = self
                    .changed_edge_endpoints
                    .get(edge_id)
                    .ok_or_else(|| InvalidationError::UnknownChangedEdge(edge_id.clone()))?;
                for endpoint in endpoints {
                    if reachable_from_root.contains(&endpoint.dependent_node_id) {
                        let cone = self.reachable_from(&endpoint.dependency_node_id);
                        let cause = ImpactCause::Edge(edge_id.clone());
                        record_affected(
                            &mut terminal_reasons,
                            &root.binding_id,
                            &root.root_node_id,
                            &terminals,
                            &cone,
                            cause.clone(),
                        );
                        let consumers = self.consumers_of(&endpoint.dependent_node_id);
                        if consumers.contains(&root.root_node_id) {
                            claim_reasons
                                .entry((root.binding_id.clone(), root.root_node_id.clone()))
                                .or_default()
                                .entry(cause)
                                .or_default()
                                .extend(consumers);
                        }
                    }
                }
            }
        }

        let affected_terminals = terminal_reasons
            .into_iter()
            .map(
                |((binding_id, root_node_id, terminal_node_id), causes)| AffectedTerminal {
                    binding_id,
                    root_node_id,
                    terminal_node_id,
                    causes: causes.into_iter().collect(),
                },
            )
            .collect();

        let affected_claim_roots = claim_reasons
            .into_iter()
            .map(|((binding_id, root_node_id), causes_by_cause)| {
                let mut consumer_nodes = BTreeSet::new();
                let mut causes = Vec::new();
                for (cause, consumers) in causes_by_cause {
                    causes.push(cause);
                    consumer_nodes.extend(consumers);
                }
                AffectedClaimRoot {
                    binding_id,
                    root_node_id,
                    affected_consumer_node_ids: consumer_nodes.into_iter().collect(),
                    causes,
                }
            })
            .collect();

        reissue_all_bindings.sort();
        full_rebuild_bindings.sort();

        Ok(InvalidationPlan {
            reissue_all_bindings,
            full_rebuild_bindings,
            affected_terminals,
            affected_claim_roots,
        })
    }

    fn consumers_of(&self, dependency: &str) -> BTreeSet<String> {
        let mut reached = BTreeSet::new();
        let mut pending = VecDeque::new();
        pending.push_back(dependency.to_owned());
        while let Some(node_id) = pending.pop_front() {
            if reached.insert(node_id.clone()) {
                if let Some(consumers) = self.reverse_adjacency.get(&node_id) {
                    pending.extend(consumers.iter().cloned());
                }
            }
        }
        reached
    }

    fn reachable_from(&self, start: &str) -> BTreeSet<String> {
        let mut reached = BTreeSet::new();
        let mut pending = VecDeque::new();
        pending.push_back(start.to_owned());
        while let Some(node_id) = pending.pop_front() {
            if reached.insert(node_id.clone()) {
                if let Some(dependencies) = self.adjacency.get(&node_id) {
                    pending.extend(dependencies.iter().cloned());
                }
            }
        }
        reached
    }
}

fn add_snapshot_edges(
    edges: &[InputEdge],
    adjacency: &mut BTreeMap<String, BTreeSet<String>>,
    endpoints: &mut BTreeMap<String, BTreeSet<ChangedEdgeEndpoints>>,
) -> Result<(), InvalidationError> {
    let mut seen = BTreeSet::new();
    for edge in edges {
        if !valid_identifier(&edge.edge_id)
            || !valid_identifier(&edge.edge_version)
            || !valid_identifier(&edge.dependent_node_id)
            || !valid_identifier(&edge.dependency_node_id)
        {
            return Err(InvalidationError::InvalidIdentifier);
        }
        if !seen.insert(edge.edge_id.clone()) {
            return Err(InvalidationError::DuplicateEdgeIdInSnapshot);
        }
        adjacency
            .entry(edge.dependent_node_id.clone())
            .or_default()
            .insert(edge.dependency_node_id.clone());
        endpoints
            .entry(edge.edge_id.clone())
            .or_default()
            .insert(ChangedEdgeEndpoints {
                edge_id: edge.edge_id.clone(),
                dependent_node_id: edge.dependent_node_id.clone(),
                dependency_node_id: edge.dependency_node_id.clone(),
            });
    }
    Ok(())
}

fn record_affected(
    output: &mut BTreeMap<(String, String, String), BTreeSet<ImpactCause>>,
    binding_id: &str,
    root_node_id: &str,
    terminals: &BTreeSet<String>,
    cone: &BTreeSet<String>,
    cause: ImpactCause,
) {
    for terminal in terminals.intersection(cone) {
        output
            .entry((
                binding_id.to_owned(),
                root_node_id.to_owned(),
                terminal.clone(),
            ))
            .or_default()
            .insert(cause.clone());
    }
}

fn valid_identifier(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 256
        && value.bytes().all(|byte| {
            byte.is_ascii_alphanumeric() || matches!(byte, b'.' | b'_' | b':' | b'-' | b'/')
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn edge(id: &str, from: &str, to: &str, version: &str) -> InputEdge {
        InputEdge {
            edge_id: id.into(),
            edge_version: version.into(),
            dependent_node_id: from.into(),
            dependency_node_id: to.into(),
        }
    }

    fn root_set(binding: &str, root: &str, terminals: &[&str]) -> RootTerminalSet {
        RootTerminalSet {
            binding_id: binding.into(),
            root_node_id: root.into(),
            previous_terminal_node_ids: terminals.iter().map(|value| (*value).into()).collect(),
            next_terminal_node_ids: terminals.iter().map(|value| (*value).into()).collect(),
        }
    }

    fn chain_index() -> ReverseDependencyIndex {
        ReverseDependencyIndex::from_snapshots(
            &[
                edge("e-root-a", "root", "a", "1"),
                edge("e-a-b", "a", "b", "1"),
                edge("e-b-leaf", "b", "leaf", "1"),
                edge("e-root-z", "root", "z", "1"),
            ],
            &[
                edge("e-root-a", "root", "a", "1"),
                edge("e-a-b", "a", "b", "1"),
                edge("e-b-leaf", "b", "leaf", "1"),
                edge("e-root-z", "root", "z", "1"),
            ],
        )
        .unwrap()
    }

    #[test]
    fn changed_node_invalidates_its_own_and_downstream_terminals_only() {
        let index = chain_index();
        let roots = [root_set(
            "binding-1",
            "root",
            &["root", "a", "b", "leaf", "z"],
        )];
        let changed = BTreeSet::from(["b".to_owned()]);
        let plan = index
            .plan(&roots, &changed, &BTreeSet::new(), &BTreeSet::new(), false)
            .unwrap();
        let affected: BTreeSet<_> = plan
            .affected_terminals
            .iter()
            .map(|item| item.terminal_node_id.as_str())
            .collect();
        assert_eq!(affected, BTreeSet::from(["b", "leaf"]));
        assert_eq!(plan.affected_claim_roots.len(), 1);
        assert_eq!(
            plan.affected_claim_roots[0].affected_consumer_node_ids,
            vec!["a".to_owned(), "b".to_owned(), "root".to_owned()]
        );
    }

    #[test]
    fn changed_edge_invalidates_dependency_endpoint_and_its_descendants() {
        let index = chain_index();
        let roots = [root_set(
            "binding-1",
            "root",
            &["root", "a", "b", "leaf", "z"],
        )];
        let changed = BTreeSet::from(["e-root-a".to_owned()]);
        let plan = index
            .plan(&roots, &BTreeSet::new(), &changed, &BTreeSet::new(), false)
            .unwrap();
        let affected: BTreeSet<_> = plan
            .affected_terminals
            .iter()
            .map(|item| item.terminal_node_id.as_str())
            .collect();
        assert_eq!(affected, BTreeSet::from(["a", "b", "leaf"]));
        assert_eq!(plan.affected_claim_roots.len(), 1);
        assert_eq!(
            plan.affected_claim_roots[0].affected_consumer_node_ids,
            vec!["root".to_owned()]
        );
    }

    #[test]
    fn changed_edge_endpoint_replacement_uses_union_of_old_and_new_snapshots() {
        let previous = [
            edge("changed", "root", "a", "1"),
            edge("e-a-leaf", "a", "leaf-a", "1"),
        ];
        let next = [
            edge("changed", "root", "z", "2"),
            edge("e-z-leaf", "z", "leaf-z", "1"),
        ];
        let index = ReverseDependencyIndex::from_snapshots(&previous, &next).unwrap();
        let roots = [root_set(
            "binding-1",
            "root",
            &["root", "a", "leaf-a", "z", "leaf-z"],
        )];
        let changed = BTreeSet::from(["changed".to_owned()]);
        let plan = index
            .plan(&roots, &BTreeSet::new(), &changed, &BTreeSet::new(), false)
            .unwrap();
        let affected: BTreeSet<_> = plan
            .affected_terminals
            .iter()
            .map(|item| item.terminal_node_id.as_str())
            .collect();
        assert_eq!(affected, BTreeSet::from(["a", "leaf-a", "z", "leaf-z"]));
    }

    #[test]
    fn scope_change_reissues_refs_without_claiming_structural_rebuild() {
        let index = chain_index();
        let roots = [root_set(
            "binding-1",
            "root",
            &["root", "a", "b", "leaf", "z"],
        )];
        let scope_changed = BTreeSet::from(["binding-1".to_owned()]);
        let plan = index
            .plan(
                &roots,
                &BTreeSet::new(),
                &BTreeSet::new(),
                &scope_changed,
                false,
            )
            .unwrap();
        assert_eq!(plan.reissue_all_bindings, vec!["binding-1".to_owned()]);
        assert!(plan.full_rebuild_bindings.is_empty());
        assert!(plan.affected_terminals.is_empty());
    }

    #[test]
    fn global_semantic_change_forces_full_rebuild_for_every_binding() {
        let index = chain_index();
        let roots = [
            root_set("binding-b", "root", &["root", "a", "b", "leaf", "z"]),
            root_set("binding-a", "root", &["root", "a", "b", "leaf", "z"]),
        ];
        let plan = index
            .plan(
                &roots,
                &BTreeSet::new(),
                &BTreeSet::new(),
                &BTreeSet::new(),
                true,
            )
            .unwrap();
        assert_eq!(
            plan.full_rebuild_bindings,
            vec!["binding-a".to_owned(), "binding-b".to_owned()]
        );
        assert_eq!(
            plan.reissue_all_bindings,
            vec!["binding-a".to_owned(), "binding-b".to_owned()]
        );
        assert_eq!(plan.affected_claim_roots.len(), 2);
        assert!(
            plan.affected_claim_roots
                .iter()
                .all(|root| { root.causes == vec![ImpactCause::GlobalSemantics] })
        );
    }

    #[test]
    fn unreachable_change_does_not_invalidate_an_unrelated_root() {
        let index = chain_index();
        let roots = [root_set(
            "binding-1",
            "root",
            &["root", "a", "b", "leaf", "z"],
        )];
        let changed = BTreeSet::from(["unrelated".to_owned()]);
        let plan = index
            .plan(&roots, &changed, &BTreeSet::new(), &BTreeSet::new(), false)
            .unwrap();
        assert!(plan.affected_terminals.is_empty());
    }

    #[test]
    fn unknown_changed_edge_and_unknown_scope_binding_fail_closed() {
        let index = chain_index();
        let roots = [root_set("binding-1", "root", &["root", "a"])];
        assert_eq!(
            index.plan(
                &roots,
                &BTreeSet::new(),
                &BTreeSet::from(["missing-edge".to_owned()]),
                &BTreeSet::new(),
                false,
            ),
            Err(InvalidationError::UnknownChangedEdge("missing-edge".into()))
        );
        assert_eq!(
            index.plan(
                &roots,
                &BTreeSet::new(),
                &BTreeSet::new(),
                &BTreeSet::from(["missing-binding".to_owned()]),
                false,
            ),
            Err(InvalidationError::UnknownScopeBinding(
                "missing-binding".into()
            ))
        );
    }

    #[test]
    fn input_order_does_not_change_invalidation_plan() {
        let first_edges = [
            edge("e-root-a", "root", "a", "1"),
            edge("e-a-b", "a", "b", "1"),
            edge("e-b-leaf", "b", "leaf", "1"),
        ];
        let second_edges = [
            edge("e-b-leaf", "b", "leaf", "1"),
            edge("e-root-a", "root", "a", "1"),
            edge("e-a-b", "a", "b", "1"),
        ];
        let first = ReverseDependencyIndex::from_snapshots(&first_edges, &first_edges).unwrap();
        let second = ReverseDependencyIndex::from_snapshots(&second_edges, &second_edges).unwrap();
        let roots = [root_set("binding-1", "root", &["root", "a", "b", "leaf"])];
        let changed_nodes = BTreeSet::from(["a".to_owned()]);
        assert_eq!(
            first
                .plan(
                    &roots,
                    &changed_nodes,
                    &BTreeSet::new(),
                    &BTreeSet::new(),
                    false
                )
                .unwrap(),
            second
                .plan(
                    &roots,
                    &changed_nodes,
                    &BTreeSet::new(),
                    &BTreeSet::new(),
                    false
                )
                .unwrap()
        );
    }
}
