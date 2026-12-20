//! Exact structural diff between two fully built, content-addressed circuits.
//!
//! This is a correctness/reference layer for future incremental maintenance.
//! It compares two complete circuits; it does not implement partial rebuild,
//! persistent caching, or source-graph invalidation.

use crate::content_address::{ContentAddressError, ContentId, ScopeId, Sha256Digest};
use crate::witness_dag::WitnessCircuit;
use std::collections::BTreeSet;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TerminalChangeKind {
    Added,
    Removed,
    Changed,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TerminalChange {
    pub root_node_id: String,
    pub terminal_node_id: String,
    pub kind: TerminalChangeKind,
    pub previous_content_id: Option<ContentId>,
    pub next_content_id: Option<ContentId>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CircuitDiff {
    pub previous_scope_id: ScopeId,
    pub next_scope_id: ScopeId,
    pub scope_changed: bool,
    /// When true, every terminal reference must be reissued with the next
    /// ScopeId, even if its structural ContentId did not change.
    pub reissue_all_terminal_references: bool,
    /// Structural gates with identical content IDs in both complete circuits.
    /// This is a reuse candidate set, not proof that a cache was reused.
    pub reused_content_ids: Vec<ContentId>,
    pub added_content_ids: Vec<ContentId>,
    pub removed_content_ids: Vec<ContentId>,
    pub unchanged_terminal_keys: Vec<(String, String)>,
    pub changed_terminals: Vec<TerminalChange>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CircuitDiffError {
    ContentAddress(ContentAddressError),
}

impl From<ContentAddressError> for CircuitDiffError {
    fn from(value: ContentAddressError) -> Self {
        Self::ContentAddress(value)
    }
}

/// Compare two complete circuits using their canonical ContentIds and ScopeIds.
///
/// Matching ContentIds identify structurally equal gates. Scope changes are
/// handled separately: unchanged gates can be reused structurally, but a
/// WitnessReference is always the pair (ScopeId, ContentId), so a changed
/// scope requires every reference to be reissued.
pub fn diff_circuits<D: Sha256Digest>(
    previous: &WitnessCircuit,
    next: &WitnessCircuit,
    digest: &D,
) -> Result<CircuitDiff, CircuitDiffError> {
    let previous_addressed = previous.content_addressed(digest)?;
    let next_addressed = next.content_addressed(digest)?;

    let previous_scope_id = previous_addressed.scope_id();
    let next_scope_id = next_addressed.scope_id();
    let scope_changed = previous_scope_id != next_scope_id;

    let previous_gates: BTreeSet<ContentId> = previous_addressed
        .expression_ids()
        .iter()
        .copied()
        .collect();
    let next_gates: BTreeSet<ContentId> = next_addressed.expression_ids().iter().copied().collect();

    let reused_content_ids: BTreeSet<ContentId> =
        previous_gates.intersection(&next_gates).copied().collect();
    let added_content_ids: BTreeSet<ContentId> =
        next_gates.difference(&previous_gates).copied().collect();
    let removed_content_ids: BTreeSet<ContentId> =
        previous_gates.difference(&next_gates).copied().collect();

    let previous_terminals = previous_addressed.terminal_entries();
    let next_terminals = next_addressed.terminal_entries();
    let keys: BTreeSet<(String, String)> = previous_terminals
        .keys()
        .chain(next_terminals.keys())
        .cloned()
        .collect();

    let mut unchanged_terminal_keys = Vec::new();
    let mut changed_terminals = Vec::new();

    for (root_node_id, terminal_node_id) in keys {
        let key = (root_node_id.clone(), terminal_node_id.clone());
        let old_id = previous_terminals.get(&key).copied();
        let new_id = next_terminals.get(&key).copied();

        match (old_id, new_id) {
            (Some(previous_content_id), Some(next_content_id))
                if previous_content_id == next_content_id =>
            {
                unchanged_terminal_keys.push(key);
            }
            (None, Some(next_content_id)) => changed_terminals.push(TerminalChange {
                root_node_id,
                terminal_node_id,
                kind: TerminalChangeKind::Added,
                previous_content_id: None,
                next_content_id: Some(next_content_id),
            }),
            (Some(previous_content_id), None) => changed_terminals.push(TerminalChange {
                root_node_id,
                terminal_node_id,
                kind: TerminalChangeKind::Removed,
                previous_content_id: Some(previous_content_id),
                next_content_id: None,
            }),
            (Some(previous_content_id), Some(next_content_id)) => {
                changed_terminals.push(TerminalChange {
                    root_node_id,
                    terminal_node_id,
                    kind: TerminalChangeKind::Changed,
                    previous_content_id: Some(previous_content_id),
                    next_content_id: Some(next_content_id),
                });
            }
            (None, None) => unreachable!("key comes from at least one terminal map"),
        }
    }

    Ok(CircuitDiff {
        previous_scope_id,
        next_scope_id,
        scope_changed,
        reissue_all_terminal_references: scope_changed,
        reused_content_ids: reused_content_ids.into_iter().collect(),
        added_content_ids: added_content_ids.into_iter().collect(),
        removed_content_ids: removed_content_ids.into_iter().collect(),
        unchanged_terminal_keys,
        changed_terminals,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::witness_dag::{CircuitContext, InputEdge};

    struct TestDigest;

    impl Sha256Digest for TestDigest {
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

    fn circuit(snapshot_byte: char, left_version: &str) -> WitnessCircuit {
        let context = CircuitContext {
            binding_id: "binding-diff".into(),
            snapshot_header_sha256: snapshot_byte.to_string().repeat(64),
            role_binding_sha256: "b".repeat(64),
            role_root_node_ids: vec!["root".into()],
            graph_snapshot_sha256: snapshot_byte.to_string().repeat(64),
            relation_policy_sha256: "c".repeat(64),
            relation_policy_record_sha256: "d".repeat(64),
            projection_records_sha256: "e".repeat(64),
            as_of_valid_time_unix: 100,
            snapshot_transaction_time_unix: 200,
        };
        let nodes = vec!["root".into(), "left".into(), "right".into(), "leaf".into()];
        let edges = vec![
            InputEdge {
                edge_id: "e-root-left".into(),
                edge_version: left_version.into(),
                dependent_node_id: "root".into(),
                dependency_node_id: "left".into(),
            },
            InputEdge {
                edge_id: "e-root-right".into(),
                edge_version: "1".into(),
                dependent_node_id: "root".into(),
                dependency_node_id: "right".into(),
            },
            InputEdge {
                edge_id: "e-left-leaf".into(),
                edge_version: "1".into(),
                dependent_node_id: "left".into(),
                dependency_node_id: "leaf".into(),
            },
            InputEdge {
                edge_id: "e-right-leaf".into(),
                edge_version: "1".into(),
                dependent_node_id: "right".into(),
                dependency_node_id: "leaf".into(),
            },
        ];
        WitnessCircuit::build(context, &["root".into()], &nodes, &edges).unwrap()
    }

    #[test]
    fn metadata_only_snapshot_change_reuses_structure_but_reissues_scope() {
        let previous = circuit('a', "1");
        let next = circuit('f', "1");
        let diff = diff_circuits(&previous, &next, &TestDigest).unwrap();

        assert!(diff.scope_changed);
        assert!(diff.reissue_all_terminal_references);
        assert!(diff.added_content_ids.is_empty());
        assert!(diff.removed_content_ids.is_empty());
        assert_eq!(diff.reused_content_ids.len(), previous.expression_count());
        assert_eq!(diff.changed_terminals.len(), 0);
        assert_eq!(diff.unchanged_terminal_keys.len(), 4);
    }

    #[test]
    fn local_edge_version_change_invalidates_only_dependent_terminal_families() {
        let previous = circuit('a', "1");
        let next = circuit('f', "2");
        let diff = diff_circuits(&previous, &next, &TestDigest).unwrap();

        assert!(diff.scope_changed);
        assert!(diff.reissue_all_terminal_references);
        let changed: BTreeSet<_> = diff
            .changed_terminals
            .iter()
            .map(|item| (item.root_node_id.as_str(), item.terminal_node_id.as_str()))
            .collect();
        assert!(changed.contains(&("root", "left")));
        assert!(changed.contains(&("root", "leaf")));
        assert!(!changed.contains(&("root", "right")));
        assert!(diff.reused_content_ids.len() > 0);
        assert!(diff.added_content_ids.len() > 0);
        assert!(diff.removed_content_ids.len() > 0);
    }

    #[test]
    fn scope_change_and_structural_change_are_reported_independently() {
        let previous = circuit('a', "1");
        let next = circuit('a', "2");
        let diff = diff_circuits(&previous, &next, &TestDigest).unwrap();

        assert!(!diff.scope_changed);
        assert!(!diff.reissue_all_terminal_references);
        assert!(diff.added_content_ids.len() > 0);
        assert!(diff.removed_content_ids.len() > 0);
    }

    #[test]
    fn identical_circuits_have_no_structural_or_scope_delta() {
        let previous = circuit('a', "1");
        let next = circuit('a', "1");
        let diff = diff_circuits(&previous, &next, &TestDigest).unwrap();

        assert!(!diff.scope_changed);
        assert!(diff.added_content_ids.is_empty());
        assert!(diff.removed_content_ids.is_empty());
        assert!(diff.changed_terminals.is_empty());
        assert_eq!(diff.unchanged_terminal_keys.len(), 4);
    }
}
