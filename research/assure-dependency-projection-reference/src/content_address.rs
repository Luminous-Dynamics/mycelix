//! Canonical content identifiers for the experimental witness circuit.
//!
//! This module defines deterministic, domain-separated gate bytes and an
//! adapter contract for an externally supplied SHA-256 implementation.
//! It deliberately contains no cryptographic hash implementation.
//!
//! Production callers MUST provide a vetted SHA-256 implementation and
//! verify it against published SHA-256 test vectors. The test-only digest
//! below is not cryptographic and MUST NOT be used for assurance receipts.

use crate::witness_dag::{ExprId, ExprNode, WitnessCircuit};
use std::collections::BTreeMap;

const DOMAIN: &[u8] = b"MYCELIX-ASSURE-WITNESS-GATE\0";
const CANONICAL_VERSION: u16 = 1;

/// Adapter for a vetted SHA-256 implementation.
///
/// The implementation is supplied by the embedding application so this
/// reference crate does not own or reimplement cryptographic primitives.
pub trait Sha256Digest {
    fn sha256(&self, canonical_bytes: &[u8]) -> [u8; 32];
}

/// Stable SHA-256 content identifier for one canonical gate.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct ContentId(pub [u8; 32]);

impl ContentId {
    pub fn as_bytes(&self) -> &[u8; 32] {
        &self.0
    }

    pub fn to_hex(self) -> String {
        const HEX: &[u8; 16] = b"0123456789abcdef";
        let mut output = String::with_capacity(64);
        for byte in self.0 {
            output.push(HEX[(byte >> 4) as usize] as char);
            output.push(HEX[(byte & 0x0f) as usize] as char);
        }
        output
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ContentAddressError {
    UnknownExpression,
    NonTopologicalReference,
    ChoiceArity,
    DuplicateChoiceAlternative,
    InvalidContextDigest,
    CanonicalFieldTooLong,
    DigestCollision,
}

/// A reproducible, content-addressed view of a locally built witness circuit.
///
/// expression_ids retain the original build-local index order for audit
/// correlation. terminal_ids are stable across equivalent rebuilds when
/// the same SHA-256 algorithm and canonicalization version are used.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ContentAddressedWitnessCircuit {
    binding_id: String,
    expression_ids: Vec<ContentId>,
    terminal_ids: BTreeMap<(String, String), ContentId>,
}

impl ContentAddressedWitnessCircuit {
    pub fn binding_id(&self) -> &str {
        &self.binding_id
    }

    pub fn expression_ids(&self) -> &[ContentId] {
        &self.expression_ids
    }

    pub fn terminal_id(&self, root: &str, terminal: &str) -> Option<ContentId> {
        self.terminal_ids
            .get(&(root.to_owned(), terminal.to_owned()))
            .copied()
    }
}

impl WitnessCircuit {
    /// Derive canonical SHA-256 identifiers for every gate in the circuit.
    ///
    /// Parent references are encoded using their already-derived content
    /// identifiers, never build-local ExprId values. Choice alternatives
    /// are sorted by content identifier before encoding. A digest collision
    /// between different canonical gate encodings fails closed.
    pub fn content_addressed<D: Sha256Digest>(
        &self,
        digest: &D,
    ) -> Result<ContentAddressedWitnessCircuit, ContentAddressError> {
        let mut expression_ids = Vec::with_capacity(self.expression_count());
        let mut seen: BTreeMap<ContentId, Vec<u8>> = BTreeMap::new();

        for (index, expression) in self.expression_nodes().iter().enumerate() {
            let canonical = canonical_gate_bytes(expression, index, &expression_ids)?;
            let content_id = ContentId(digest.sha256(&canonical));

            if let Some(previous) = seen.get(&content_id) {
                if previous != &canonical {
                    return Err(ContentAddressError::DigestCollision);
                }
            } else {
                seen.insert(content_id, canonical);
            }

            expression_ids.push(content_id);
        }

        let mut terminal_ids = BTreeMap::new();
        for ((root, terminal), expression_id) in self.terminal_expressions() {
            let index = usize::try_from(*expression_id)
                .map_err(|_| ContentAddressError::UnknownExpression)?;
            let content_id = *expression_ids
                .get(index)
                .ok_or(ContentAddressError::UnknownExpression)?;
            terminal_ids.insert((root.clone(), terminal.clone()), content_id);
        }

        Ok(ContentAddressedWitnessCircuit {
            binding_id: self.binding_id().to_owned(),
            expression_ids,
            terminal_ids,
        })
    }
}

fn canonical_gate_bytes(
    expression: &ExprNode,
    current_index: usize,
    prior_ids: &[ContentId],
) -> Result<Vec<u8>, ContentAddressError> {
    let mut output = Vec::with_capacity(192);
    output.extend_from_slice(DOMAIN);
    output.extend_from_slice(&CANONICAL_VERSION.to_be_bytes());
    // The digest algorithm is part of the domain, not a caller-selected label.
    output.extend_from_slice(b"sha-256\0");

    match expression {
        ExprNode::Root {
            binding_id,
            root_node_id,
            graph_snapshot_sha256,
            relation_policy_sha256,
            as_of_valid_time_unix,
            snapshot_transaction_time_unix,
        } => {
            output.push(0x01);
            append_string(&mut output, binding_id)?;
            append_string(&mut output, root_node_id)?;
            append_hex_digest(&mut output, graph_snapshot_sha256)?;
            append_hex_digest(&mut output, relation_policy_sha256)?;
            output.extend_from_slice(&as_of_valid_time_unix.to_be_bytes());
            output.extend_from_slice(&snapshot_transaction_time_unix.to_be_bytes());
        }
        ExprNode::Extend {
            parent,
            edge_id,
            edge_version,
            target_node_id,
        } => {
            output.push(0x02);
            let parent_id = prior_id(*parent, current_index, prior_ids)?;
            output.extend_from_slice(parent_id.as_bytes());
            append_string(&mut output, edge_id)?;
            append_string(&mut output, edge_version)?;
            append_string(&mut output, target_node_id)?;
        }
        ExprNode::Choice { alternatives } => {
            if alternatives.len() < 2 {
                return Err(ContentAddressError::ChoiceArity);
            }
            output.push(0x03);
            let mut alternative_ids = Vec::with_capacity(alternatives.len());
            for alternative in alternatives {
                alternative_ids.push(*prior_id(*alternative, current_index, prior_ids)?);
            }
            alternative_ids.sort();
            if alternative_ids.windows(2).any(|pair| pair[0] == pair[1]) {
                return Err(ContentAddressError::DuplicateChoiceAlternative);
            }
            let count = u32::try_from(alternative_ids.len())
                .map_err(|_| ContentAddressError::CanonicalFieldTooLong)?;
            output.extend_from_slice(&count.to_be_bytes());
            for alternative_id in alternative_ids {
                output.extend_from_slice(alternative_id.as_bytes());
            }
        }
    }

    Ok(output)
}

fn prior_id(
    expression_id: ExprId,
    current_index: usize,
    prior_ids: &[ContentId],
) -> Result<&ContentId, ContentAddressError> {
    let index = usize::try_from(expression_id)
        .map_err(|_| ContentAddressError::UnknownExpression)?;
    if index >= current_index {
        return Err(ContentAddressError::NonTopologicalReference);
    }
    prior_ids
        .get(index)
        .ok_or(ContentAddressError::UnknownExpression)
}

fn append_string(output: &mut Vec<u8>, value: &str) -> Result<(), ContentAddressError> {
    let length = u32::try_from(value.len())
        .map_err(|_| ContentAddressError::CanonicalFieldTooLong)?;
    output.extend_from_slice(&length.to_be_bytes());
    output.extend_from_slice(value.as_bytes());
    Ok(())
}

fn append_hex_digest(output: &mut Vec<u8>, value: &str) -> Result<(), ContentAddressError> {
    if value.len() != 64 {
        return Err(ContentAddressError::InvalidContextDigest);
    }

    let bytes = value.as_bytes();
    for pair in bytes.chunks_exact(2) {
        let high = hex_nibble(pair[0]).ok_or(ContentAddressError::InvalidContextDigest)?;
        let low = hex_nibble(pair[1]).ok_or(ContentAddressError::InvalidContextDigest)?;
        output.push((high << 4) | low);
    }
    Ok(())
}

fn hex_nibble(value: u8) -> Option<u8> {
    match value {
        b'0'..=b'9' => Some(value - b'0'),
        b'a'..=b'f' => Some(value - b'a' + 10),
        b'A'..=b'F' => Some(value - b'A' + 10),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::witness_dag::{CircuitContext, InputEdge};

    /// Deterministic test double only; this is NOT SHA-256 and is not suitable
    /// for production identifiers or security claims.
    struct TestDigest;

    impl Sha256Digest for TestDigest {
        fn sha256(&self, bytes: &[u8]) -> [u8; 32] {
            let mut output = [0u8; 32];
            for (index, byte) in bytes.iter().enumerate() {
                let slot = index % output.len();
                output[slot] = output[slot]
                    .wrapping_mul(31)
                    .wrapping_add(*byte)
                    .wrapping_add(index as u8);
            }
            output
        }
    }

    struct ConstantDigest;

    impl Sha256Digest for ConstantDigest {
        fn sha256(&self, _bytes: &[u8]) -> [u8; 32] {
            [0u8; 32]
        }
    }

    fn edge(id: &str, from: &str, to: &str) -> InputEdge {
        InputEdge {
            edge_id: id.into(),
            edge_version: "1".into(),
            dependent_node_id: from.into(),
            dependency_node_id: to.into(),
        }
    }

    fn build(snapshot_digest: &str, reverse: bool) -> WitnessCircuit {
        let roots = vec!["root".to_owned()];
        let nodes = vec!["root".to_owned(), "a".to_owned(), "b".to_owned(), "sink".to_owned()];
        let mut edges = vec![
            edge("root-a", "root", "a"),
            edge("root-b", "root", "b"),
            edge("a-sink", "a", "sink"),
            edge("b-sink", "b", "sink"),
        ];
        if reverse {
            edges.reverse();
        }

        WitnessCircuit::build(
            CircuitContext {
                binding_id: "binding-1".into(),
                graph_snapshot_sha256: snapshot_digest.into(),
                relation_policy_sha256: "b".repeat(64),
                as_of_valid_time_unix: 100,
                snapshot_transaction_time_unix: 120,
            },
            &roots,
            &nodes,
            &edges,
        )
        .unwrap()
    }

    #[test]
    fn content_ids_are_reproducible_under_input_order_changes() {
        let first = build(&"a".repeat(64), false)
            .content_addressed(&TestDigest)
            .unwrap();
        let second = build(&"a".repeat(64), true)
            .content_addressed(&TestDigest)
            .unwrap();

        assert_eq!(first.expression_ids(), second.expression_ids());
        assert_eq!(
            first.terminal_id("root", "sink"),
            second.terminal_id("root", "sink")
        );
    }

    #[test]
    fn snapshot_context_change_rebinds_root_and_descendant_ids() {
        let first = build(&"a".repeat(64), false)
            .content_addressed(&TestDigest)
            .unwrap();
        let second = build(&"c".repeat(64), false)
            .content_addressed(&TestDigest)
            .unwrap();

        assert_ne!(first.expression_ids()[0], second.expression_ids()[0]);
        assert_ne!(
            first.terminal_id("root", "sink"),
            second.terminal_id("root", "sink")
        );
    }

    #[test]
    fn digest_collision_between_distinct_gates_fails_closed() {
        let graph = build(&"a".repeat(64), false);
        assert_eq!(
            graph.content_addressed(&ConstantDigest),
            Err(ContentAddressError::DigestCollision)
        );
    }

    #[test]
    fn content_id_hex_is_fixed_width_lowercase() {
        let id = ContentId([0xab; 32]);
        assert_eq!(id.to_hex(), "ab".repeat(32));
        assert_eq!(id.as_bytes(), &[0xab; 32]);
    }

    #[test]
    fn length_prefix_encoding_distinguishes_ambiguous_field_boundaries() {
        let first = ExprNode::Root {
            binding_id: "ab".into(),
            root_node_id: "c".into(),
            graph_snapshot_sha256: "a".repeat(64),
            relation_policy_sha256: "b".repeat(64),
            as_of_valid_time_unix: 1,
            snapshot_transaction_time_unix: 2,
        };
        let second = ExprNode::Root {
            binding_id: "a".into(),
            root_node_id: "bc".into(),
            graph_snapshot_sha256: "a".repeat(64),
            relation_policy_sha256: "b".repeat(64),
            as_of_valid_time_unix: 1,
            snapshot_transaction_time_unix: 2,
        };

        assert_ne!(
            canonical_gate_bytes(&first, 0, &[]).unwrap(),
            canonical_gate_bytes(&second, 0, &[]).unwrap()
        );
    }
}
