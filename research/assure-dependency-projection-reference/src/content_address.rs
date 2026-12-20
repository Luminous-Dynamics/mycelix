//! Canonical content identifiers for the experimental witness circuit.
//!
//! This module defines deterministic, domain-separated gate bytes and an
//! adapter contract for an externally supplied SHA-256 implementation.
//! It deliberately contains no cryptographic hash implementation.
//!
//! Production callers MUST provide a vetted SHA-256 implementation and
//! verify it against published SHA-256 test vectors. The test-only digest
//! below is not cryptographic and MUST NOT be used for assurance receipts.

use crate::witness_dag::{CircuitContext, ExprId, ExprNode, WitnessCircuit};
use std::collections::BTreeMap;

const DOMAIN: &[u8] = b"MYCELIX-ASSURE-WITNESS-GATE\0";
const SCOPE_DOMAIN: &[u8] = b"MYCELIX-ASSURE-WITNESS-SCOPE\0";
const CANONICAL_VERSION: u16 = 1;
const SCOPE_ENCODING_VERSION: u16 = 3;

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
        hex_digest(self.0)
    }
}

/// Separate type for an attestation-scope commitment. It cannot be passed
/// where a structural gate ContentId is expected.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct ScopeId(pub [u8; 32]);

impl ScopeId {
    pub fn as_bytes(&self) -> &[u8; 32] {
        &self.0
    }

    pub fn to_hex(self) -> String {
        hex_digest(self.0)
    }
}

fn hex_digest(bytes: [u8; 32]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut output = String::with_capacity(64);
    for byte in bytes {
        output.push(HEX[(byte >> 4) as usize] as char);
        output.push(HEX[(byte & 0x0f) as usize] as char);
    }
    output
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ContentAddressError {
    UnknownExpression,
    NonTopologicalReference,
    ChoiceArity,
    DuplicateChoiceAlternative,
    InvalidContextDigest,
    ContextMismatch,
    EmptyRootSet,
    CanonicalFieldTooLong,
    DigestCollision,
}

/// A reference to structural content inside one exact attestation scope.
/// Consumers must carry both identifiers; a structural ID alone is not a
/// claim that the expression belongs to a particular snapshot or role.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct WitnessReference {
    scope_id: ScopeId,
    expression_id: ContentId,
}

impl WitnessReference {
    pub fn scope_id(&self) -> ScopeId {
        self.scope_id
    }
    pub fn expression_id(&self) -> ContentId {
        self.expression_id
    }
}

/// A reproducible, content-addressed view of a locally built witness circuit.
/// Structural gate IDs can be reused when unchanged graph paths recur. The
/// scope ID binds those gates to the exact role, snapshot, policy and times.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ContentAddressedWitnessCircuit {
    binding_id: String,
    scope_id: ScopeId,
    expression_ids: Vec<ContentId>,
    terminal_ids: BTreeMap<(String, String), ContentId>,
}

impl ContentAddressedWitnessCircuit {
    pub fn binding_id(&self) -> &str {
        &self.binding_id
    }

    pub fn scope_id(&self) -> ScopeId {
        self.scope_id
    }

    pub fn expression_ids(&self) -> &[ContentId] {
        &self.expression_ids
    }

    pub fn terminal_entries(&self) -> &BTreeMap<(String, String), ContentId> {
        &self.terminal_ids
    }


    pub fn terminal_content_id(&self, root: &str, terminal: &str) -> Option<ContentId> {
        self.terminal_ids
            .get(&(root.to_owned(), terminal.to_owned()))
            .copied()
    }

    pub fn terminal_reference(&self, root: &str, terminal: &str) -> Option<WitnessReference> {
        self.terminal_content_id(root, terminal)
            .map(|expression_id| WitnessReference {
                scope_id: self.scope_id,
                expression_id,
            })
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
        let mut root_commitments: Vec<(String, ContentId)> = Vec::new();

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

            if let ExprNode::Root {
                binding_id,
                root_node_id,
                graph_snapshot_sha256,
                relation_policy_sha256,
                as_of_valid_time_unix,
                snapshot_transaction_time_unix,
            } = expression
            {
                let context = self.context();
                if binding_id != &context.binding_id
                    || graph_snapshot_sha256 != &context.graph_snapshot_sha256
                    || relation_policy_sha256 != &context.relation_policy_sha256
                    || as_of_valid_time_unix != &context.as_of_valid_time_unix
                    || snapshot_transaction_time_unix != &context.snapshot_transaction_time_unix
                {
                    return Err(ContentAddressError::ContextMismatch);
                }
                root_commitments.push((root_node_id.clone(), content_id));
            }
            expression_ids.push(content_id);
        }

        if root_commitments.is_empty() {
            return Err(ContentAddressError::EmptyRootSet);
        }
        root_commitments.sort_by(|left, right| left.0.cmp(&right.0));
        if root_commitments
            .windows(2)
            .any(|pair| pair[0].0 == pair[1].0)
        {
            return Err(ContentAddressError::ContextMismatch);
        }
        let scope_bytes = canonical_scope_bytes(self.context(), &root_commitments)?;
        let scope_id = ScopeId(digest.sha256(&scope_bytes));
        if seen.contains_key(&ContentId(scope_id.0)) {
            return Err(ContentAddressError::DigestCollision);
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
            scope_id,
            expression_ids,
            terminal_ids,
        })
    }
}

pub(crate) fn canonical_gate_bytes(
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
        ExprNode::Root { root_node_id, .. } => {
            // Structural identity only. Role/snapshot/time binding is carried
            // by the separate scope envelope below.
            output.push(0x01);
            append_string(&mut output, root_node_id)?;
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

pub(crate) fn canonical_scope_bytes(
    context: &CircuitContext,
    roots: &[(String, ContentId)],
) -> Result<Vec<u8>, ContentAddressError> {
    let mut output = Vec::with_capacity(192 + roots.len() * 40);
    output.extend_from_slice(SCOPE_DOMAIN);
    output.extend_from_slice(&SCOPE_ENCODING_VERSION.to_be_bytes());
    output.extend_from_slice(b"sha-256\0");
    append_string(&mut output, &context.binding_id)?;
    append_hex_digest(&mut output, &context.snapshot_header_sha256)?;
    append_hex_digest(&mut output, &context.role_binding_sha256)?;
    append_hex_digest(&mut output, &context.graph_snapshot_sha256)?;
    append_hex_digest(&mut output, &context.relation_policy_sha256)?;
    append_hex_digest(&mut output, &context.relation_policy_record_sha256)?;
    append_hex_digest(&mut output, &context.projection_records_sha256)?;
    output.extend_from_slice(&context.as_of_valid_time_unix.to_be_bytes());
    output.extend_from_slice(&context.snapshot_transaction_time_unix.to_be_bytes());
    let count =
        u32::try_from(roots.len()).map_err(|_| ContentAddressError::CanonicalFieldTooLong)?;
    output.extend_from_slice(&count.to_be_bytes());
    for (root_node_id, root_content_id) in roots {
        append_string(&mut output, root_node_id)?;
        output.extend_from_slice(root_content_id.as_bytes());
    }
    Ok(output)
}

fn prior_id(
    expression_id: ExprId,
    current_index: usize,
    prior_ids: &[ContentId],
) -> Result<&ContentId, ContentAddressError> {
    let index =
        usize::try_from(expression_id).map_err(|_| ContentAddressError::UnknownExpression)?;
    if index >= current_index {
        return Err(ContentAddressError::NonTopologicalReference);
    }
    prior_ids
        .get(index)
        .ok_or(ContentAddressError::UnknownExpression)
}

fn append_string(output: &mut Vec<u8>, value: &str) -> Result<(), ContentAddressError> {
    let length =
        u32::try_from(value.len()).map_err(|_| ContentAddressError::CanonicalFieldTooLong)?;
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
        build_with_context(
            CircuitContext {
                binding_id: "binding-1".into(),
                snapshot_header_sha256: snapshot_digest.into(),
                role_binding_sha256: "d".repeat(64),
                role_root_node_ids: vec!["root".into()],
                graph_snapshot_sha256: snapshot_digest.into(),
                relation_policy_sha256: "b".repeat(64),
                relation_policy_record_sha256: "e".repeat(64),
                projection_records_sha256: "f".repeat(64),
                as_of_valid_time_unix: 100,
                snapshot_transaction_time_unix: 120,
            },
            reverse,
        )
    }

    fn build_with_context(context: CircuitContext, reverse: bool) -> WitnessCircuit {
        let roots = vec!["root".to_owned()];
        let nodes = vec![
            "root".to_owned(),
            "a".to_owned(),
            "b".to_owned(),
            "sink".to_owned(),
        ];
        let mut edges = vec![
            edge("root-a", "root", "a"),
            edge("root-b", "root", "b"),
            edge("a-sink", "a", "sink"),
            edge("b-sink", "b", "sink"),
        ];
        if reverse {
            edges.reverse();
        }

        WitnessCircuit::build(context, &roots, &nodes, &edges).unwrap()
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
            first.terminal_content_id("root", "sink"),
            second.terminal_content_id("root", "sink")
        );
        assert_eq!(first.scope_id(), second.scope_id());
    }

    #[test]
    fn snapshot_context_change_preserves_structure_but_changes_scope() {
        let first = build(&"a".repeat(64), false)
            .content_addressed(&TestDigest)
            .unwrap();
        let second = build(&"c".repeat(64), false)
            .content_addressed(&TestDigest)
            .unwrap();

        assert_eq!(first.expression_ids(), second.expression_ids());
        assert_ne!(first.scope_id(), second.scope_id());
        let first_reference = first.terminal_reference("root", "sink").unwrap();
        let second_reference = second.terminal_reference("root", "sink").unwrap();
        assert_eq!(
            first_reference.expression_id(),
            second_reference.expression_id()
        );
        assert_ne!(first_reference.scope_id(), second_reference.scope_id());
    }

    #[test]
    fn header_and_role_binding_changes_rebind_scope_not_structure() {
        let base = CircuitContext {
            binding_id: "binding-1".into(),
            snapshot_header_sha256: "a".repeat(64),
            role_binding_sha256: "d".repeat(64),
            role_root_node_ids: vec!["root".into()],
            graph_snapshot_sha256: "b".repeat(64),
            relation_policy_sha256: "c".repeat(64),
            relation_policy_record_sha256: "e".repeat(64),
            projection_records_sha256: "f".repeat(64),
            as_of_valid_time_unix: 100,
            snapshot_transaction_time_unix: 120,
        };
        let alternate_header = CircuitContext {
            snapshot_header_sha256: "e".repeat(64),
            ..base.clone()
        };
        let alternate_role = CircuitContext {
            role_binding_sha256: "f".repeat(64),
            ..base.clone()
        };
        let alternate_policy_record = CircuitContext {
            relation_policy_record_sha256: "f".repeat(64),
            ..base.clone()
        };

        let base_ids = build_with_context(base, false)
            .content_addressed(&TestDigest)
            .unwrap();
        let header_ids = build_with_context(alternate_header, false)
            .content_addressed(&TestDigest)
            .unwrap();
        let role_ids = build_with_context(alternate_role, false)
            .content_addressed(&TestDigest)
            .unwrap();
        let policy_record_ids = build_with_context(alternate_policy_record, false)
            .content_addressed(&TestDigest)
            .unwrap();

        assert_eq!(base_ids.expression_ids(), header_ids.expression_ids());
        assert_eq!(base_ids.expression_ids(), role_ids.expression_ids());
        assert_ne!(base_ids.scope_id(), header_ids.scope_id());
        assert_ne!(base_ids.scope_id(), role_ids.scope_id());
        assert_eq!(
            base_ids.expression_ids(),
            policy_record_ids.expression_ids()
        );
        assert_ne!(base_ids.scope_id(), policy_record_ids.scope_id());
    }

    #[test]
    fn root_gate_bytes_match_canonical_v1_vector() {
        let root = ExprNode::Root {
            binding_id: "ignored-by-structural-id".into(),
            root_node_id: "root".into(),
            graph_snapshot_sha256: "a".repeat(64),
            relation_policy_sha256: "b".repeat(64),
            relation_policy_record_sha256: "e".repeat(64),
            projection_records_sha256: "f".repeat(64),
            as_of_valid_time_unix: 100,
            snapshot_transaction_time_unix: 120,
        };

        let actual = canonical_gate_bytes(&root, 0, &[]).unwrap();
        let mut expected = b"MYCELIX-ASSURE-WITNESS-GATE\0".to_vec();
        expected.extend_from_slice(&1u16.to_be_bytes());
        expected.extend_from_slice(b"sha-256\0");
        expected.push(0x01);
        expected.extend_from_slice(&4u32.to_be_bytes());
        expected.extend_from_slice(b"root");
        assert_eq!(actual, expected);
    }

    #[test]
    fn extend_gate_bytes_match_canonical_v1_vector() {
        let parent = ContentId([
            0x70, 0x94, 0x0c, 0xc5, 0x08, 0x76, 0x85, 0x38, 0xd6, 0x4b, 0x82, 0xbd, 0xf1, 0x55,
            0x70, 0x38, 0xb1, 0xf6, 0x74, 0x41, 0x02, 0x08, 0xe7, 0x17, 0xa4, 0x90, 0x2e, 0x01,
            0x39, 0x1d, 0x6f, 0xd1,
        ]);
        let extend = ExprNode::Extend {
            parent: 0,
            edge_id: "edge-a".into(),
            edge_version: "1".into(),
            target_node_id: "a".into(),
        };

        let actual = canonical_gate_bytes(&extend, 1, &[parent]).unwrap();
        let mut expected = b"MYCELIX-ASSURE-WITNESS-GATE\0".to_vec();
        expected.extend_from_slice(&1u16.to_be_bytes());
        expected.extend_from_slice(b"sha-256\0");
        expected.push(0x02);
        expected.extend_from_slice(&[
            0x70, 0x94, 0x0c, 0xc5, 0x08, 0x76, 0x85, 0x38, 0xd6, 0x4b, 0x82, 0xbd, 0xf1, 0x55,
            0x70, 0x38, 0xb1, 0xf6, 0x74, 0x41, 0x02, 0x08, 0xe7, 0x17, 0xa4, 0x90, 0x2e, 0x01,
            0x39, 0x1d, 0x6f, 0xd1,
        ]);
        expected.extend_from_slice(&6u32.to_be_bytes());
        expected.extend_from_slice(b"edge-a");
        expected.extend_from_slice(&1u32.to_be_bytes());
        expected.extend_from_slice(b"1");
        expected.extend_from_slice(&1u32.to_be_bytes());
        expected.extend_from_slice(b"a");
        assert_eq!(actual, expected);
    }

    #[test]
    fn choice_gate_bytes_sort_content_ids_canonically() {
        let choice = ExprNode::Choice {
            alternatives: vec![0, 1],
        };
        let prior_ids = [
            ContentId([
                0x42, 0xec, 0x7d, 0x06, 0xdc, 0x01, 0x34, 0x62, 0x4c, 0xec, 0x91, 0x4a, 0x54, 0x94,
                0xda, 0x14, 0x36, 0xfb, 0xf0, 0x96, 0x39, 0xe8, 0xb5, 0x28, 0x68, 0xda, 0xf1, 0x66,
                0x4d, 0x32, 0x9a, 0xd8,
            ]),
            ContentId([
                0x0f, 0xf6, 0x26, 0xe6, 0xf1, 0x65, 0xc6, 0xc3, 0x0c, 0x1a, 0xc0, 0x9a, 0x54, 0x13,
                0x33, 0x3f, 0xe6, 0x1f, 0x49, 0x7e, 0xe1, 0xa7, 0x42, 0x0b, 0xd7, 0x87, 0x78, 0x8c,
                0xfa, 0xa8, 0x29, 0x55,
            ]),
        ];

        let actual = canonical_gate_bytes(&choice, 2, &prior_ids).unwrap();
        let mut expected = b"MYCELIX-ASSURE-WITNESS-GATE\0".to_vec();
        expected.extend_from_slice(&1u16.to_be_bytes());
        expected.extend_from_slice(b"sha-256\0");
        expected.push(0x03);
        expected.extend_from_slice(&2u32.to_be_bytes());
        expected.extend_from_slice(&[
            0x0f, 0xf6, 0x26, 0xe6, 0xf1, 0x65, 0xc6, 0xc3, 0x0c, 0x1a, 0xc0, 0x9a, 0x54, 0x13,
            0x33, 0x3f, 0xe6, 0x1f, 0x49, 0x7e, 0xe1, 0xa7, 0x42, 0x0b, 0xd7, 0x87, 0x78, 0x8c,
            0xfa, 0xa8, 0x29, 0x55,
        ]);
        expected.extend_from_slice(&[
            0x42, 0xec, 0x7d, 0x06, 0xdc, 0x01, 0x34, 0x62, 0x4c, 0xec, 0x91, 0x4a, 0x54, 0x94,
            0xda, 0x14, 0x36, 0xfb, 0xf0, 0x96, 0x39, 0xe8, 0xb5, 0x28, 0x68, 0xda, 0xf1, 0x66,
            0x4d, 0x32, 0x9a, 0xd8,
        ]);
        assert_eq!(actual, expected);
    }

    #[test]
    fn scope_bytes_match_canonical_v3_vector() {
        let context = CircuitContext {
            binding_id: "binding-1".into(),
            snapshot_header_sha256: "a".repeat(64),
            role_binding_sha256: "d".repeat(64),
            role_root_node_ids: vec!["root".into()],
            graph_snapshot_sha256: "b".repeat(64),
            relation_policy_sha256: "c".repeat(64),
            relation_policy_record_sha256: "e".repeat(64),
            projection_records_sha256: "f".repeat(64),
            as_of_valid_time_unix: 100,
            snapshot_transaction_time_unix: 120,
        };
        let roots = vec![(
            "root".to_owned(),
            ContentId([
                0x70, 0x94, 0x0c, 0xc5, 0x08, 0x76, 0x85, 0x38, 0xd6, 0x4b, 0x82, 0xbd, 0xf1, 0x55,
                0x70, 0x38, 0xb1, 0xf6, 0x74, 0x41, 0x02, 0x08, 0xe7, 0x17, 0xa4, 0x90, 0x2e, 0x01,
                0x39, 0x1d, 0x6f, 0xd1,
            ]),
        )];

        let actual = canonical_scope_bytes(&context, &roots).unwrap();
        let mut expected = b"MYCELIX-ASSURE-WITNESS-SCOPE\0".to_vec();
        expected.extend_from_slice(&3u16.to_be_bytes());
        expected.extend_from_slice(b"sha-256\0");
        expected.extend_from_slice(&9u32.to_be_bytes());
        expected.extend_from_slice(b"binding-1");
        expected.extend_from_slice(&[0xaa; 32]);
        expected.extend_from_slice(&[0xdd; 32]);
        expected.extend_from_slice(&[0xbb; 32]);
        expected.extend_from_slice(&[0xcc; 32]);
        expected.extend_from_slice(&[0xee; 32]);
        expected.extend_from_slice(&[0xff; 32]);
        expected.extend_from_slice(&100u64.to_be_bytes());
        expected.extend_from_slice(&120u64.to_be_bytes());
        expected.extend_from_slice(&1u32.to_be_bytes());
        expected.extend_from_slice(&4u32.to_be_bytes());
        expected.extend_from_slice(b"root");
        expected.extend_from_slice(&[
            0x70, 0x94, 0x0c, 0xc5, 0x08, 0x76, 0x85, 0x38, 0xd6, 0x4b, 0x82, 0xbd, 0xf1, 0x55,
            0x70, 0x38, 0xb1, 0xf6, 0x74, 0x41, 0x02, 0x08, 0xe7, 0x17, 0xa4, 0x90, 0x2e, 0x01,
            0x39, 0x1d, 0x6f, 0xd1,
        ]);
        assert_eq!(actual, expected);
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
    fn scope_gate_digest_collision_fails_closed() {
        let roots = vec!["root".to_owned()];
        let nodes = vec!["root".to_owned()];
        let graph = WitnessCircuit::build(
            CircuitContext {
                binding_id: "binding-1".into(),
                snapshot_header_sha256: "a".repeat(64),
                role_binding_sha256: "b".repeat(64),
                role_root_node_ids: vec!["root".into()],
                graph_snapshot_sha256: "c".repeat(64),
                relation_policy_sha256: "d".repeat(64),
                relation_policy_record_sha256: "e".repeat(64),
                projection_records_sha256: "f".repeat(64),
                as_of_valid_time_unix: 100,
                snapshot_transaction_time_unix: 120,
            },
            &roots,
            &nodes,
            &[],
        )
        .unwrap();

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
        let parent = ContentId([7; 32]);
        let first = ExprNode::Extend {
            parent: 0,
            edge_id: "ab".into(),
            edge_version: "c".into(),
            target_node_id: "target".into(),
        };
        let second = ExprNode::Extend {
            parent: 0,
            edge_id: "a".into(),
            edge_version: "bc".into(),
            target_node_id: "target".into(),
        };

        assert_ne!(
            canonical_gate_bytes(&first, 1, &[parent]).unwrap(),
            canonical_gate_bytes(&second, 1, &[parent]).unwrap()
        );
    }
}
