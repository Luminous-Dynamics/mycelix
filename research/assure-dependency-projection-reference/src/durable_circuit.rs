//! Durable, content-addressed witness-circuit package encoding.
//!
//! This is a versioned binary application format, not a general CBOR/COSE
//! profile. It uses fixed-width SHA-256 identifiers, big-endian integers,
//! length-prefixed UTF-8 identifiers, explicit gate tags and deterministic
//! topological ordering. Authentication and source verification are separate.

use crate::content_address::{
    ContentAddressError, ContentId, ScopeId, Sha256Digest, canonical_gate_bytes,
    canonical_scope_bytes,
};
use crate::witness_dag::{CircuitContext, CircuitError, ExprId, ExprNode, WitnessCircuit};
use std::collections::{BTreeMap, BTreeSet};

const MAGIC: &[u8; 8] = b"MYCIRCU1";
const FORMAT_VERSION: u16 = 1;
const HASH_SHA256: u8 = 1;
const MAX_ARCHIVE_BYTES: usize = 64 * 1024 * 1024;
const MAX_GATE_COUNT: usize = 1_000_000;
const MAX_TERMINAL_COUNT: usize = 1_000_000;
const MAX_ROOT_COUNT: usize = crate::MAX_INPUT_NODES;
const MAX_IDENTIFIER_BYTES: usize = 256;

/// Errors produced by the durable circuit encoder and strict decoder.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DurableCircuitError {
    ArchiveTooLarge,
    InvalidMagic,
    UnsupportedVersion,
    UnsupportedHashAlgorithm,
    Truncated,
    InvalidUtf8,
    InvalidIdentifier,
    InvalidCount,
    InvalidDigest,
    DuplicateContentId,
    MissingReference,
    NonTopologicalReference,
    NonCanonicalOrder,
    InvalidGate,
    RootSetMismatch,
    ScopeMismatch,
    TerminalMismatch,
    UnreachableGate,
    TrailingBytes,
    ContentAddress(ContentAddressError),
    Circuit(CircuitError),
}

impl From<ContentAddressError> for DurableCircuitError {
    fn from(value: ContentAddressError) -> Self {
        Self::ContentAddress(value)
    }
}

impl From<CircuitError> for DurableCircuitError {
    fn from(value: CircuitError) -> Self {
        Self::Circuit(value)
    }
}

/// Serialize a validated circuit into a deterministic portable package.
///
/// Build-local expression indexes are not written. Every edge between gates
/// is encoded using its content ID; the output uses a deterministic content-ID
/// tie-break when multiple topological orders are possible.
impl WitnessCircuit {
    pub fn to_durable_bytes<D: Sha256Digest>(
        &self,
        digest: &D,
    ) -> Result<Vec<u8>, DurableCircuitError> {
        let addressed = self.content_addressed(digest)?;
        let content_ids = addressed.expression_ids();
        if content_ids.is_empty() || content_ids.len() > MAX_GATE_COUNT {
            return Err(DurableCircuitError::InvalidCount);
        }

        let mut roots = self.context().role_root_node_ids.clone();
        roots.sort();
        if roots.is_empty()
            || roots.len() > MAX_ROOT_COUNT
            || roots.windows(2).any(|pair| pair[0] == pair[1])
        {
            return Err(DurableCircuitError::RootSetMismatch);
        }

        let order = canonical_gate_order(self.expression_nodes(), content_ids)?;
        let mut output = Vec::with_capacity(256 + content_ids.len() * 64);
        output.extend_from_slice(MAGIC);
        output.extend_from_slice(&FORMAT_VERSION.to_be_bytes());
        output.push(HASH_SHA256);

        write_string(&mut output, &self.context().binding_id)?;
        write_hex_digest(&mut output, &self.context().snapshot_header_sha256)?;
        write_hex_digest(&mut output, &self.context().role_binding_sha256)?;
        write_hex_digest(&mut output, &self.context().graph_snapshot_sha256)?;
        write_hex_digest(&mut output, &self.context().relation_policy_sha256)?;
        write_hex_digest(&mut output, &self.context().relation_policy_record_sha256)?;
        write_hex_digest(&mut output, &self.context().projection_records_sha256)?;
        output.extend_from_slice(&self.context().as_of_valid_time_unix.to_be_bytes());
        output.extend_from_slice(&self.context().snapshot_transaction_time_unix.to_be_bytes());
        write_count(&mut output, roots.len())?;
        for root in &roots {
            write_string(&mut output, root)?;
        }
        output.extend_from_slice(addressed.scope_id().as_bytes());

        write_count(&mut output, order.len())?;
        for old_index in &order {
            let expression = self
                .expression_nodes()
                .get(*old_index)
                .ok_or(DurableCircuitError::MissingReference)?;
            let content_id = *content_ids
                .get(*old_index)
                .ok_or(DurableCircuitError::MissingReference)?;
            output.extend_from_slice(content_id.as_bytes());

            match expression {
                ExprNode::Root { root_node_id, .. } => {
                    output.push(0x01);
                    write_string(&mut output, root_node_id)?;
                }
                ExprNode::Extend {
                    parent,
                    edge_id,
                    edge_version,
                    target_node_id,
                } => {
                    output.push(0x02);
                    let parent_index = usize::try_from(*parent)
                        .map_err(|_| DurableCircuitError::MissingReference)?;
                    let parent_id = content_ids
                        .get(parent_index)
                        .ok_or(DurableCircuitError::MissingReference)?;
                    output.extend_from_slice(parent_id.as_bytes());
                    write_string(&mut output, edge_id)?;
                    write_string(&mut output, edge_version)?;
                    write_string(&mut output, target_node_id)?;
                }
                ExprNode::Choice { alternatives } => {
                    if alternatives.len() < 2 {
                        return Err(DurableCircuitError::InvalidGate);
                    }
                    output.push(0x03);
                    let mut alternative_ids = Vec::with_capacity(alternatives.len());
                    for alternative in alternatives {
                        let index = usize::try_from(*alternative)
                            .map_err(|_| DurableCircuitError::MissingReference)?;
                        alternative_ids.push(
                            *content_ids
                                .get(index)
                                .ok_or(DurableCircuitError::MissingReference)?,
                        );
                    }
                    alternative_ids.sort();
                    if alternative_ids.windows(2).any(|pair| pair[0] == pair[1]) {
                        return Err(DurableCircuitError::InvalidGate);
                    }
                    write_count(&mut output, alternative_ids.len())?;
                    for alternative in alternative_ids {
                        output.extend_from_slice(alternative.as_bytes());
                    }
                }
            }

            if output.len() > MAX_ARCHIVE_BYTES {
                return Err(DurableCircuitError::ArchiveTooLarge);
            }
        }

        let terminals = self.terminal_expressions();
        if terminals.is_empty() || terminals.len() > MAX_TERMINAL_COUNT {
            return Err(DurableCircuitError::InvalidCount);
        }
        write_count(&mut output, terminals.len())?;
        for ((root, terminal), expression_id) in terminals {
            let index = usize::try_from(*expression_id)
                .map_err(|_| DurableCircuitError::MissingReference)?;
            let content_id = content_ids
                .get(index)
                .ok_or(DurableCircuitError::MissingReference)?;
            write_string(&mut output, root)?;
            write_string(&mut output, terminal)?;
            output.extend_from_slice(content_id.as_bytes());

            if output.len() > MAX_ARCHIVE_BYTES {
                return Err(DurableCircuitError::ArchiveTooLarge);
            }
        }

        if output.len() > MAX_ARCHIVE_BYTES {
            return Err(DurableCircuitError::ArchiveTooLarge);
        }
        Ok(output)
    }

    /// Decode and verify a durable circuit package.
    ///
    /// The supplied digest provider must be a vetted SHA-256 implementation.
    /// The decoder checks canonical gate IDs, root scope, terminal references,
    /// reachability, deterministic ordering and trailing bytes. It does not
    /// authenticate the receipt producer or the source records.
    pub fn from_durable_bytes<D: Sha256Digest>(
        bytes: &[u8],
        digest: &D,
    ) -> Result<Self, DurableCircuitError> {
        if bytes.len() > MAX_ARCHIVE_BYTES {
            return Err(DurableCircuitError::ArchiveTooLarge);
        }
        let mut reader = Reader::new(bytes);
        if reader.read_exact(8)? != MAGIC {
            return Err(DurableCircuitError::InvalidMagic);
        }
        if reader.read_u16()? != FORMAT_VERSION {
            return Err(DurableCircuitError::UnsupportedVersion);
        }
        if reader.read_u8()? != HASH_SHA256 {
            return Err(DurableCircuitError::UnsupportedHashAlgorithm);
        }

        let binding_id = reader.read_identifier()?;
        let snapshot_header_sha256 = reader.read_digest_hex()?;
        let role_binding_sha256 = reader.read_digest_hex()?;
        let graph_snapshot_sha256 = reader.read_digest_hex()?;
        let relation_policy_sha256 = reader.read_digest_hex()?;
        let relation_policy_record_sha256 = reader.read_digest_hex()?;
        let projection_records_sha256 = reader.read_digest_hex()?;
        let as_of_valid_time_unix = reader.read_u64()?;
        let snapshot_transaction_time_unix = reader.read_u64()?;

        let root_count = reader.read_count(MAX_ROOT_COUNT)?;
        if root_count == 0 {
            return Err(DurableCircuitError::RootSetMismatch);
        }
        let mut role_root_node_ids = Vec::with_capacity(root_count);
        for _ in 0..root_count {
            role_root_node_ids.push(reader.read_identifier()?);
        }
        if role_root_node_ids.windows(2).any(|pair| pair[0] >= pair[1]) {
            return Err(DurableCircuitError::RootSetMismatch);
        }

        let context = CircuitContext {
            binding_id,
            snapshot_header_sha256,
            role_binding_sha256,
            role_root_node_ids: role_root_node_ids.clone(),
            graph_snapshot_sha256,
            relation_policy_sha256,
            relation_policy_record_sha256,
            projection_records_sha256,
            as_of_valid_time_unix,
            snapshot_transaction_time_unix,
        };
        let declared_scope_id = ScopeId(reader.read_digest()?);

        let gate_count = reader.read_count(MAX_GATE_COUNT)?;
        if gate_count == 0 {
            return Err(DurableCircuitError::InvalidCount);
        }

        let mut expressions: Vec<ExprNode> = Vec::with_capacity(gate_count);
        let mut content_ids: Vec<ContentId> = Vec::with_capacity(gate_count);
        let mut index_by_id: BTreeMap<ContentId, usize> = BTreeMap::new();
        let mut endpoints: Vec<(String, String)> = Vec::with_capacity(gate_count);
        let mut root_commitments: Vec<(String, ContentId)> = Vec::new();
        let mut gate_dependencies: Vec<Vec<usize>> = Vec::with_capacity(gate_count);

        for current_index in 0..gate_count {
            let expected_id = ContentId(reader.read_digest()?);
            if index_by_id.contains_key(&expected_id) {
                return Err(DurableCircuitError::DuplicateContentId);
            }

            let tag = reader.read_u8()?;
            let (expression, endpoint, dependencies) = match tag {
                0x01 => {
                    let root_node_id = reader.read_identifier()?;
                    if !role_root_node_ids.contains(&root_node_id) {
                        return Err(DurableCircuitError::RootSetMismatch);
                    }
                    root_commitments.push((root_node_id.clone(), expected_id));
                    (
                        ExprNode::Root {
                            binding_id: context.binding_id.clone(),
                            root_node_id: root_node_id.clone(),
                            graph_snapshot_sha256: context.graph_snapshot_sha256.clone(),
                            relation_policy_sha256: context.relation_policy_sha256.clone(),
                            as_of_valid_time_unix: context.as_of_valid_time_unix,
                            snapshot_transaction_time_unix: context.snapshot_transaction_time_unix,
                        },
                        (root_node_id.clone(), root_node_id),
                        Vec::new(),
                    )
                }
                0x02 => {
                    let parent_id = ContentId(reader.read_digest()?);
                    let parent_index = *index_by_id
                        .get(&parent_id)
                        .ok_or(DurableCircuitError::NonTopologicalReference)?;
                    if parent_index >= current_index {
                        return Err(DurableCircuitError::NonTopologicalReference);
                    }
                    let edge_id = reader.read_identifier()?;
                    let edge_version = reader.read_identifier()?;
                    let target_node_id = reader.read_identifier()?;
                    let parent_endpoint = endpoints
                        .get(parent_index)
                        .ok_or(DurableCircuitError::MissingReference)?;
                    (
                        ExprNode::Extend {
                            parent: parent_index as ExprId,
                            edge_id,
                            edge_version,
                            target_node_id: target_node_id.clone(),
                        },
                        (parent_endpoint.0.clone(), target_node_id),
                        vec![parent_index],
                    )
                }
                0x03 => {
                    let alternative_count = reader.read_count(current_index)?;
                    if alternative_count < 2 {
                        return Err(DurableCircuitError::InvalidGate);
                    }
                    let mut alternatives = Vec::with_capacity(alternative_count);
                    let mut dependencies = Vec::with_capacity(alternative_count);
                    let mut prior_content_id: Option<ContentId> = None;
                    let mut common_endpoint: Option<(String, String)> = None;

                    for _ in 0..alternative_count {
                        let alternative_id = ContentId(reader.read_digest()?);
                        if prior_content_id.is_some_and(|prior| prior >= alternative_id) {
                            return Err(DurableCircuitError::NonCanonicalOrder);
                        }
                        prior_content_id = Some(alternative_id);
                        let alternative_index = *index_by_id
                            .get(&alternative_id)
                            .ok_or(DurableCircuitError::NonTopologicalReference)?;
                        if alternative_index >= current_index {
                            return Err(DurableCircuitError::NonTopologicalReference);
                        }
                        let endpoint = endpoints
                            .get(alternative_index)
                            .ok_or(DurableCircuitError::MissingReference)?
                            .clone();
                        if common_endpoint
                            .as_ref()
                            .is_some_and(|expected| expected != &endpoint)
                        {
                            return Err(DurableCircuitError::InvalidGate);
                        }
                        common_endpoint = Some(endpoint);
                        alternatives.push(alternative_index as ExprId);
                        dependencies.push(alternative_index);
                    }

                    alternatives.sort_unstable();
                    dependencies.sort_unstable();
                    (
                        ExprNode::Choice { alternatives },
                        common_endpoint.ok_or(DurableCircuitError::InvalidGate)?,
                        dependencies,
                    )
                }
                _ => return Err(DurableCircuitError::InvalidGate),
            };

            let canonical = canonical_gate_bytes(&expression, current_index, &content_ids)?;
            if digest.sha256(&canonical) != expected_id.0 {
                return Err(DurableCircuitError::InvalidDigest);
            }

            let index = expressions.len();
            index_by_id.insert(expected_id, index);
            content_ids.push(expected_id);
            endpoints.push(endpoint);
            gate_dependencies.push(dependencies);
            expressions.push(expression);
        }

        let mut decoded_roots: Vec<String> = root_commitments
            .iter()
            .map(|(root, _)| root.clone())
            .collect();
        decoded_roots.sort();
        if decoded_roots != role_root_node_ids || root_commitments.len() != role_root_node_ids.len()
        {
            return Err(DurableCircuitError::RootSetMismatch);
        }

        let mut sorted_root_commitments = root_commitments.clone();
        sorted_root_commitments.sort_by(|left, right| left.0.cmp(&right.0));
        let scope_bytes = canonical_scope_bytes(&context, &sorted_root_commitments)?;
        let computed_scope_id = ScopeId(digest.sha256(&scope_bytes));
        if computed_scope_id != declared_scope_id {
            return Err(DurableCircuitError::ScopeMismatch);
        }
        if index_by_id.contains_key(&ContentId(declared_scope_id.0)) {
            return Err(DurableCircuitError::ScopeMismatch);
        }

        if canonical_gate_order_from_dependencies(&content_ids, &gate_dependencies)?
            != (0..gate_count).collect::<Vec<_>>()
        {
            return Err(DurableCircuitError::NonCanonicalOrder);
        }

        let terminal_count = reader.read_count(MAX_TERMINAL_COUNT)?;
        if terminal_count == 0 {
            return Err(DurableCircuitError::InvalidCount);
        }
        let mut terminal_expressions = BTreeMap::new();
        let mut previous_terminal: Option<(String, String)> = None;
        let mut terminal_gate_indexes = Vec::with_capacity(terminal_count);

        for _ in 0..terminal_count {
            let root = reader.read_identifier()?;
            let terminal = reader.read_identifier()?;
            let key = (root.clone(), terminal.clone());
            if previous_terminal
                .as_ref()
                .is_some_and(|prior| prior >= &key)
            {
                return Err(DurableCircuitError::NonCanonicalOrder);
            }
            previous_terminal = Some(key.clone());
            if !role_root_node_ids.contains(&root) {
                return Err(DurableCircuitError::TerminalMismatch);
            }
            let content_id = ContentId(reader.read_digest()?);
            let expression_index = *index_by_id
                .get(&content_id)
                .ok_or(DurableCircuitError::MissingReference)?;
            if endpoints.get(expression_index) != Some(&key) {
                return Err(DurableCircuitError::TerminalMismatch);
            }
            terminal_expressions.insert(key, expression_index as ExprId);
            terminal_gate_indexes.push(expression_index);
        }

        if !reader.is_finished() {
            return Err(DurableCircuitError::TrailingBytes);
        }

        let mut reachable = BTreeSet::new();
        let mut stack = terminal_gate_indexes;
        while let Some(index) = stack.pop() {
            if reachable.insert(index) {
                stack.extend(gate_dependencies[index].iter().copied());
            }
        }
        if reachable.len() != gate_count {
            return Err(DurableCircuitError::UnreachableGate);
        }

        WitnessCircuit::from_validated_components(context, expressions, terminal_expressions)
            .map_err(DurableCircuitError::Circuit)
    }
}

fn canonical_gate_order(
    expressions: &[ExprNode],
    content_ids: &[ContentId],
) -> Result<Vec<usize>, DurableCircuitError> {
    if expressions.len() != content_ids.len() {
        return Err(DurableCircuitError::InvalidCount);
    }
    let mut dependencies = Vec::with_capacity(expressions.len());
    for expression in expressions {
        let mut current = Vec::new();
        match expression {
            ExprNode::Root { .. } => {}
            ExprNode::Extend { parent, .. } => {
                let index =
                    usize::try_from(*parent).map_err(|_| DurableCircuitError::MissingReference)?;
                if index >= expressions.len() {
                    return Err(DurableCircuitError::NonTopologicalReference);
                }
                current.push(index);
            }
            ExprNode::Choice { alternatives } => {
                for alternative in alternatives {
                    let index = usize::try_from(*alternative)
                        .map_err(|_| DurableCircuitError::MissingReference)?;
                    if index >= expressions.len() {
                        return Err(DurableCircuitError::NonTopologicalReference);
                    }
                    current.push(index);
                }
                current.sort_unstable();
                current.dedup();
                if current.len() != alternatives.len() || current.len() < 2 {
                    return Err(DurableCircuitError::InvalidGate);
                }
            }
        }
        dependencies.push(current);
    }
    canonical_gate_order_from_dependencies(content_ids, &dependencies)
}

fn canonical_gate_order_from_dependencies(
    content_ids: &[ContentId],
    dependencies: &[Vec<usize>],
) -> Result<Vec<usize>, DurableCircuitError> {
    if content_ids.len() != dependencies.len() {
        return Err(DurableCircuitError::InvalidCount);
    }
    let count = content_ids.len();
    let mut indegree = Vec::with_capacity(count);
    let mut dependents: Vec<Vec<usize>> = vec![Vec::new(); count];

    for (index, parents) in dependencies.iter().enumerate() {
        let mut unique = BTreeSet::new();
        for parent in parents {
            if *parent >= index || !unique.insert(*parent) {
                return Err(DurableCircuitError::NonTopologicalReference);
            }
            dependents[*parent].push(index);
        }
        indegree.push(parents.len());
    }

    let mut ready: BTreeSet<(ContentId, usize)> = indegree
        .iter()
        .enumerate()
        .filter_map(|(index, degree)| (*degree == 0).then_some((content_ids[index], index)))
        .collect();
    let mut order = Vec::with_capacity(count);

    while let Some((_, index)) = ready.pop_first() {
        order.push(index);
        for dependent in &dependents[index] {
            let degree = indegree
                .get_mut(*dependent)
                .ok_or(DurableCircuitError::MissingReference)?;
            *degree = degree
                .checked_sub(1)
                .ok_or(DurableCircuitError::InvalidGate)?;
            if *degree == 0 {
                ready.insert((content_ids[*dependent], *dependent));
            }
        }
    }

    if order.len() != count {
        return Err(DurableCircuitError::InvalidGate);
    }
    Ok(order)
}

fn write_count(output: &mut Vec<u8>, value: usize) -> Result<(), DurableCircuitError> {
    let value = u32::try_from(value).map_err(|_| DurableCircuitError::InvalidCount)?;
    output.extend_from_slice(&value.to_be_bytes());
    Ok(())
}

fn write_string(output: &mut Vec<u8>, value: &str) -> Result<(), DurableCircuitError> {
    if !valid_identifier(value) {
        return Err(DurableCircuitError::InvalidIdentifier);
    }
    write_count(output, value.len())?;
    output.extend_from_slice(value.as_bytes());
    Ok(())
}

fn write_hex_digest(output: &mut Vec<u8>, value: &str) -> Result<(), DurableCircuitError> {
    if value.len() != 64 {
        return Err(DurableCircuitError::InvalidDigest);
    }
    for pair in value.as_bytes().chunks_exact(2) {
        let high = hex_nibble(pair[0]).ok_or(DurableCircuitError::InvalidDigest)?;
        let low = hex_nibble(pair[1]).ok_or(DurableCircuitError::InvalidDigest)?;
        output.push((high << 4) | low);
    }
    Ok(())
}

fn valid_identifier(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= MAX_IDENTIFIER_BYTES
        && value.bytes().all(|byte| {
            byte.is_ascii_alphanumeric() || matches!(byte, b'.' | b'_' | b':' | b'-' | b'/')
        })
}

fn hex_nibble(value: u8) -> Option<u8> {
    match value {
        b'0'..=b'9' => Some(value - b'0'),
        b'a'..=b'f' => Some(value - b'a' + 10),
        b'A'..=b'F' => Some(value - b'A' + 10),
        _ => None,
    }
}

struct Reader<'a> {
    bytes: &'a [u8],
    offset: usize,
}

impl<'a> Reader<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, offset: 0 }
    }

    fn read_exact(&mut self, length: usize) -> Result<&'a [u8], DurableCircuitError> {
        let end = self
            .offset
            .checked_add(length)
            .ok_or(DurableCircuitError::Truncated)?;
        let result = self
            .bytes
            .get(self.offset..end)
            .ok_or(DurableCircuitError::Truncated)?;
        self.offset = end;
        Ok(result)
    }

    fn read_u8(&mut self) -> Result<u8, DurableCircuitError> {
        Ok(self.read_exact(1)?[0])
    }

    fn read_u16(&mut self) -> Result<u16, DurableCircuitError> {
        let bytes = self.read_exact(2)?;
        Ok(u16::from_be_bytes([bytes[0], bytes[1]]))
    }

    fn read_u32(&mut self) -> Result<u32, DurableCircuitError> {
        let bytes = self.read_exact(4)?;
        Ok(u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    fn read_u64(&mut self) -> Result<u64, DurableCircuitError> {
        let bytes = self.read_exact(8)?;
        Ok(u64::from_be_bytes([
            bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
        ]))
    }

    fn read_count(&mut self, maximum: usize) -> Result<usize, DurableCircuitError> {
        let value =
            usize::try_from(self.read_u32()?).map_err(|_| DurableCircuitError::InvalidCount)?;
        if value > maximum {
            return Err(DurableCircuitError::InvalidCount);
        }
        Ok(value)
    }

    fn read_identifier(&mut self) -> Result<String, DurableCircuitError> {
        let length = self.read_count(MAX_IDENTIFIER_BYTES)?;
        if length == 0 {
            return Err(DurableCircuitError::InvalidIdentifier);
        }
        let value = std::str::from_utf8(self.read_exact(length)?)
            .map_err(|_| DurableCircuitError::InvalidUtf8)?;
        if !valid_identifier(value) {
            return Err(DurableCircuitError::InvalidIdentifier);
        }
        Ok(value.to_owned())
    }

    fn read_digest(&mut self) -> Result<[u8; 32], DurableCircuitError> {
        let mut digest = [0u8; 32];
        digest.copy_from_slice(self.read_exact(32)?);
        Ok(digest)
    }

    fn read_digest_hex(&mut self) -> Result<String, DurableCircuitError> {
        const HEX: &[u8; 16] = b"0123456789abcdef";
        let bytes = self.read_digest()?;
        let mut output = String::with_capacity(64);
        for byte in bytes {
            output.push(HEX[(byte >> 4) as usize] as char);
            output.push(HEX[(byte & 0x0f) as usize] as char);
        }
        Ok(output)
    }

    fn is_finished(&self) -> bool {
        self.offset == self.bytes.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::witness_dag::InputEdge;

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

    fn sample() -> WitnessCircuit {
        let context = CircuitContext {
            binding_id: "binding-durable".into(),
            snapshot_header_sha256: "a".repeat(64),
            role_binding_sha256: "b".repeat(64),
            role_root_node_ids: vec!["root".into()],
            graph_snapshot_sha256: "c".repeat(64),
            relation_policy_sha256: "d".repeat(64),
            relation_policy_record_sha256: "e".repeat(64),
            projection_records_sha256: "f".repeat(64),
            as_of_valid_time_unix: 100,
            snapshot_transaction_time_unix: 125,
        };
        let nodes = vec![
            "root".into(),
            "left".into(),
            "right".into(),
            "shared".into(),
            "leaf".into(),
        ];
        let edges = vec![
            InputEdge {
                edge_id: "e-root-left".into(),
                edge_version: "1".into(),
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
                edge_id: "e-left-shared".into(),
                edge_version: "2".into(),
                dependent_node_id: "left".into(),
                dependency_node_id: "shared".into(),
            },
            InputEdge {
                edge_id: "e-right-shared".into(),
                edge_version: "1".into(),
                dependent_node_id: "right".into(),
                dependency_node_id: "shared".into(),
            },
            InputEdge {
                edge_id: "e-shared-leaf".into(),
                edge_version: "1".into(),
                dependent_node_id: "shared".into(),
                dependency_node_id: "leaf".into(),
            },
        ];
        WitnessCircuit::build(context, &["root".into()], &nodes, &edges).unwrap()
    }

    #[test]
    fn durable_round_trip_preserves_scope_and_every_terminal_witness() {
        let original = sample();
        let bytes = original.to_durable_bytes(&TestDigest).unwrap();
        let decoded = WitnessCircuit::from_durable_bytes(&bytes, &TestDigest).unwrap();

        let first = original.content_addressed(&TestDigest).unwrap();
        let second = decoded.content_addressed(&TestDigest).unwrap();
        assert_eq!(first.scope_id(), second.scope_id());
        let mut first_ids = first.expression_ids().to_vec();
        let mut second_ids = second.expression_ids().to_vec();
        first_ids.sort();
        second_ids.sort();
        assert_eq!(first_ids, second_ids);
        assert_eq!(
            original.terminal_expressions().len(),
            decoded.terminal_expressions().len()
        );

        for ((root, terminal), _) in original.terminal_expressions() {
            let expected = original.expand(root, terminal, 128).unwrap();
            let actual = decoded.expand(root, terminal, 128).unwrap();
            assert_eq!(expected.truncated, actual.truncated);
            let expected_paths: BTreeSet<_> = expected
                .paths
                .into_iter()
                .map(|path| {
                    (
                        path.binding_id,
                        path.root_node_id,
                        path.ordered_node_ids,
                        path.ordered_edge_ids,
                        path.ordered_edge_versions,
                    )
                })
                .collect();
            let actual_paths: BTreeSet<_> = actual
                .paths
                .into_iter()
                .map(|path| {
                    (
                        path.binding_id,
                        path.root_node_id,
                        path.ordered_node_ids,
                        path.ordered_edge_ids,
                        path.ordered_edge_versions,
                    )
                })
                .collect();
            assert_eq!(expected_paths, actual_paths);
        }
    }

    #[test]
    fn durable_archive_matches_independent_python_golden_digest() {
        let bytes = sample().to_durable_bytes(&TestDigest).unwrap();
        assert_eq!(
            TestDigest.sha256(&bytes),
            [
                0x37, 0xd2, 0xc8, 0x36, 0x6e, 0xac, 0x37, 0x2b, 0x31, 0x7f, 0xac, 0xd5, 0x94, 0xa9,
                0xd8, 0x32, 0x51, 0xa4, 0x3b, 0xed, 0x64, 0xe5, 0x16, 0x77, 0x74, 0x66, 0xf5, 0x2e,
                0x3a, 0x66, 0x84, 0xba,
            ]
        );
    }

    #[test]
    fn durable_encoding_is_stable_under_repeated_serialization() {
        let circuit = sample();
        let first = circuit.to_durable_bytes(&TestDigest).unwrap();
        let decoded = WitnessCircuit::from_durable_bytes(&first, &TestDigest).unwrap();
        let second = decoded.to_durable_bytes(&TestDigest).unwrap();
        assert_eq!(first, second);
    }

    #[test]
    fn durable_decoder_rejects_tampered_terminal_reference() {
        let circuit = sample();
        let mut bytes = circuit.to_durable_bytes(&TestDigest).unwrap();
        let last = bytes.len() - 1;
        bytes[last] ^= 0x01;
        assert!(matches!(
            WitnessCircuit::from_durable_bytes(&bytes, &TestDigest),
            Err(DurableCircuitError::MissingReference)
                | Err(DurableCircuitError::TerminalMismatch)
                | Err(DurableCircuitError::InvalidDigest)
        ));
    }

    #[test]
    fn durable_decoder_rejects_truncation_and_unknown_format_version() {
        let circuit = sample();
        let bytes = circuit.to_durable_bytes(&TestDigest).unwrap();
        assert_eq!(
            WitnessCircuit::from_durable_bytes(&bytes[..bytes.len() - 1], &TestDigest),
            Err(DurableCircuitError::Truncated)
        );

        let mut unsupported = bytes;
        unsupported[8] = 0;
        unsupported[9] = 2;
        assert_eq!(
            WitnessCircuit::from_durable_bytes(&unsupported, &TestDigest),
            Err(DurableCircuitError::UnsupportedVersion)
        );
    }

    #[test]
    fn durable_decoder_rejects_wrong_scope_digest() {
        let circuit = sample();
        let mut bytes = circuit.to_durable_bytes(&TestDigest).unwrap();
        let scope_offset =
            8 + 2 + 1 + 4 + "binding-durable".len() + (6 * 32) + 16 + 4 + 4 + "root".len();
        bytes[scope_offset] ^= 0x80;
        assert_eq!(
            WitnessCircuit::from_durable_bytes(&bytes, &TestDigest),
            Err(DurableCircuitError::ScopeMismatch)
        );
    }

    #[test]
    fn durable_decoder_rejects_invalid_magic_and_trailing_data() {
        let circuit = sample();
        let mut bytes = circuit.to_durable_bytes(&TestDigest).unwrap();
        bytes[0] ^= 0xff;
        assert_eq!(
            WitnessCircuit::from_durable_bytes(&bytes, &TestDigest),
            Err(DurableCircuitError::InvalidMagic)
        );

        let mut bytes = circuit.to_durable_bytes(&TestDigest).unwrap();
        bytes.push(0);
        assert_eq!(
            WitnessCircuit::from_durable_bytes(&bytes, &TestDigest),
            Err(DurableCircuitError::TrailingBytes)
        );
    }
}
