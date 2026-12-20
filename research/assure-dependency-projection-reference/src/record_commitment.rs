//! Canonical commitments for owner projection records.
//!
//! These encodings provide deterministic bytes for commitments. They do not
//! authenticate a source, verify a signature, or establish that a receipt came
//! from an authorized producer. Those properties require an external trust
//! and verification boundary.

use crate::content_address::{ContentId, Sha256Digest};
use crate::witness_dag::CircuitContext;
use crate::{
    BindingProjection, CoverageDisposition, Currentness, DependencyEdge, DependencyEffect,
    DependencyNode, DisclosureMode, FaultDomainDimension, ProjectionDisposition, ProjectionReceipt,
    RelationDisposition, RelationKind, RelationPolicy, RoleBinding, SnapshotHeader, SourceEvidence,
    TimeInterval, TimeQuality,
};

const HEADER_DOMAIN: &[u8] = b"MYCELIX-ASSURE-SNAPSHOT-HEADER\0";
const ROLE_DOMAIN: &[u8] = b"MYCELIX-ASSURE-ROLE-BINDING\0";
const RELATION_POLICY_DOMAIN: &[u8] = b"MYCELIX-ASSURE-RELATION-POLICY\0";
const DEPENDENCY_CLOSURE_DOMAIN: &[u8] = b"MYCELIX-ASSURE-DEPENDENCY-CLOSURE\0";
const RECORD_ENCODING_VERSION: u16 = 1;
const CLOSURE_RECORD_ENCODING_VERSION: u16 = 2;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RecordCommitmentError {
    InvalidIdentifier,
    InvalidDigest,
    DuplicateRoot,
    InvalidTimeInterval,
    EmptyEvidence,
    DuplicateRelationRule,
    IncompleteRelationPolicy,
    BindingNotFound,
    BindingSummaryMismatch,
    RelationPolicyDigestMismatch,
    IncompleteProjection,
    DuplicateClosureRecord,
    DuplicateNodeIdentity,
    MissingClosureRecord,
    InvalidDimension,
    InvalidEffect,
    InvalidRelation,
    FieldTooLong,
}

/// Canonical bytes for every field in SnapshotHeader, in fixed schema order.
pub fn canonical_snapshot_header_bytes(
    header: &SnapshotHeader,
) -> Result<Vec<u8>, RecordCommitmentError> {
    let mut out = Vec::with_capacity(768);
    out.extend_from_slice(HEADER_DOMAIN);
    out.extend_from_slice(&RECORD_ENCODING_VERSION.to_be_bytes());

    for value in [
        &header.schema_id,
        &header.schema_version,
        &header.graph_id,
        &header.graph_schema_version,
        &header.graph_snapshot_id,
    ] {
        append_identifier(&mut out, value)?;
    }
    append_digest(&mut out, &header.graph_snapshot_sha256)?;

    for value in [
        &header.source_registry_id,
        &header.source_registry_version,
        &header.claim_id,
        &header.profile_id,
        &header.profile_version,
    ] {
        append_identifier(&mut out, value)?;
    }
    append_digest(&mut out, &header.profile_sha256)?;
    append_identifier(&mut out, &header.subject_id)?;
    append_digest(&mut out, &header.subject_sha256)?;
    append_digest(&mut out, &header.policy_sha256)?;
    append_digest(&mut out, &header.relation_policy_sha256)?;

    out.extend_from_slice(&header.snapshot_transaction_time_unix.to_be_bytes());
    out.extend_from_slice(&header.as_of_valid_time_unix.to_be_bytes());
    out.push(match header.time_quality {
        TimeQuality::Exact => 0x01,
        TimeQuality::Bounded => 0x02,
        TimeQuality::Unknown => 0x03,
    });
    append_identifier(&mut out, &header.closure_policy_id)?;
    append_identifier(&mut out, &header.closure_policy_version)?;
    out.push(match header.disclosure_mode {
        DisclosureMode::OpaqueCommitments => 0x01,
        DisclosureMode::AuthorizedIdentifiers => 0x02,
    });
    append_usize(&mut out, header.max_depth)?;
    append_usize(&mut out, header.max_nodes_per_binding)?;
    append_usize(&mut out, header.max_edges_per_binding)?;
    append_usize(&mut out, header.max_witnesses_per_binding)?;
    Ok(out)
}

/// Canonical bytes for the full RoleBinding. Roots and evidence are sorted;
/// duplicates are preserved for evidence (multiset semantics) but duplicate
/// roots are rejected because the root set is a binding authority boundary.
pub fn canonical_role_binding_bytes(
    binding: &RoleBinding,
) -> Result<Vec<u8>, RecordCommitmentError> {
    let mut out = Vec::with_capacity(384);
    out.extend_from_slice(ROLE_DOMAIN);
    out.extend_from_slice(&RECORD_ENCODING_VERSION.to_be_bytes());
    append_identifier(&mut out, &binding.binding_id)?;
    append_identifier(&mut out, &binding.role_id)?;

    let mut roots = binding.root_node_ids.clone();
    roots.sort();
    if roots.is_empty() {
        return Err(RecordCommitmentError::InvalidIdentifier);
    }
    if roots.windows(2).any(|pair| pair[0] == pair[1]) {
        return Err(RecordCommitmentError::DuplicateRoot);
    }
    append_count(&mut out, roots.len())?;
    for root in roots {
        append_identifier(&mut out, &root)?;
    }

    out.push(currentness_tag(binding.currentness));
    append_interval(&mut out, &binding.valid_time)?;
    append_interval(&mut out, &binding.recorded_time)?;
    append_evidence_list(&mut out, &binding.source_evidence)?;
    Ok(out)
}

/// Canonical bytes for the relation policy. Its declared SHA-256 field is
/// intentionally excluded to avoid recursively hashing the digest itself.
/// Rules are emitted in RelationKind::ALL order, not caller vector order.
pub fn canonical_relation_policy_bytes(
    policy: &RelationPolicy,
) -> Result<Vec<u8>, RecordCommitmentError> {
    let mut out = Vec::with_capacity(384);
    out.extend_from_slice(RELATION_POLICY_DOMAIN);
    out.extend_from_slice(&RECORD_ENCODING_VERSION.to_be_bytes());
    append_identifier(&mut out, &policy.policy_id)?;
    append_identifier(&mut out, &policy.version)?;

    let mut rules = std::collections::BTreeMap::new();
    for rule in &policy.rules {
        if rules.insert(rule.relation, rule.disposition).is_some() {
            return Err(RecordCommitmentError::DuplicateRelationRule);
        }
    }
    if rules.len() != RelationKind::ALL.len() {
        return Err(RecordCommitmentError::IncompleteRelationPolicy);
    }

    append_count(&mut out, RelationKind::ALL.len())?;
    for (index, relation) in RelationKind::ALL.iter().enumerate() {
        let disposition = rules
            .get(relation)
            .ok_or(RecordCommitmentError::IncompleteRelationPolicy)?;
        out.push(u8::try_from(index + 1).map_err(|_| RecordCommitmentError::FieldTooLong)?);
        out.push(relation_disposition_tag(*disposition));
    }
    Ok(out)
}

/// Canonical bytes for exactly the node and edge records used by one
/// owner's dependency closure. Correlation/independence evidence edges that
/// are not traversed into the dependency circuit remain outside this payload.
/// All semantically relevant node/edge fields and source-evidence references
/// are committed; collection order does not affect the result.
pub fn canonical_dependency_closure_bytes(
    binding: &BindingProjection,
    selected_nodes: &[DependencyNode],
    selected_edges: &[DependencyEdge],
) -> Result<Vec<u8>, RecordCommitmentError> {
    if binding.disposition != ProjectionDisposition::Complete {
        return Err(RecordCommitmentError::IncompleteProjection);
    }

    let mut node_map = std::collections::BTreeMap::new();
    for node in selected_nodes {
        if node_map.insert(node.node_id.as_str(), node).is_some() {
            return Err(RecordCommitmentError::DuplicateClosureRecord);
        }
    }

    let mut edge_map = std::collections::BTreeMap::new();
    for edge in selected_edges {
        if edge_map.insert(edge.edge_id.as_str(), edge).is_some() {
            return Err(RecordCommitmentError::DuplicateClosureRecord);
        }
    }

    let mut node_ids = binding.closure_node_ids.clone();
    node_ids.sort();
    if node_ids.is_empty() || node_ids.windows(2).any(|pair| pair[0] == pair[1]) {
        return Err(RecordCommitmentError::DuplicateClosureRecord);
    }

    let mut edge_ids = binding.closure_edge_ids.clone();
    edge_ids.sort();
    if edge_ids.windows(2).any(|pair| pair[0] == pair[1]) {
        return Err(RecordCommitmentError::DuplicateClosureRecord);
    }

    let node_id_set: std::collections::BTreeSet<&str> =
        node_ids.iter().map(String::as_str).collect();
    let mut out = Vec::with_capacity(1024);
    out.extend_from_slice(DEPENDENCY_CLOSURE_DOMAIN);
    out.extend_from_slice(&CLOSURE_RECORD_ENCODING_VERSION.to_be_bytes());
    append_identifier(&mut out, &binding.binding_id)?;
    append_identifier(&mut out, &binding.role_id)?;
    out.push(0x01); // Complete projection only.
    append_count(&mut out, node_ids.len())?;

    for node_id in &node_ids {
        let node = node_map
            .get(node_id.as_str())
            .ok_or(RecordCommitmentError::MissingClosureRecord)?;
        append_dependency_node_record(&mut out, node)?;
    }

    append_count(&mut out, edge_ids.len())?;
    for edge_id in edge_ids {
        let edge = edge_map
            .get(edge_id.as_str())
            .ok_or(RecordCommitmentError::MissingClosureRecord)?;
        if !node_id_set.contains(edge.dependent_node_id.as_str())
            || !node_id_set.contains(edge.dependency_node_id.as_str())
        {
            return Err(RecordCommitmentError::MissingClosureRecord);
        }
        append_dependency_edge_record(&mut out, edge)?;
    }

    let mut committed_edge_ids: std::collections::BTreeSet<String> =
        binding.closure_edge_ids.iter().cloned().collect();
    for edge_id in binding
        .correlation_edge_ids
        .iter()
        .chain(binding.independence_evidence_edge_ids.iter())
    {
        if !committed_edge_ids.insert(edge_id.clone()) {
            return Err(RecordCommitmentError::DuplicateClosureRecord);
        }
    }

    // Related endpoint nodes are committed separately from the dependency
    // closure. They support correlation/independence interpretation but are
    // never promoted into the Root/Extend/Choice traversal graph.
    let mut related_node_ids = std::collections::BTreeSet::new();
    for relation_edge_ids in [
        &binding.correlation_edge_ids,
        &binding.independence_evidence_edge_ids,
    ] {
        for edge_id in relation_edge_ids {
            let edge = edge_map
                .get(edge_id.as_str())
                .ok_or(RecordCommitmentError::MissingClosureRecord)?;
            for endpoint in [&edge.dependent_node_id, &edge.dependency_node_id] {
                if !node_id_set.contains(endpoint.as_str()) {
                    related_node_ids.insert(endpoint.clone());
                }
            }
        }
    }
    out.push(0x05); // Non-traversable correlation/independence endpoint records.
    append_count(&mut out, related_node_ids.len())?;
    for node_id in related_node_ids {
        let node = node_map
            .get(node_id.as_str())
            .ok_or(RecordCommitmentError::MissingClosureRecord)?;
        append_dependency_node_record(&mut out, node)?;
    }

    // Complete bindings must not contain blocked records. Correlation-only and
    // independence-evidence edges are committed in distinct sets so neither
    // can be laundered into dependency-path traversal.
    if !binding.blocked_node_ids.is_empty() || !binding.blocked_edge_ids.is_empty() {
        return Err(RecordCommitmentError::IncompleteProjection);
    }
    for (set_tag, edge_ids) in [
        (0x02u8, &binding.correlation_edge_ids),
        (0x03u8, &binding.independence_evidence_edge_ids),
    ] {
        let mut edge_ids = edge_ids.clone();
        edge_ids.sort();
        if edge_ids.windows(2).any(|pair| pair[0] == pair[1]) {
            return Err(RecordCommitmentError::DuplicateClosureRecord);
        }
        out.push(set_tag);
        append_count(&mut out, edge_ids.len())?;
        for edge_id in edge_ids {
            let edge = edge_map
                .get(edge_id.as_str())
                .ok_or(RecordCommitmentError::MissingClosureRecord)?;
            if !node_map.contains_key(edge.dependent_node_id.as_str())
                || !node_map.contains_key(edge.dependency_node_id.as_str())
            {
                return Err(RecordCommitmentError::MissingClosureRecord);
            }
            append_dependency_edge_record(&mut out, edge)?;
        }
    }

    // A Complete disposition is only meaningful together with a complete,
    // internally consistent inventory for every canonical fault dimension.
    let mut inventory_map = std::collections::BTreeMap::new();
    for inventory in &binding.inventories {
        if inventory.binding_id != binding.binding_id
            || inventory.role_id != binding.role_id
            || inventory_map
                .insert(inventory.dimension, inventory)
                .is_some()
        {
            return Err(RecordCommitmentError::InvalidDimension);
        }
    }
    if inventory_map.len() != FaultDomainDimension::ALL.len()
        || FaultDomainDimension::ALL
            .iter()
            .any(|dimension| !inventory_map.contains_key(dimension))
    {
        return Err(RecordCommitmentError::IncompleteProjection);
    }

    let mut expected_by_dimension: std::collections::BTreeMap<
        FaultDomainDimension,
        std::collections::BTreeMap<
            String,
            (
                std::collections::BTreeSet<DependencyEffect>,
                std::collections::BTreeSet<String>,
            ),
        >,
    > = std::collections::BTreeMap::new();
    for node_id in &node_id_set {
        let node = node_map
            .get(node_id)
            .ok_or(RecordCommitmentError::MissingClosureRecord)?;
        for identity in &node.identities {
            let entry = expected_by_dimension
                .entry(identity.dimension)
                .or_default()
                .entry(identity.identity_sha256.clone())
                .or_default();
            entry.0.insert(node.effect);
            entry.1.insert(node.node_id.clone());
        }
    }

    out.push(0x04); // Role-dimension inventory section.
    append_count(&mut out, FaultDomainDimension::ALL.len())?;
    for dimension in FaultDomainDimension::ALL {
        let inventory = inventory_map
            .get(&dimension)
            .ok_or(RecordCommitmentError::IncompleteProjection)?;
        let expected = expected_by_dimension.remove(&dimension).unwrap_or_default();
        let expected_identities: Vec<_> = expected
            .into_iter()
            .map(|(identity_sha256, (effects, source_node_ids))| {
                (
                    identity_sha256,
                    effects.into_iter().collect::<Vec<_>>(),
                    source_node_ids.into_iter().collect::<Vec<_>>(),
                )
            })
            .collect();

        let dimension_tag = FaultDomainDimension::ALL
            .iter()
            .position(|candidate| *candidate == dimension)
            .ok_or(RecordCommitmentError::InvalidDimension)?;
        out.push(u8::try_from(dimension_tag + 1).map_err(|_| RecordCommitmentError::FieldTooLong)?);
        append_identifier(&mut out, &inventory.binding_id)?;
        append_identifier(&mut out, &inventory.role_id)?;

        match &inventory.completeness {
            CoverageDisposition::Complete => {
                if expected_identities.is_empty()
                    || inventory.identities.len() != expected_identities.len()
                {
                    return Err(RecordCommitmentError::IncompleteProjection);
                }
                out.push(0x01);
            }
            CoverageDisposition::NotApplicable { rationale } => {
                if !expected_identities.is_empty() || !inventory.identities.is_empty() {
                    return Err(RecordCommitmentError::IncompleteProjection);
                }
                out.push(0x02);
                append_string(&mut out, rationale)?;
            }
            CoverageDisposition::PartialKnownWithUnknownRemainder { .. }
            | CoverageDisposition::Unknown { .. } => {
                return Err(RecordCommitmentError::IncompleteProjection);
            }
        }

        append_count(&mut out, inventory.identities.len())?;
        for (actual, expected) in inventory.identities.iter().zip(expected_identities.iter()) {
            let mut effects = actual.effect_classes.clone();
            effects.sort();
            effects.dedup();
            let mut source_nodes = actual.source_node_ids.clone();
            source_nodes.sort();
            source_nodes.dedup();

            if actual.identity_sha256 != expected.0
                || effects != expected.1
                || source_nodes != expected.2
            {
                return Err(RecordCommitmentError::IncompleteProjection);
            }

            append_digest(&mut out, &actual.identity_sha256)?;
            append_count(&mut out, effects.len())?;
            for effect in effects {
                out.push(dependency_effect_tag(effect));
            }
            append_count(&mut out, source_nodes.len())?;
            for source_node in source_nodes {
                append_identifier(&mut out, &source_node)?;
            }
        }
    }

    Ok(out)
}

/// Append one complete dependency-node record with deterministic ordering.
fn append_dependency_node_record(
    out: &mut Vec<u8>,
    node: &DependencyNode,
) -> Result<(), RecordCommitmentError> {
    append_identifier(out, &node.node_id)?;
    append_identifier(out, &node.node_type)?;

    if node.identities.len() > crate::MAX_IDENTITIES_PER_NODE {
        return Err(RecordCommitmentError::InvalidDimension);
    }
    let mut identities = node.identities.clone();
    identities.sort();
    if identities.windows(2).any(|pair| pair[0] == pair[1]) {
        return Err(RecordCommitmentError::DuplicateNodeIdentity);
    }
    append_count(out, identities.len())?;
    for identity in identities {
        let dimension = FaultDomainDimension::ALL
            .iter()
            .position(|candidate| *candidate == identity.dimension)
            .ok_or(RecordCommitmentError::InvalidDimension)?;
        out.push(u8::try_from(dimension + 1).map_err(|_| RecordCommitmentError::FieldTooLong)?);
        append_digest(out, &identity.identity_sha256)?;
    }

    out.push(dependency_effect_tag(node.effect));
    out.push(currentness_tag(node.currentness));
    append_interval(out, &node.valid_time)?;
    append_interval(out, &node.recorded_time)?;
    append_evidence_list(out, &node.source_evidence)?;
    Ok(())
}

/// Canonical lowercase SHA-256 for the complete relation policy record.
/// This is independent of the owner-declared RelationPolicy.sha256 unless the
/// upstream owner adopts this exact encoding.
pub fn relation_policy_sha256<D: Sha256Digest>(
    policy: &RelationPolicy,
    digest: &D,
) -> Result<String, RecordCommitmentError> {
    let bytes = canonical_relation_policy_bytes(policy)?;
    Ok(ContentId(digest.sha256(&bytes)).to_hex())
}

/// Derive a circuit context from the exact owner receipt using a caller-supplied
/// SHA-256 implementation. This verifies that the canonical relation-policy
/// digest agrees with the digest recorded in the header and policy object.
/// It does NOT authenticate receipt provenance or verify a digital signature.
pub fn circuit_context_from_projection<D: Sha256Digest>(
    receipt: &ProjectionReceipt,
    binding_id: &str,
    digest: &D,
) -> Result<CircuitContext, RecordCommitmentError> {
    let binding_projection = receipt
        .bindings
        .iter()
        .find(|item| item.binding_id == binding_id)
        .ok_or(RecordCommitmentError::BindingNotFound)?;

    if binding_projection.role_binding.binding_id != binding_projection.binding_id
        || binding_projection.role_binding.role_id != binding_projection.role_id
    {
        return Err(RecordCommitmentError::BindingSummaryMismatch);
    }

    // Preserve the owner-declared policy identity without assuming that the
    // owner uses this module's canonical encoding for its digest.
    if !receipt
        .header
        .relation_policy_sha256
        .eq_ignore_ascii_case(&receipt.relation_policy.sha256)
    {
        return Err(RecordCommitmentError::RelationPolicyDigestMismatch);
    }

    let policy_record_digest = relation_policy_sha256(&receipt.relation_policy, digest)?;
    let projection_records_bytes = canonical_dependency_closure_bytes(
        binding_projection,
        &receipt.selected_nodes,
        &receipt.selected_edges,
    )?;
    let projection_records_digest = ContentId(digest.sha256(&projection_records_bytes)).to_hex();

    let header_bytes = canonical_snapshot_header_bytes(&receipt.header)?;
    let role_bytes = canonical_role_binding_bytes(&binding_projection.role_binding)?;
    let mut role_roots = binding_projection.role_binding.root_node_ids.clone();
    role_roots.sort();

    Ok(CircuitContext {
        binding_id: binding_projection.binding_id.clone(),
        snapshot_header_sha256: ContentId(digest.sha256(&header_bytes)).to_hex(),
        role_binding_sha256: ContentId(digest.sha256(&role_bytes)).to_hex(),
        role_root_node_ids: role_roots,
        graph_snapshot_sha256: receipt.header.graph_snapshot_sha256.clone(),
        relation_policy_sha256: receipt.relation_policy.sha256.clone(),
        relation_policy_record_sha256: policy_record_digest,
        projection_records_sha256: projection_records_digest,
        as_of_valid_time_unix: receipt.header.as_of_valid_time_unix,
        snapshot_transaction_time_unix: receipt.header.snapshot_transaction_time_unix,
    })
}

fn append_identifier(out: &mut Vec<u8>, value: &str) -> Result<(), RecordCommitmentError> {
    if value.is_empty()
        || value.len() > 256
        || !value.bytes().all(|byte| {
            byte.is_ascii_alphanumeric() || matches!(byte, b'.' | b'_' | b':' | b'-' | b'/')
        })
    {
        return Err(RecordCommitmentError::InvalidIdentifier);
    }
    append_string(out, value)
}

fn append_string(out: &mut Vec<u8>, value: &str) -> Result<(), RecordCommitmentError> {
    append_count(out, value.len())?;
    out.extend_from_slice(value.as_bytes());
    Ok(())
}

fn append_count(out: &mut Vec<u8>, count: usize) -> Result<(), RecordCommitmentError> {
    let count = u32::try_from(count).map_err(|_| RecordCommitmentError::FieldTooLong)?;
    out.extend_from_slice(&count.to_be_bytes());
    Ok(())
}

fn append_usize(out: &mut Vec<u8>, value: usize) -> Result<(), RecordCommitmentError> {
    let value = u64::try_from(value).map_err(|_| RecordCommitmentError::FieldTooLong)?;
    out.extend_from_slice(&value.to_be_bytes());
    Ok(())
}

fn append_digest(out: &mut Vec<u8>, value: &str) -> Result<(), RecordCommitmentError> {
    if value.len() != 64 {
        return Err(RecordCommitmentError::InvalidDigest);
    }
    for pair in value.as_bytes().chunks_exact(2) {
        let high = hex_nibble(pair[0]).ok_or(RecordCommitmentError::InvalidDigest)?;
        let low = hex_nibble(pair[1]).ok_or(RecordCommitmentError::InvalidDigest)?;
        out.push((high << 4) | low);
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

fn append_interval(
    out: &mut Vec<u8>,
    interval: &TimeInterval,
) -> Result<(), RecordCommitmentError> {
    if interval
        .until_unix_exclusive
        .is_some_and(|until| until <= interval.from_unix)
    {
        return Err(RecordCommitmentError::InvalidTimeInterval);
    }
    out.extend_from_slice(&interval.from_unix.to_be_bytes());
    match interval.until_unix_exclusive {
        Some(until) => {
            out.push(0x01);
            out.extend_from_slice(&until.to_be_bytes());
        }
        None => out.push(0x00),
    }
    Ok(())
}

fn append_evidence_list(
    out: &mut Vec<u8>,
    evidence: &[SourceEvidence],
) -> Result<(), RecordCommitmentError> {
    if evidence.is_empty() {
        return Err(RecordCommitmentError::EmptyEvidence);
    }
    let mut canonical = evidence.to_vec();
    canonical.sort();
    append_count(out, canonical.len())?;
    for item in canonical {
        append_identifier(out, &item.id)?;
        append_digest(out, &item.sha256)?;
        append_identifier(out, &item.registry_id)?;
        append_identifier(out, &item.registry_version)?;
        append_identifier(out, &item.record_version)?;
    }
    Ok(())
}

fn currentness_tag(value: Currentness) -> u8 {
    match value {
        Currentness::Current => 0x01,
        Currentness::Stale => 0x02,
        Currentness::Revoked => 0x03,
        Currentness::Superseded => 0x04,
        Currentness::Unknown => 0x05,
    }
}

fn append_dependency_edge_record(
    out: &mut Vec<u8>,
    edge: &DependencyEdge,
) -> Result<(), RecordCommitmentError> {
    append_identifier(out, &edge.edge_id)?;
    append_identifier(out, &edge.edge_version)?;
    append_identifier(out, &edge.dependent_node_id)?;
    append_identifier(out, &edge.dependency_node_id)?;
    let relation = RelationKind::ALL
        .iter()
        .position(|candidate| *candidate == edge.relation)
        .ok_or(RecordCommitmentError::InvalidRelation)?;
    out.push(u8::try_from(relation + 1).map_err(|_| RecordCommitmentError::FieldTooLong)?);
    out.push(currentness_tag(edge.currentness));
    append_interval(out, &edge.valid_time)?;
    append_interval(out, &edge.recorded_time)?;
    append_evidence_list(out, &edge.source_evidence)
}

fn dependency_effect_tag(value: DependencyEffect) -> u8 {
    match value {
        DependencyEffect::ClaimCritical => 0x01,
        DependencyEffect::EvidentiaryLineage => 0x02,
        DependencyEffect::Optional => 0x03,
        DependencyEffect::RedundantOrFallback => 0x04,
    }
}

fn relation_disposition_tag(value: RelationDisposition) -> u8 {
    match value {
        RelationDisposition::FollowAsDependency => 0x01,
        RelationDisposition::CorrelationOnly => 0x02,
        RelationDisposition::IndependenceEvidence => 0x03,
        RelationDisposition::Unknown => 0x04,
        RelationDisposition::Unsupported => 0x05,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        CanonicalIdentity, DependencyEdge, DependencyNode, IdentityInventoryEntry, RelationKind,
        RelationRule, RoleDimensionInventory, TimeInterval,
    };

    struct TestDigest;

    impl Sha256Digest for TestDigest {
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

    fn evidence(id: &str, byte: char) -> SourceEvidence {
        SourceEvidence {
            id: id.into(),
            sha256: byte.to_string().repeat(64),
            registry_id: "registry".into(),
            registry_version: "v1".into(),
            record_version: "r1".into(),
        }
    }

    fn role() -> RoleBinding {
        RoleBinding {
            binding_id: "binding-1".into(),
            role_id: "role-1".into(),
            root_node_ids: vec!["root-b".into(), "root-a".into()],
            currentness: Currentness::Current,
            valid_time: TimeInterval {
                from_unix: 1,
                until_unix_exclusive: Some(100),
            },
            recorded_time: TimeInterval {
                from_unix: 2,
                until_unix_exclusive: None,
            },
            source_evidence: vec![evidence("ev-b", 'b'), evidence("ev-a", 'a')],
        }
    }

    fn header() -> SnapshotHeader {
        SnapshotHeader {
            schema_id: "mycelix.assure-dependency-projection".into(),
            schema_version: "0.1.0".into(),
            graph_id: "graph-1".into(),
            graph_schema_version: "lexnet-030-v1".into(),
            graph_snapshot_id: "snapshot-1".into(),
            graph_snapshot_sha256: "a".repeat(64),
            source_registry_id: "registry".into(),
            source_registry_version: "v1".into(),
            claim_id: "claim-1".into(),
            profile_id: "profile-1".into(),
            profile_version: "v1".into(),
            profile_sha256: "b".repeat(64),
            subject_id: "subject-1".into(),
            subject_sha256: "c".repeat(64),
            policy_sha256: "d".repeat(64),
            relation_policy_sha256: "e".repeat(64),
            snapshot_transaction_time_unix: 10,
            as_of_valid_time_unix: 9,
            time_quality: TimeQuality::Exact,
            closure_policy_id: "closure-1".into(),
            closure_policy_version: "1".into(),
            disclosure_mode: DisclosureMode::OpaqueCommitments,
            max_depth: 32,
            max_nodes_per_binding: 100,
            max_edges_per_binding: 100,
            max_witnesses_per_binding: 1000,
        }
    }

    fn relation_policy() -> RelationPolicy {
        RelationPolicy {
            policy_id: "lexnet-policy".into(),
            version: "v1".into(),
            sha256: "0".repeat(64),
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
        }
    }

    #[test]
    fn role_binding_encoding_ignores_order_of_set_like_fields() {
        let first = canonical_role_binding_bytes(&role()).unwrap();
        let mut reversed = role();
        reversed.root_node_ids.reverse();
        reversed.source_evidence.reverse();
        let second = canonical_role_binding_bytes(&reversed).unwrap();
        assert_eq!(first, second);
    }

    #[test]
    fn role_binding_encoding_changes_with_currentness_interval_or_evidence() {
        let baseline = canonical_role_binding_bytes(&role()).unwrap();

        let mut changed_currentness = role();
        changed_currentness.currentness = Currentness::Revoked;
        assert_ne!(
            baseline,
            canonical_role_binding_bytes(&changed_currentness).unwrap()
        );

        let mut changed_interval = role();
        changed_interval.valid_time.until_unix_exclusive = Some(99);
        assert_ne!(
            baseline,
            canonical_role_binding_bytes(&changed_interval).unwrap()
        );

        let mut changed_evidence = role();
        changed_evidence.source_evidence[0].sha256 = "f".repeat(64);
        assert_ne!(
            baseline,
            canonical_role_binding_bytes(&changed_evidence).unwrap()
        );
    }

    #[test]
    fn snapshot_header_encoding_commits_every_header_field() {
        let baseline = canonical_snapshot_header_bytes(&header()).unwrap();
        macro_rules! assert_header_field_changes {
            ($field:ident, $value:expr) => {{
                let mut changed = header();
                changed.$field = $value;
                assert_ne!(
                    baseline,
                    canonical_snapshot_header_bytes(&changed).unwrap(),
                    stringify!($field),
                );
            }};
        }

        assert_header_field_changes!(schema_id, "other-schema".into());
        assert_header_field_changes!(schema_version, "0.1.1".into());
        assert_header_field_changes!(graph_id, "other-graph".into());
        assert_header_field_changes!(graph_schema_version, "lexnet-030-v2".into());
        assert_header_field_changes!(graph_snapshot_id, "snapshot-2".into());
        assert_header_field_changes!(graph_snapshot_sha256, "f".repeat(64));
        assert_header_field_changes!(source_registry_id, "other-registry".into());
        assert_header_field_changes!(source_registry_version, "v2".into());
        assert_header_field_changes!(claim_id, "claim-2".into());
        assert_header_field_changes!(profile_id, "profile-2".into());
        assert_header_field_changes!(profile_version, "v2".into());
        assert_header_field_changes!(profile_sha256, "f".repeat(64));
        assert_header_field_changes!(subject_id, "other-subject".into());
        assert_header_field_changes!(subject_sha256, "f".repeat(64));
        assert_header_field_changes!(policy_sha256, "f".repeat(64));
        assert_header_field_changes!(relation_policy_sha256, "f".repeat(64));
        assert_header_field_changes!(snapshot_transaction_time_unix, 11);
        assert_header_field_changes!(as_of_valid_time_unix, 8);
        assert_header_field_changes!(time_quality, TimeQuality::Bounded);
        assert_header_field_changes!(closure_policy_id, "closure-2".into());
        assert_header_field_changes!(closure_policy_version, "2".into());
        assert_header_field_changes!(disclosure_mode, DisclosureMode::AuthorizedIdentifiers);
        assert_header_field_changes!(max_depth, 31);
        assert_header_field_changes!(max_nodes_per_binding, 99);
        assert_header_field_changes!(max_edges_per_binding, 99);
        assert_header_field_changes!(max_witnesses_per_binding, 999);
    }

    #[test]
    fn role_binding_encoding_commits_identity_and_both_time_intervals() {
        let baseline = canonical_role_binding_bytes(&role()).unwrap();

        let mut changed = role();
        changed.binding_id = "binding-2".into();
        assert_ne!(baseline, canonical_role_binding_bytes(&changed).unwrap());

        let mut changed = role();
        changed.role_id = "role-2".into();
        assert_ne!(baseline, canonical_role_binding_bytes(&changed).unwrap());

        let mut changed = role();
        changed.recorded_time.from_unix = 3;
        assert_ne!(baseline, canonical_role_binding_bytes(&changed).unwrap());

        let mut changed = role();
        changed.source_evidence[0].registry_version = "v2".into();
        assert_ne!(baseline, canonical_role_binding_bytes(&changed).unwrap());

        let mut changed = role();
        changed.source_evidence[0].record_version = "r2".into();
        assert_ne!(baseline, canonical_role_binding_bytes(&changed).unwrap());
    }

    #[test]
    fn relation_policy_encoding_is_order_invariant_but_semantic_change_sensitive() {
        let first = canonical_relation_policy_bytes(&relation_policy()).unwrap();
        let mut reversed = relation_policy();
        reversed.rules.reverse();
        assert_eq!(first, canonical_relation_policy_bytes(&reversed).unwrap());

        let mut changed = relation_policy();
        changed
            .rules
            .iter_mut()
            .find(|rule| rule.relation == RelationKind::DerivedFrom)
            .unwrap()
            .disposition = RelationDisposition::Unsupported;
        assert_ne!(first, canonical_relation_policy_bytes(&changed).unwrap());
    }

    #[test]
    fn relation_policy_record_digest_is_independent_of_owner_digest_and_tracks_rules() {
        let mut policy = relation_policy();
        let owner_digest = "e".repeat(64);
        policy.sha256 = owner_digest.clone();
        let baseline = relation_policy_sha256(&policy, &TestDigest).unwrap();

        policy.sha256 = "f".repeat(64);
        assert_eq!(
            relation_policy_sha256(&policy, &TestDigest).unwrap(),
            baseline,
            "the owner-declared digest is not recursively included"
        );

        policy
            .rules
            .iter_mut()
            .find(|rule| rule.relation == RelationKind::DerivedFrom)
            .unwrap()
            .disposition = RelationDisposition::Unsupported;
        assert_ne!(
            relation_policy_sha256(&policy, &TestDigest).unwrap(),
            baseline
        );
    }

    fn closure_node(id: &str, identity: char) -> DependencyNode {
        DependencyNode {
            node_id: id.into(),
            node_type: "lexnet:evidence-source".into(),
            identities: vec![CanonicalIdentity {
                dimension: FaultDomainDimension::TrustRoot,
                identity_sha256: identity.to_string().repeat(64),
            }],
            effect: DependencyEffect::ClaimCritical,
            currentness: Currentness::Current,
            valid_time: TimeInterval {
                from_unix: 1,
                until_unix_exclusive: Some(90),
            },
            recorded_time: TimeInterval {
                from_unix: 2,
                until_unix_exclusive: None,
            },
            source_evidence: vec![evidence(&format!("src-{id}"), identity)],
        }
    }

    fn closure_edge(id: &str, target: &str) -> DependencyEdge {
        DependencyEdge {
            edge_id: id.into(),
            edge_version: "1".into(),
            dependent_node_id: "root".into(),
            dependency_node_id: target.into(),
            relation: RelationKind::DerivedFrom,
            currentness: Currentness::Current,
            valid_time: TimeInterval {
                from_unix: 1,
                until_unix_exclusive: Some(90),
            },
            recorded_time: TimeInterval {
                from_unix: 2,
                until_unix_exclusive: None,
            },
            source_evidence: vec![evidence(&format!("edge-{id}"), '9')],
        }
    }

    fn closure_binding() -> BindingProjection {
        let mut role_binding = role();
        role_binding.root_node_ids = vec!["root".into()];
        BindingProjection {
            binding_id: role_binding.binding_id.clone(),
            role_id: role_binding.role_id.clone(),
            role_binding,
            closure_node_ids: vec!["root".into(), "source-a".into(), "source-b".into()],
            closure_edge_ids: vec!["edge-a".into(), "edge-b".into()],
            correlation_edge_ids: Vec::new(),
            independence_evidence_edge_ids: Vec::new(),
            blocked_node_ids: Vec::new(),
            blocked_edge_ids: Vec::new(),
            witnesses: Vec::new(),
            inventories: FaultDomainDimension::ALL
                .into_iter()
                .map(|dimension| {
                    let identities = if dimension == FaultDomainDimension::TrustRoot {
                        vec![
                            IdentityInventoryEntry {
                                identity_sha256: "1".repeat(64),
                                effect_classes: vec![DependencyEffect::ClaimCritical],
                                source_node_ids: vec!["root".into()],
                            },
                            IdentityInventoryEntry {
                                identity_sha256: "2".repeat(64),
                                effect_classes: vec![DependencyEffect::ClaimCritical],
                                source_node_ids: vec!["source-a".into()],
                            },
                            IdentityInventoryEntry {
                                identity_sha256: "3".repeat(64),
                                effect_classes: vec![DependencyEffect::ClaimCritical],
                                source_node_ids: vec!["source-b".into()],
                            },
                        ]
                    } else {
                        Vec::new()
                    };
                    RoleDimensionInventory {
                        binding_id: "binding-1".into(),
                        role_id: "role-1".into(),
                        dimension,
                        identities,
                        completeness: if dimension == FaultDomainDimension::TrustRoot {
                            CoverageDisposition::Complete
                        } else {
                            CoverageDisposition::NotApplicable {
                                rationale: "Excluded in canonical-record unit fixture.".into(),
                            }
                        },
                    }
                })
                .collect(),
            disposition: ProjectionDisposition::Complete,
        }
    }

    #[test]
    fn closure_record_encoding_is_order_invariant_and_field_sensitive() {
        let binding = closure_binding();
        let nodes = vec![
            closure_node("root", '1'),
            closure_node("source-a", '2'),
            closure_node("source-b", '3'),
        ];
        let edges = vec![
            closure_edge("edge-a", "source-a"),
            closure_edge("edge-b", "source-b"),
        ];
        let baseline = canonical_dependency_closure_bytes(&binding, &nodes, &edges).unwrap();

        let mut reversed_nodes = nodes.clone();
        reversed_nodes.reverse();
        let mut reversed_edges = edges.clone();
        reversed_edges.reverse();
        assert_eq!(
            baseline,
            canonical_dependency_closure_bytes(&binding, &reversed_nodes, &reversed_edges).unwrap()
        );

        let mut changed_edge = edges.clone();
        changed_edge[0].edge_version = "2".into();
        assert_ne!(
            baseline,
            canonical_dependency_closure_bytes(&binding, &nodes, &changed_edge).unwrap()
        );

        let mut changed_node = nodes.clone();
        changed_node[1].currentness = Currentness::Revoked;
        assert_ne!(
            baseline,
            canonical_dependency_closure_bytes(&binding, &changed_node, &edges).unwrap()
        );

        let mut changed_evidence = nodes.clone();
        changed_evidence[2].source_evidence[0].sha256 = "f".repeat(64);
        assert_ne!(
            baseline,
            canonical_dependency_closure_bytes(&binding, &changed_evidence, &edges).unwrap()
        );

        let mut changed_identity = nodes.clone();
        changed_identity[1].identities[0].identity_sha256 = "f".repeat(64);
        let mut changed_binding = binding.clone();
        let trust_inventory = changed_binding
            .inventories
            .iter_mut()
            .find(|inventory| inventory.dimension == FaultDomainDimension::TrustRoot)
            .unwrap();
        trust_inventory.identities[1].identity_sha256 = "f".repeat(64);
        trust_inventory
            .identities
            .sort_by(|left, right| left.identity_sha256.cmp(&right.identity_sha256));
        assert_ne!(
            baseline,
            canonical_dependency_closure_bytes(&changed_binding, &changed_identity, &edges)
                .unwrap()
        );
    }

    #[test]
    fn closure_record_encoding_rejects_incomplete_or_missing_records() {
        let binding = closure_binding();
        let nodes = vec![
            closure_node("root", '1'),
            closure_node("source-a", '2'),
            closure_node("source-b", '3'),
        ];
        let edges = vec![
            closure_edge("edge-a", "source-a"),
            closure_edge("edge-b", "source-b"),
        ];

        let mut incomplete = binding.clone();
        incomplete.disposition = ProjectionDisposition::Incomplete;
        assert_eq!(
            canonical_dependency_closure_bytes(&incomplete, &nodes, &edges),
            Err(RecordCommitmentError::IncompleteProjection)
        );

        assert_eq!(
            canonical_dependency_closure_bytes(&binding, &nodes[..2], &edges),
            Err(RecordCommitmentError::MissingClosureRecord)
        );

        assert_eq!(
            canonical_dependency_closure_bytes(&binding, &nodes, &edges[..1]),
            Err(RecordCommitmentError::MissingClosureRecord)
        );
    }

    #[test]
    fn closure_commitment_binds_non_traversable_relation_endpoint_records() {
        let mut binding = closure_binding();
        binding.correlation_edge_ids = vec!["correlation".into()];
        binding.independence_evidence_edge_ids = vec!["independence".into()];

        let mut correlation = closure_edge("correlation", "related-correlation");
        correlation.relation = RelationKind::PotentiallyCorrelated;
        let mut independence = closure_edge("independence", "related-independence");
        independence.relation = RelationKind::IndependenceEstablishedForProfile;

        let nodes = vec![
            closure_node("root", '1'),
            closure_node("source-a", '2'),
            closure_node("source-b", '3'),
            closure_node("related-correlation", '4'),
            closure_node("related-independence", '5'),
        ];
        let edges = vec![
            closure_edge("edge-a", "source-a"),
            closure_edge("edge-b", "source-b"),
            correlation,
            independence,
        ];
        let baseline = canonical_dependency_closure_bytes(&binding, &nodes, &edges).unwrap();

        let mut changed_related_identity = nodes.clone();
        changed_related_identity[3].identities[0].identity_sha256 = "f".repeat(64);
        assert_ne!(
            baseline,
            canonical_dependency_closure_bytes(&binding, &changed_related_identity, &edges)
                .unwrap(),
            "correlation endpoint identity must be committed separately"
        );

        let mut changed_related_evidence = nodes.clone();
        changed_related_evidence[4].source_evidence[0].sha256 = "e".repeat(64);
        assert_ne!(
            baseline,
            canonical_dependency_closure_bytes(&binding, &changed_related_evidence, &edges)
                .unwrap(),
            "independence endpoint evidence must be committed separately"
        );
    }

    #[test]
    fn closure_commitment_rejects_edge_ids_shared_across_semantic_sets() {
        let mut binding = closure_binding();
        binding.correlation_edge_ids = vec!["edge-a".into()];
        let nodes = vec![
            closure_node("root", '1'),
            closure_node("source-a", '2'),
            closure_node("source-b", '3'),
        ];
        let edges = vec![
            closure_edge("edge-a", "source-a"),
            closure_edge("edge-b", "source-b"),
        ];

        assert_eq!(
            canonical_dependency_closure_bytes(&binding, &nodes, &edges),
            Err(RecordCommitmentError::DuplicateClosureRecord)
        );
    }

    #[test]
    fn intervals_encode_unbounded_distinct_from_large_finite_end() {
        let unbounded = TimeInterval {
            from_unix: 1,
            until_unix_exclusive: None,
        };
        let finite = TimeInterval {
            from_unix: 1,
            until_unix_exclusive: Some(u64::MAX),
        };
        let mut a = Vec::new();
        let mut b = Vec::new();
        append_interval(&mut a, &unbounded).unwrap();
        append_interval(&mut b, &finite).unwrap();
        assert_ne!(a, b);
    }

    #[test]
    fn duplicate_roots_and_incomplete_policy_are_rejected() {
        let mut duplicate = role();
        duplicate.root_node_ids.push("root-a".into());
        assert_eq!(
            canonical_role_binding_bytes(&duplicate),
            Err(RecordCommitmentError::DuplicateRoot)
        );

        let mut incomplete = relation_policy();
        incomplete.rules.pop();
        assert_eq!(
            canonical_relation_policy_bytes(&incomplete),
            Err(RecordCommitmentError::IncompleteRelationPolicy)
        );
    }
}
