//! Minimal, independent RFC 9162 SHA-256 Merkle proof verifier.
//!
//! Verifies inclusion and append-only consistency relative to supplied roots.
//! It does not authenticate tree-head signatures, trusted log identity, gossip,
//! witness quorum, or application-level source completeness.

use sha2::{Digest, Sha256};
use std::error::Error;
use std::fmt;

pub const HASH_SIZE: usize = 32;
pub const MAX_INCLUSION_PROOF_NODES: usize = 64;
pub const MAX_CONSISTENCY_PROOF_NODES: usize = 65;
pub type Hash = [u8; HASH_SIZE];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProofError {
    EmptyTree,
    LeafIndexOutOfRange,
    TreeSizeRegression,
    ProofTooLong,
    EmptyConsistencyProof,
    MalformedProof,
    RootMismatch,
}

impl fmt::Display for ProofError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let message = match self {
            Self::EmptyTree => "inclusion proof cannot refer to an empty tree",
            Self::LeafIndexOutOfRange => "leaf index is outside the declared tree",
            Self::TreeSizeRegression => "new tree size is smaller than old tree size",
            Self::ProofTooLong => "proof exceeds the RFC 9162 path bound",
            Self::EmptyConsistencyProof => "non-trivial consistency proof is empty",
            Self::MalformedProof => "malformed Merkle proof",
            Self::RootMismatch => "computed root does not match the supplied root",
        };
        f.write_str(message)
    }
}

impl Error for ProofError {}

/// RFC 9162 leaf hash: SHA-256(0x00 || entry).
#[must_use]
pub fn hash_leaf(entry: &[u8]) -> Hash {
    let mut hasher = Sha256::new();
    hasher.update([0x00]);
    hasher.update(entry);
    hasher.finalize().into()
}

/// RFC 9162 internal-node hash: SHA-256(0x01 || left || right).
#[must_use]
pub fn hash_node(left: &Hash, right: &Hash) -> Hash {
    let mut hasher = Sha256::new();
    hasher.update([0x01]);
    hasher.update(left);
    hasher.update(right);
    hasher.finalize().into()
}

/// Hash an ordered entry list using the RFC 9162 Merkle Tree Hash.
/// Uses O(log n) auxiliary hashes and SHA-256(empty) for an empty list.
#[must_use]
pub fn tree_hash(entries: &[Vec<u8>]) -> Hash {
    if entries.is_empty() {
        return Sha256::digest([]).into();
    }

    let mut peaks: Vec<Hash> = Vec::with_capacity(64);
    for (index, entry) in entries.iter().enumerate() {
        let mut node = hash_leaf(entry);
        let mut carry = index as u64;
        while carry & 1 == 1 {
            let Some(left) = peaks.pop() else {
                return [0; HASH_SIZE];
            };
            node = hash_node(&left, &node);
            carry >>= 1;
        }
        peaks.push(node);
    }

    let Some(mut root) = peaks.pop() else {
        return Sha256::digest([]).into();
    };
    while let Some(left) = peaks.pop() {
        root = hash_node(&left, &root);
    }
    root
}

/// Verify an entry's inclusion in a tree of the declared size.
/// The expected root must be authenticated by a separate trust layer.
pub fn verify_inclusion(
    entry: &[u8],
    leaf_index: u64,
    tree_size: u64,
    proof: &[Hash],
    expected_root: &Hash,
) -> Result<(), ProofError> {
    verify_inclusion_hash(
        &hash_leaf(entry),
        leaf_index,
        tree_size,
        proof,
        expected_root,
    )
}

/// Verify an already-computed RFC 9162 leaf hash.
pub fn verify_inclusion_hash(
    leaf_hash: &Hash,
    leaf_index: u64,
    tree_size: u64,
    proof: &[Hash],
    expected_root: &Hash,
) -> Result<(), ProofError> {
    if tree_size == 0 {
        return Err(ProofError::EmptyTree);
    }
    if leaf_index >= tree_size {
        return Err(ProofError::LeafIndexOutOfRange);
    }
    if proof.len() > MAX_INCLUSION_PROOF_NODES {
        return Err(ProofError::ProofTooLong);
    }

    let mut fn_index = leaf_index;
    let mut sn_index = tree_size - 1;
    let mut root = *leaf_hash;

    for sibling in proof {
        if sn_index == 0 {
            return Err(ProofError::MalformedProof);
        }

        if (fn_index & 1) == 1 || fn_index == sn_index {
            root = hash_node(sibling, &root);
            if (fn_index & 1) == 0 {
                while fn_index != 0 && (fn_index & 1) == 0 {
                    fn_index >>= 1;
                    sn_index >>= 1;
                }
            }
        } else {
            root = hash_node(&root, sibling);
        }

        fn_index >>= 1;
        sn_index >>= 1;
    }

    if sn_index == 0 && &root == expected_root {
        Ok(())
    } else {
        Err(ProofError::RootMismatch)
    }
}

/// Verify that new_root commits to an append-only extension of old_root.
///
/// Implements RFC 9162 Section 2.1.4.2 for 0 < old_size < new_size and
/// defines safe boundary handling for empty and equal-size trees.
pub fn verify_consistency(
    old_size: u64,
    new_size: u64,
    old_root: &Hash,
    new_root: &Hash,
    proof: &[Hash],
) -> Result<(), ProofError> {
    if old_size > new_size {
        return Err(ProofError::TreeSizeRegression);
    }
    if proof.len() > MAX_CONSISTENCY_PROOF_NODES {
        return Err(ProofError::ProofTooLong);
    }

    let empty_root: Hash = Sha256::digest([]).into();
    if old_size == 0 {
        return if proof.is_empty() && old_root == &empty_root {
            Ok(())
        } else {
            Err(ProofError::RootMismatch)
        };
    }
    if old_size == new_size {
        return if proof.is_empty() && old_root == new_root {
            Ok(())
        } else {
            Err(ProofError::RootMismatch)
        };
    }
    if proof.is_empty() {
        return Err(ProofError::EmptyConsistencyProof);
    }

    let mut path = Vec::with_capacity(proof.len() + 1);
    if old_size.is_power_of_two() {
        path.push(*old_root);
    }
    path.extend_from_slice(proof);

    let mut fn_index = old_size - 1;
    let mut sn_index = new_size - 1;
    while (fn_index & 1) == 1 {
        fn_index >>= 1;
        sn_index >>= 1;
    }

    let Some(first) = path.first() else {
        return Err(ProofError::EmptyConsistencyProof);
    };
    let mut first_root = *first;
    let mut second_root = *first;

    for sibling in path.iter().skip(1) {
        if sn_index == 0 {
            return Err(ProofError::MalformedProof);
        }

        if (fn_index & 1) == 1 || fn_index == sn_index {
            first_root = hash_node(sibling, &first_root);
            second_root = hash_node(sibling, &second_root);

            if (fn_index & 1) == 0 {
                while fn_index != 0 && (fn_index & 1) == 0 {
                    fn_index >>= 1;
                    sn_index >>= 1;
                }
            }
        } else {
            second_root = hash_node(&second_root, sibling);
        }

        fn_index >>= 1;
        sn_index >>= 1;
    }

    if sn_index == 0 && &first_root == old_root && &second_root == new_root {
        Ok(())
    } else {
        Err(ProofError::RootMismatch)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture_entries(n: usize) -> Vec<Vec<u8>> {
        (0..n)
            .map(|i| format!("mycelix-rfc9162-fixture:{i:08}").into_bytes())
            .collect()
    }

    fn largest_power_of_two_less_than(n: usize) -> usize {
        debug_assert!(n > 1);
        let mut power = 1usize;
        while power * 2 < n {
            power *= 2;
        }
        power
    }

    fn recursive_mth(entries: &[Vec<u8>]) -> Hash {
        match entries.len() {
            0 => Sha256::digest([]).into(),
            1 => hash_leaf(&entries[0]),
            n => {
                let split = largest_power_of_two_less_than(n);
                hash_node(
                    &recursive_mth(&entries[..split]),
                    &recursive_mth(&entries[split..]),
                )
            }
        }
    }

    fn inclusion_path(entries: &[Vec<u8>], index: usize) -> Vec<Hash> {
        assert!(index < entries.len());
        if entries.len() == 1 {
            return Vec::new();
        }
        let split = largest_power_of_two_less_than(entries.len());
        if index < split {
            let mut path = inclusion_path(&entries[..split], index);
            path.push(recursive_mth(&entries[split..]));
            path
        } else {
            let mut path = inclusion_path(&entries[split..], index - split);
            path.push(recursive_mth(&entries[..split]));
            path
        }
    }

    fn consistency_subproof(
        old_size: usize,
        entries: &[Vec<u8>],
        complete_subtree: bool,
    ) -> Vec<Hash> {
        assert!(old_size > 0 && old_size <= entries.len());
        if old_size == entries.len() {
            return if complete_subtree {
                Vec::new()
            } else {
                vec![recursive_mth(entries)]
            };
        }

        let split = largest_power_of_two_less_than(entries.len());
        if old_size <= split {
            let mut proof = consistency_subproof(old_size, &entries[..split], complete_subtree);
            proof.push(recursive_mth(&entries[split..]));
            proof
        } else {
            let mut proof = consistency_subproof(old_size - split, &entries[split..], false);
            proof.push(recursive_mth(&entries[..split]));
            proof
        }
    }

    fn consistency_proof(old_size: usize, entries: &[Vec<u8>]) -> Vec<Hash> {
        consistency_subproof(old_size, entries, true)
    }

    #[test]
    fn sha256_empty_and_leaf_known_answers() {
        let empty: Hash = [
            0xe3, 0xb0, 0xc4, 0x42, 0x98, 0xfc, 0x1c, 0x14, 0x9a, 0xfb, 0xf4, 0xc8, 0x99, 0x6f,
            0xb9, 0x24, 0x27, 0xae, 0x41, 0xe4, 0x64, 0x9b, 0x93, 0x4c, 0xa4, 0x95, 0x99, 0x1b,
            0x78, 0x52, 0xb8, 0x55,
        ];
        assert_eq!(tree_hash(&[]), empty);
        let empty_entry_leaf: Hash = [
            0x6e, 0x34, 0x0b, 0x9c, 0xff, 0xb3, 0x7a, 0x98, 0x9c, 0xa5, 0x44, 0xe6, 0xbb, 0x78,
            0x0a, 0x2c, 0x78, 0x90, 0x1d, 0x3f, 0xb3, 0x37, 0x38, 0x76, 0x85, 0x11, 0xa3, 0x06,
            0x17, 0xaf, 0xa0, 0x1d,
        ];
        assert_eq!(hash_leaf(b""), empty_entry_leaf);

        let abc = hash_leaf(b"abc");
        let expected: Hash = [
            0x60, 0x9f, 0x6e, 0x36, 0xd2, 0x40, 0x55, 0x85, 0x18, 0x8d, 0x5c, 0xfd, 0x76, 0x1f,
            0x40, 0x7c, 0x7c, 0xc4, 0x6a, 0x7d, 0x3f, 0x31, 0x4c, 0x88, 0x27, 0x04, 0x69, 0xdd,
            0xe3, 0x15, 0xfc, 0xd1,
        ];
        assert_eq!(abc, expected);
    }

    #[test]
    fn streaming_mth_matches_recursive_definition_at_tree_boundaries() {
        let sizes = [
            0usize, 1, 2, 3, 4, 5, 6, 7, 8, 9, 15, 16, 17, 31, 32, 33, 63, 64, 65, 127, 128, 129,
            255, 256, 257,
        ];
        for size in sizes {
            let entries = fixture_entries(size);
            assert_eq!(
                tree_hash(&entries),
                recursive_mth(&entries),
                "MTH mismatch at {size} leaves"
            );
        }
    }

    #[test]
    fn inclusion_proofs_verify_for_every_leaf_and_small_tree_size() {
        for size in 1..=96usize {
            let entries = fixture_entries(size);
            let root = recursive_mth(&entries);
            for index in 0..size {
                let path = inclusion_path(&entries, index);
                verify_inclusion(&entries[index], index as u64, size as u64, &path, &root)
                    .unwrap_or_else(|error| panic!("size={size} index={index}: {error}"));
            }
        }
    }

    #[test]
    fn inclusion_proofs_reject_mutation_wrong_index_and_trailing_nodes() {
        let entries = fixture_entries(13);
        let root = recursive_mth(&entries);
        let proof = inclusion_path(&entries, 7);

        let mut changed_entry = entries[7].clone();
        changed_entry.push(b'!');
        assert_eq!(
            verify_inclusion(&changed_entry, 7, 13, &proof, &root),
            Err(ProofError::RootMismatch)
        );
        assert!(verify_inclusion(&entries[7], 13, 13, &proof, &root).is_err());

        let mut trailing = proof.clone();
        trailing.push([0x55; HASH_SIZE]);
        assert!(verify_inclusion(&entries[7], 7, 13, &trailing, &root).is_err());
    }

    #[test]
    fn consistency_proofs_verify_for_every_prefix_of_small_trees() {
        for new_size in 2..=96usize {
            let entries = fixture_entries(new_size);
            let new_root = recursive_mth(&entries);
            for old_size in 1..new_size {
                let old_root = recursive_mth(&entries[..old_size]);
                let proof = consistency_proof(old_size, &entries);
                verify_consistency(
                    old_size as u64,
                    new_size as u64,
                    &old_root,
                    &new_root,
                    &proof,
                )
                .unwrap_or_else(|error| {
                    panic!(
                        "old={old_size} new={new_size} path={} error={error}",
                        proof.len()
                    )
                });
            }
        }
    }

    #[test]
    fn consistency_verifier_rejects_tampering_regression_and_extra_nodes() {
        let entries = fixture_entries(17);
        let old_root = recursive_mth(&entries[..8]);
        let new_root = recursive_mth(&entries);
        let proof = consistency_proof(8, &entries);

        let mut tampered = proof.clone();
        tampered[0][0] ^= 0x80;
        assert_eq!(
            verify_consistency(8, 17, &old_root, &new_root, &tampered),
            Err(ProofError::RootMismatch)
        );

        assert_eq!(
            verify_consistency(9, 8, &old_root, &new_root, &proof),
            Err(ProofError::TreeSizeRegression)
        );

        let mut trailing = proof.clone();
        trailing.push([0x33; HASH_SIZE]);
        assert!(verify_consistency(8, 17, &old_root, &new_root, &trailing).is_err());
    }

    #[test]
    fn proof_size_and_empty_tree_bounds_are_enforced() {
        let entry = b"bounded-proof";
        let root = hash_leaf(entry);
        assert_eq!(
            verify_inclusion(entry, 0, 0, &[], &root),
            Err(ProofError::EmptyTree)
        );
        let too_long_inclusion = vec![[0x11; HASH_SIZE]; MAX_INCLUSION_PROOF_NODES + 1];
        assert_eq!(
            verify_inclusion(entry, 0, 1, &too_long_inclusion, &root),
            Err(ProofError::ProofTooLong)
        );

        let empty: Hash = Sha256::digest([]).into();
        let too_long_consistency = vec![[0x22; HASH_SIZE]; MAX_CONSISTENCY_PROOF_NODES + 1];
        assert_eq!(
            verify_consistency(1, 2, &root, &hash_node(&root, &root), &too_long_consistency),
            Err(ProofError::ProofTooLong)
        );
        assert_eq!(verify_consistency(0, 0, &empty, &empty, &[]), Ok(()));
    }

    fn decode_hex_bytes(encoded: &str) -> Vec<u8> {
        if encoded == "-" {
            return Vec::new();
        }
        assert_eq!(encoded.len() % 2, 0, "odd-length hex fixture");
        (0..encoded.len())
            .step_by(2)
            .map(|index| {
                u8::from_str_radix(&encoded[index..index + 2], 16).expect("valid hex fixture byte")
            })
            .collect()
    }

    fn decode_hex_hash(encoded: &str) -> Hash {
        let bytes = decode_hex_bytes(encoded);
        assert_eq!(bytes.len(), HASH_SIZE, "RFC hash fixture must be 32 bytes");
        let mut hash = [0u8; HASH_SIZE];
        hash.copy_from_slice(&bytes);
        hash
    }

    fn decode_hash_list(encoded: &str) -> Vec<Hash> {
        if encoded == "-" {
            return Vec::new();
        }
        encoded.split(',').map(decode_hex_hash).collect()
    }

    #[test]
    fn shared_go_rust_rfc9162_known_answer_vectors() {
        let mut leaves = 0usize;
        let mut trees = 0usize;
        let mut inclusions = 0usize;
        let mut consistencies = 0usize;

        for (line_number, line) in include_str!("../testdata/rfc9162-v1.tsv")
            .lines()
            .enumerate()
        {
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let fields: Vec<&str> = line.split('\t').collect();
            match fields.first().copied() {
                Some("LEAF") => {
                    assert_eq!(fields.len(), 3, "LEAF fields at line {}", line_number + 1);
                    let entry = decode_hex_bytes(fields[1]);
                    assert_eq!(hash_leaf(&entry), decode_hex_hash(fields[2]));
                    leaves += 1;
                }
                Some("MTH") => {
                    assert_eq!(fields.len(), 3, "MTH fields at line {}", line_number + 1);
                    let entries = if fields[1] == "-" {
                        Vec::new()
                    } else {
                        fields[1]
                            .split(',')
                            .map(decode_hex_bytes)
                            .collect::<Vec<_>>()
                    };
                    assert_eq!(tree_hash(&entries), decode_hex_hash(fields[2]));
                    trees += 1;
                }
                Some("INCLUSION") => {
                    assert_eq!(
                        fields.len(),
                        6,
                        "INCLUSION fields at line {}",
                        line_number + 1
                    );
                    let tree_size = fields[1].parse::<u64>().expect("tree size");
                    let leaf_index = fields[2].parse::<u64>().expect("leaf index");
                    verify_inclusion(
                        &decode_hex_bytes(fields[4]),
                        leaf_index,
                        tree_size,
                        &decode_hash_list(fields[5]),
                        &decode_hex_hash(fields[3]),
                    )
                    .unwrap_or_else(|error| {
                        panic!("inclusion fixture line {}: {error}", line_number + 1)
                    });
                    inclusions += 1;
                }
                Some("CONSISTENCY") => {
                    assert_eq!(
                        fields.len(),
                        6,
                        "CONSISTENCY fields at line {}",
                        line_number + 1
                    );
                    verify_consistency(
                        fields[1].parse::<u64>().expect("old tree size"),
                        fields[2].parse::<u64>().expect("new tree size"),
                        &decode_hex_hash(fields[3]),
                        &decode_hex_hash(fields[4]),
                        &decode_hash_list(fields[5]),
                    )
                    .unwrap_or_else(|error| {
                        panic!("consistency fixture line {}: {error}", line_number + 1)
                    });
                    consistencies += 1;
                }
                other => panic!(
                    "unknown RFC 9162 fixture kind at line {}: {other:?}",
                    line_number + 1
                ),
            }
        }

        assert_eq!(leaves, 3);
        assert_eq!(trees, 5);
        assert_eq!(inclusions, 4);
        assert_eq!(consistencies, 5);
    }

    #[test]
    fn consistency_boundary_cases_are_explicit() {
        let entries = fixture_entries(5);
        let empty: Hash = Sha256::digest([]).into();
        let new_root = recursive_mth(&entries);

        assert_eq!(verify_consistency(0, 5, &empty, &new_root, &[]), Ok(()));
        assert_eq!(verify_consistency(5, 5, &new_root, &new_root, &[]), Ok(()));
        assert!(verify_consistency(0, 5, &[0; HASH_SIZE], &new_root, &[]).is_err());
        assert!(verify_consistency(5, 5, &new_root, &[0; HASH_SIZE], &[]).is_err());
    }
}
