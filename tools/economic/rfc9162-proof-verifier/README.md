# Mycelix RFC 9162 proof verifier

A small, independent Rust implementation of the SHA-256 Merkle Tree Hash,
inclusion-proof verification, and append-only consistency-proof verification
from RFC 9162.

## Run

This crate pins the Rust toolchain in `rust-toolchain.toml` and locks the
SHA-256 dependency graph.

```sh
cargo fmt --all -- --check
cargo test --locked
cargo clippy --locked --all-targets -- -D warnings
```

## API

- `hash_leaf(entry)`: RFC 9162 leaf hash with the 0x00 domain separator.
- `hash_node(left, right)`: RFC 9162 node hash with the 0x01 domain separator.
- `tree_hash(entries)`: Merkle Tree Hash, with O(log n) auxiliary hash state.
- `verify_inclusion(entry, leaf_index, tree_size, proof, root)`: verifies a
  leaf inclusion path and rejects index, length, and root mismatches.
- `verify_consistency(old_size, new_size, old_root, new_root, proof)`: verifies
  that a new root is an append-only extension of an older root.

The verifier caps proof path lengths at 64 inclusion nodes and 65 consistency
nodes, matching the maximum path bounds for 64-bit tree sizes. Empty-tree and
equal-size consistency cases are handled explicitly.

## Trust boundary

A proof result only establishes that the supplied path recomputes to the
supplied root. It does not authenticate a tree-head signature, establish a
trusted log identity, establish that different clients saw the same tree,
or prove application-level source completeness. A separate checkpoint,
signature/key lifecycle, and witness/gossip policy must establish trust in
the root. RFC 9162 explicitly notes that Merkle proofs alone do not prevent a
misbehaving log from presenting split views.

## Qualification status

The tests include known-answer hashes, differential MTH checks against the
recursive RFC definition, every leaf inclusion for tree sizes 1–96, every
non-empty prefix consistency proof for tree sizes 2–96, and adversarial
mutation/index/length/size checks. The exact-head GitHub workflow remains the
qualification signal; a green workflow is not an external security audit.

Related specification: `tools/economic/temporal-frontier-model/README.md`.
