# ASSURE Durable Witness Circuit Format v1

Status: experimental application-specific wire format. It is not a registered standard, general-purpose serialization format, signature envelope, or authenticated evidence container.

## Purpose

Persist a compressed Root/Extend/Choice witness circuit so another process can reconstruct and validate the exact path-family structure without relying on build-local expression-index allocation order.

The package binds:
- complete CircuitContext commitments;
- the declared role-root set;
- every structural gate by SHA-256 ContentId;
- every dependency between gates by parent ContentId;
- every (root, terminal) index entry;
- one recomputed ScopeId.

It does not include the underlying selected graph records or source-evidence payloads. Their digests are included in the context, and the complete assurance package must retain those records separately. It does not authenticate the producer or verify a signature.

## Fixed profile

| Property | v1 rule |
|---|---|
| Magic | ASCII MYCIRCU1 (8 bytes) |
| Version | unsigned 16-bit integer, big-endian; value 1 |
| Hash algorithm | one-byte tag 1 = SHA-256 |
| Integers | unsigned big-endian |
| Strings | unsigned 32-bit byte length followed by UTF-8; identifiers only |
| Digest IDs | raw 32-byte SHA-256 values |
| Gate order | canonical topological order, ready gates broken by ascending ContentId |
| Terminal order | lexicographic (root_node_id, terminal_node_id) |
| Choice order | strictly ascending child ContentId |
| Max package size | 64 MiB |
| Max gates | 1,000,000 |
| Max terminal entries | 1,000,000 |
| Max role roots | 100,000 |
| Max identifier bytes | 256 |

Only ASCII identifiers accepted by the reference crate's identifier grammar are allowed: letters, digits, dot, underscore, colon, hyphen, and slash. The decoder rejects invalid UTF-8, invalid identifiers, unknown tags, unsupported versions/hash algorithms, over-limit counts, missing or forward references, duplicate content IDs, non-canonical ordering and trailing bytes.

## Field layout

Fields are concatenated in this exact order:

1. 8-byte magic, 2-byte format version, 1-byte hash algorithm tag.
2. binding_id string.
3. Six 32-byte digests, in order: SnapshotHeader, RoleBinding, graph snapshot, owner-declared relation policy, canonical relation-policy record, projection-record package.
4. 8-byte valid-time query and 8-byte transaction-time snapshot.
5. 4-byte root count followed by sorted role-root identifier strings.
6. 32-byte ScopeId.
7. 4-byte gate count, followed by gate records.
8. 4-byte terminal-index count, followed by sorted terminal-index records.

Each gate record begins with its 32-byte ContentId and a one-byte tag:

- 0x01 Root: root node identifier string.
- 0x02 Extend: parent ContentId, edge identifier string, edge-version string, target node identifier string.
- 0x03 Choice: 4-byte alternative count followed by strictly ascending child ContentId values. At least two alternatives are required.

A terminal-index record contains root identifier string, terminal identifier string and the terminal expression's 32-byte ContentId.

ScopeId is computed using the v3 scope preimage from content_address.rs, including header/role/graph/policy/projection commitments, both temporal coordinates, and the sorted (root_node_id, root ContentId) pairs. The decoder recomputes every gate ContentId from the canonical gate preimage and recomputes ScopeId; stored values are never trusted merely because they are well-formed.

## Canonicalization and validation

The encoder reorders gates into deterministic topological order. For any gate with dependencies, each parent must appear before that gate. When multiple gates are ready, the encoder chooses the smallest ContentId. This makes archive bytes independent of build-local expression indexes and of equivalent topological ordering.

The decoder independently:
1. bounds total bytes and every collection count before allocation;
2. validates the magic, version, algorithm tag, identifiers and digest sizes;
3. requires every parent/choice reference to identify a preceding gate;
4. recomputes each gate content ID from its canonical preimage;
5. checks that each Choice's alternatives have the same (root, terminal) endpoint;
6. requires exactly one Root gate for every declared role root;
7. recomputes and checks the scope digest;
8. verifies that the gate order equals deterministic topological order;
9. verifies every terminal mapping points to an expression with that exact root/terminal endpoint;
10. checks all gates are reachable backwards from at least one terminal mapping;
11. rejects trailing bytes.

This is structural package validation, not authentication of the graph owner or proof that its source inventory is true or complete.

## Versioning policy

- Changes to field order, tags, integer encoding, string grammar, canonical gate preimages or scope preimages require a new format or encoding version.
- A decoder MUST reject unknown versions and unknown mandatory gate tags; it MUST NOT best-effort parse them.
- A future extension mechanism must be designed before using reserved tags. v1 has no extension map.
- A future algorithm migration must use a distinct explicit hash-algorithm tag and a new compatibility policy; it must not silently reinterpret SHA-256 IDs.
- The signed in-toto/DSSE attestation, when implemented, should bind the complete assurance package or an immutable manifest containing the circuit archive and all referenced owner records. This binary file alone is not a signed attestation.

## Tests and acceptance

The Rust test module covers round-trip scope and witness preservation, stable reserialization, tampered terminal IDs, truncation, unsupported versions, wrong scope IDs, invalid magic and trailing bytes. These tests are authored; they are not considered executed until the exact-head Rust workflow runs and passes.

Prospective hardening still required:
- fuzz the decoder with bounded arbitrary byte strings and structured mutations;
- verify no panic or excessive allocation on malformed inputs;
- maintain cross-version golden byte fixtures;
- implement a second-language decoder and compare terminal references and witness expansions;
- preserve full source/evidence payloads in a separate package manifest;
- only later add authentication/authorization using the attestation layer in #7093.
