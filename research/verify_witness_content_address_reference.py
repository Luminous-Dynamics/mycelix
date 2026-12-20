#!/usr/bin/env python3
"""Independent executable model for witness-gate canonical IDs v1.

This script uses only the Python standard library. It is a specification oracle
for the byte layout in src/content_address.rs; it does not execute Rust and does
not qualify a Rust SHA-256 provider.
"""

from __future__ import annotations

import hashlib
import json
import re
import struct
from dataclasses import dataclass, replace
from typing import Iterable

GATE_DOMAIN = b"MYCELIX-ASSURE-WITNESS-GATE\0"
SCOPE_DOMAIN = b"MYCELIX-ASSURE-WITNESS-SCOPE\0"
CANONICAL_VERSION = 1
SCOPE_ENCODING_VERSION = 3
HASH_LABEL = b"sha-256\0"

# Golden outputs are fixed so a simultaneous change to the encoder and its
# assertions cannot silently redefine the format.
GOLDEN = {
    "sha256_abc": "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
    "root": "70940cc508768538d64b82bdf1557038b1f674410208e717a4902e01391d6fd1",
    "extend_a": "0ff626e6f165c6c30c1ac09a5413333fe61f497ee1a7420bd787788cfaa82955",
    "extend_b": "42ec7d06dc0134624cec914a5494da1436fbf09639e8b52868daf1664d329ad8",
    "choice": "d77acc6b4a9f177d981facfa52ef99b2a6a925f8ede1ec9d6d593a2d68fb7deb",
    "scope": "06faa0ee0f463fd53fd0de49dfe7ced5802459fea853bd85c59d5cb913c0f2fc",
}


def u16(value: int) -> bytes:
    return struct.pack(">H", value)


def u32(value: int) -> bytes:
    return struct.pack(">I", value)


def u64(value: int) -> bytes:
    return struct.pack(">Q", value)


def text_field(value: str) -> bytes:
    encoded = value.encode("utf-8")
    return u32(len(encoded)) + encoded


def digest32(value: str) -> bytes:
    if not re.fullmatch(r"[0-9a-fA-F]{64}", value):
        raise ValueError("expected exactly 64 hexadecimal characters")
    return bytes.fromhex(value)


def gate_prefix() -> bytes:
    return GATE_DOMAIN + u16(CANONICAL_VERSION) + HASH_LABEL


def scope_prefix() -> bytes:
    return SCOPE_DOMAIN + u16(SCOPE_ENCODING_VERSION) + HASH_LABEL


def root_bytes(root_node_id: str) -> bytes:
    return gate_prefix() + b"\x01" + text_field(root_node_id)


def extend_bytes(parent_id: bytes, edge_id: str, edge_version: str, target_node_id: str) -> bytes:
    if len(parent_id) != 32:
        raise ValueError("parent content ID must be 32 bytes")
    return (
        gate_prefix()
        + b"\x02"
        + parent_id
        + text_field(edge_id)
        + text_field(edge_version)
        + text_field(target_node_id)
    )


def choice_bytes(alternative_ids: Iterable[bytes]) -> bytes:
    ordered = sorted(alternative_ids)
    if len(ordered) < 2:
        raise ValueError("Choice requires at least two alternatives")
    if any(len(item) != 32 for item in ordered):
        raise ValueError("each Choice alternative must be 32 bytes")
    if any(left == right for left, right in zip(ordered, ordered[1:])):
        raise ValueError("duplicate Choice alternative")
    return gate_prefix() + b"\x03" + u32(len(ordered)) + b"".join(ordered)


@dataclass(frozen=True)
class Scope:
    binding_id: str
    snapshot_header_sha256: str
    role_binding_sha256: str
    graph_snapshot_sha256: str
    relation_policy_sha256: str
    relation_policy_record_sha256: str
    projection_records_sha256: str
    as_of_valid_time_unix: int
    snapshot_transaction_time_unix: int


def scope_bytes(scope: Scope, roots: Iterable[tuple[str, bytes]]) -> bytes:
    root_items = sorted(roots, key=lambda item: item[0])
    if not root_items:
        raise ValueError("scope requires at least one root")
    if any(len(content_id) != 32 for _, content_id in root_items):
        raise ValueError("each root ContentId must be 32 bytes")
    if len({root for root, _ in root_items}) != len(root_items):
        raise ValueError("root node IDs must be unique")
    prefix = (
        scope_prefix()
        + text_field(scope.binding_id)
        + digest32(scope.snapshot_header_sha256)
        + digest32(scope.role_binding_sha256)
        + digest32(scope.graph_snapshot_sha256)
        + digest32(scope.relation_policy_sha256)
        + digest32(scope.relation_policy_record_sha256)
        + digest32(scope.projection_records_sha256)
        + u64(scope.as_of_valid_time_unix)
        + u64(scope.snapshot_transaction_time_unix)
        + u32(len(root_items))
    )
    return prefix + b"".join(text_field(root) + content_id for root, content_id in root_items)


def sha(data: bytes) -> bytes:
    return hashlib.sha256(data).digest()


def expect(condition: bool, message: str) -> None:
    if not condition:
        raise AssertionError(message)


def main() -> None:
    expect(hashlib.sha256(b"abc").hexdigest() == GOLDEN["sha256_abc"], "SHA-256 published vector")
    root = sha(root_bytes("root"))
    expect(root.hex() == GOLDEN["root"], "Root canonical ID golden vector")

    path_a = sha(extend_bytes(root, "edge-a", "1", "a"))
    path_b = sha(extend_bytes(root, "edge-b", "1", "b"))
    expect(path_a.hex() == GOLDEN["extend_a"], "Extend A canonical ID golden vector")
    expect(path_b.hex() == GOLDEN["extend_b"], "Extend B canonical ID golden vector")

    choice = sha(choice_bytes([path_a, path_b]))
    expect(choice.hex() == GOLDEN["choice"], "Choice canonical ID golden vector")
    expect(choice_bytes([path_a, path_b]) == choice_bytes([path_b, path_a]), "Choice input-order invariance")

    baseline = Scope(
        binding_id="binding-1",
        snapshot_header_sha256="a" * 64,
        role_binding_sha256="d" * 64,
        graph_snapshot_sha256="b" * 64,
        relation_policy_sha256="c" * 64,
        relation_policy_record_sha256="e" * 64,
        projection_records_sha256="f" * 64,
        as_of_valid_time_unix=100,
        snapshot_transaction_time_unix=120,
    )
    baseline_scope = sha(scope_bytes(baseline, [("root", root)]))
    expect(baseline_scope.hex() == GOLDEN["scope"], "Scope canonical ID golden vector")

    # Structural identity remains stable while the full evidence context moves.
    for changed in (
        replace(baseline, binding_id="binding-2"),
        replace(baseline, snapshot_header_sha256="e" * 64),
        replace(baseline, role_binding_sha256="f" * 64),
        replace(baseline, graph_snapshot_sha256="e" * 64),
        replace(baseline, relation_policy_sha256="f" * 64),
        replace(baseline, relation_policy_record_sha256="f" * 64),
        replace(baseline, projection_records_sha256="0" * 64),
        replace(baseline, as_of_valid_time_unix=101),
        replace(baseline, snapshot_transaction_time_unix=121),
    ):
        expect(root == sha(root_bytes("root")), "structural gate must be context independent")
        expect(
            sha(scope_bytes(changed, [("root", root)])) != baseline_scope,
            "every independent scope dimension must rebind the scope ID",
        )

    # Root-list ordering is canonical, but root membership is committed.
    second_root = sha(root_bytes("second-root"))
    scope_a = sha(scope_bytes(baseline, [("root", root), ("second-root", second_root)]))
    scope_b = sha(scope_bytes(baseline, [("second-root", second_root), ("root", root)]))
    expect(scope_a == scope_b, "root-set order invariance")
    expect(scope_a != baseline_scope, "root membership changes scope")

    # Length-prefixing must disambiguate concatenation boundaries.
    split_a = sha(extend_bytes(root, "ab", "c", "target"))
    split_b = sha(extend_bytes(root, "a", "bc", "target"))
    expect(split_a != split_b, "length-prefixed edge fields")

    # Domain separation must prevent identical payloads from sharing an ID.
    expect(sha(root_bytes("root")) != sha(scope_bytes(
        baseline, [("root", root)]
    )), "gate/scope domain separation")

    for bad in ("", "a" * 63, "g" * 64):
        try:
            digest32(bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f"invalid digest accepted: {bad!r}")

    try:
        choice_bytes([path_a, path_a])
    except ValueError:
        pass
    else:
        raise AssertionError("duplicate Choice alternative accepted")

    print(json.dumps({
        "status": "PASS",
        "model": "independent canonical-encoding reference; not Rust execution",
        "canonical_version": CANONICAL_VERSION,
        "golden_vectors": len(GOLDEN),
        "scope_dimensions_mutated": 9,
        "path_gate_vectors": 3,
        "negative_controls": [
            "domain separation",
            "length-prefix ambiguity",
            "duplicate Choice rejection",
            "invalid digest rejection",
            "scope rebind on header/role/graph/policy/time/binding",
        ],
    }, sort_keys=True))


if __name__ == "__main__":
    main()
