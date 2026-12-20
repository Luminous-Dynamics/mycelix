#!/usr/bin/env python3
"""Independent reference for ASSURE durable witness circuit format v1.

Uses only the Python standard library. The test digest exactly mirrors the
Rust test-only provider and is deliberately NOT cryptographic. This script
validates the wire-format/golden-vector contract; it does not authenticate
source records or substitute for Rust tests.
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import struct

MAGIC = b"MYCIRCU1"
FORMAT_VERSION = 1
HASH_SHA256 = 1
MAX_BYTES = 64 * 1024 * 1024
MAX_GATES = 1_000_000
MAX_TERMINALS = 1_000_000
MAX_ROOTS = 100_000
MAX_IDENTIFIER = 256

GATE_DOMAIN = b"MYCELIX-ASSURE-WITNESS-GATE\0"
SCOPE_DOMAIN = b"MYCELIX-ASSURE-WITNESS-SCOPE\0"
SCOPE_VERSION = 3
U64_MASK = (1 << 64) - 1

def digest_for_test(data: bytes) -> bytes:
    """Mirrors the Rust TestDigest; not SHA-256 and not production-safe."""
    lanes = [
        0xCBF29CE484222325,
        0x9E3779B97F4A7C15,
        0x6A09E667F3BCC908,
        0xBB67AE8584CAA73B,
    ]
    for index, byte in enumerate(data):
        lane = index % 4
        rot = ((index << 17) | (index >> (64 - 17))) & U64_MASK
        lanes[lane] ^= (byte + rot) & U64_MASK
        value = (lanes[lane] * 0x100000001B3) & U64_MASK
        shift = (index % 63) + 1
        lanes[lane] = ((value << shift) | (value >> (64 - shift))) & U64_MASK
    return b"".join(value.to_bytes(8, "big") for value in lanes)

def u16(value: int) -> bytes:
    return struct.pack(">H", value)

def u32(value: int) -> bytes:
    return struct.pack(">I", value)

def u64(value: int) -> bytes:
    return struct.pack(">Q", value)

def string(value: str) -> bytes:
    raw = value.encode("utf-8")
    if not valid_identifier(value):
        raise ValueError("invalid identifier")
    return u32(len(raw)) + raw

def valid_identifier(value: str) -> bool:
    allowed = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._:-/")
    return bool(value) and len(value.encode("utf-8")) <= MAX_IDENTIFIER and all(ch in allowed for ch in value)

def gate_root(root: str) -> bytes:
    return GATE_DOMAIN + u16(1) + b"sha-256\0" + b"\x01" + string(root)

def gate_extend(parent_id: bytes, edge_id: str, edge_version: str, target: str) -> bytes:
    return (
        GATE_DOMAIN + u16(1) + b"sha-256\0" + b"\x02" + parent_id
        + string(edge_id) + string(edge_version) + string(target)
    )

def gate_choice(children: list[bytes]) -> bytes:
    ordered = sorted(children)
    if len(ordered) < 2 or len(set(ordered)) != len(ordered):
        raise ValueError("invalid choice")
    return GATE_DOMAIN + u16(1) + b"sha-256\0" + b"\x03" + u32(len(ordered)) + b"".join(ordered)

@dataclass(frozen=True)
class Gate:
    key: str
    kind: str
    parent_keys: tuple[str, ...]
    edge_id: str = ""
    edge_version: str = ""
    target: str = ""

def sample_context() -> dict:
    return {
        "binding": "binding-durable",
        "header": bytes.fromhex("a" * 64),
        "role": bytes.fromhex("b" * 64),
        "graph": bytes.fromhex("c" * 64),
        "relation": bytes.fromhex("d" * 64),
        "relation_record": bytes.fromhex("e" * 64),
        "projection": bytes.fromhex("f" * 64),
        "valid_time": 100,
        "transaction_time": 125,
        "roots": ["root"],
    }

def sample_gates() -> list[Gate]:
    return [
        Gate("root", "root", ()),
        Gate("root-left", "extend", ("root",), "e-root-left", "1", "left"),
        Gate("root-right", "extend", ("root",), "e-root-right", "1", "right"),
        Gate("left-shared", "extend", ("root-left",), "e-left-shared", "2", "shared"),
        Gate("right-shared", "extend", ("root-right",), "e-right-shared", "1", "shared"),
        Gate("shared-choice", "choice", ("left-shared", "right-shared")),
        Gate("shared-leaf", "extend", ("shared-choice",), "e-shared-leaf", "1", "leaf"),
    ]

def canonical_gate_ids(gates: list[Gate]) -> dict[str, bytes]:
    ids: dict[str, bytes] = {}
    for gate in gates:
        if gate.kind == "root":
            preimage = gate_root(gate.key)
        elif gate.kind == "extend":
            parent = ids[gate.parent_keys[0]]
            preimage = gate_extend(parent, gate.edge_id, gate.edge_version, gate.target)
        elif gate.kind == "choice":
            preimage = gate_choice([ids[key] for key in gate.parent_keys])
        else:
            raise ValueError("unknown gate kind")
        ids[gate.key] = digest_for_test(preimage)
    return ids

def canonical_order(gates: list[Gate], ids: dict[str, bytes]) -> list[Gate]:
    by_key = {gate.key: gate for gate in gates}
    remaining = {gate.key: len(gate.parent_keys) for gate in gates}
    children = {gate.key: [] for gate in gates}
    for gate in gates:
        for parent in gate.parent_keys:
            children[parent].append(gate.key)
    ready = sorted((key for key, count in remaining.items() if count == 0), key=lambda key: ids[key])
    output: list[Gate] = []
    while ready:
        key = ready.pop(0)
        output.append(by_key[key])
        for child in children[key]:
            remaining[child] -= 1
            if remaining[child] == 0:
                ready.append(child)
                ready.sort(key=lambda item: ids[item])
    if len(output) != len(gates):
        raise ValueError("cyclic gate graph")
    return output

def scope_id(context: dict, ids: dict[str, bytes]) -> bytes:
    roots = sorted(context["roots"])
    payload = (
        SCOPE_DOMAIN + u16(SCOPE_VERSION) + b"sha-256\0"
        + string(context["binding"])
        + context["header"] + context["role"] + context["graph"]
        + context["relation"] + context["relation_record"] + context["projection"]
        + u64(context["valid_time"]) + u64(context["transaction_time"])
        + u32(len(roots))
    )
    for root in roots:
        payload += string(root) + ids[root]
    return digest_for_test(payload)

def encode_sample() -> tuple[bytes, dict]:
    context = sample_context()
    gates = sample_gates()
    ids = canonical_gate_ids(gates)
    order = canonical_order(gates, ids)

    output = bytearray(MAGIC + u16(FORMAT_VERSION) + bytes([HASH_SHA256]))
    output += string(context["binding"])
    for field in ("header", "role", "graph", "relation", "relation_record", "projection"):
        output += context[field]
    output += u64(context["valid_time"]) + u64(context["transaction_time"])

    roots = sorted(context["roots"])
    output += u32(len(roots))
    for root in roots:
        output += string(root)
    output += scope_id(context, ids)

    output += u32(len(order))
    for gate in order:
        output += ids[gate.key]
        if gate.kind == "root":
            output += b"\x01" + string(gate.key)
        elif gate.kind == "extend":
            output += b"\x02" + ids[gate.parent_keys[0]]
            output += string(gate.edge_id) + string(gate.edge_version) + string(gate.target)
        elif gate.kind == "choice":
            child_ids = sorted(ids[key] for key in gate.parent_keys)
            output += b"\x03" + u32(len(child_ids)) + b"".join(child_ids)
        if len(output) > MAX_BYTES:
            raise ValueError("package too large")

    terminals = {
        ("root", "leaf"): "shared-leaf",
        ("root", "left"): "root-left",
        ("root", "right"): "root-right",
        ("root", "root"): "root",
        ("root", "shared"): "shared-choice",
    }
    output += u32(len(terminals))
    for (root, terminal), gate_key in sorted(terminals.items()):
        output += string(root) + string(terminal) + ids[gate_key]
    return bytes(output), {"context": context, "gates": gates, "ids": ids, "terminals": terminals}

class Reader:
    def __init__(self, data: bytes):
        self.data = data
        self.offset = 0

    def take(self, length: int) -> bytes:
        end = self.offset + length
        if end > len(self.data):
            raise ValueError("truncated")
        value = self.data[self.offset:end]
        self.offset = end
        return value

    def count(self, maximum: int) -> int:
        value = int.from_bytes(self.take(4), "big")
        if value > maximum:
            raise ValueError("count limit")
        return value

    def text(self) -> str:
        size = self.count(MAX_IDENTIFIER)
        if size == 0:
            raise ValueError("empty identifier")
        value = self.take(size).decode("utf-8")
        if not valid_identifier(value):
            raise ValueError("invalid identifier")
        return value

def decode_and_verify(data: bytes) -> dict:
    if len(data) > MAX_BYTES:
        raise ValueError("package too large")
    reader = Reader(data)
    if reader.take(8) != MAGIC:
        raise ValueError("bad magic")
    if int.from_bytes(reader.take(2), "big") != FORMAT_VERSION:
        raise ValueError("bad version")
    if reader.take(1)[0] != HASH_SHA256:
        raise ValueError("bad hash algorithm")

    context = {"binding": reader.text()}
    for field in ("header", "role", "graph", "relation", "relation_record", "projection"):
        context[field] = reader.take(32)
    context["valid_time"] = int.from_bytes(reader.take(8), "big")
    context["transaction_time"] = int.from_bytes(reader.take(8), "big")
    root_count = reader.count(MAX_ROOTS)
    context["roots"] = [reader.text() for _ in range(root_count)]
    if not context["roots"] or context["roots"] != sorted(set(context["roots"])):
        raise ValueError("noncanonical roots")
    declared_scope = reader.take(32)

    gate_count = reader.count(MAX_GATES)
    if gate_count == 0:
        raise ValueError("empty gates")
    ids: dict[bytes, int] = {}
    content_ids: list[bytes] = []
    records: list[dict] = []
    endpoints: list[tuple[str, str]] = []
    dependencies: list[list[int]] = []
    root_commitments: list[tuple[str, bytes]] = []
    for index in range(gate_count):
        expected_id = reader.take(32)
        if expected_id in ids:
            raise ValueError("duplicate content ID")
        tag = reader.take(1)[0]
        if tag == 1:
            root = reader.text()
            if root not in context["roots"]:
                raise ValueError("root mismatch")
            record = {"kind": "root", "root": root}
            endpoint = (root, root)
            deps: list[int] = []
            root_commitments.append((root, expected_id))
            preimage = gate_root(root)
        elif tag == 2:
            parent_id = reader.take(32)
            if parent_id not in ids:
                raise ValueError("forward parent reference")
            parent_index = ids[parent_id]
            edge_id = reader.text()
            version = reader.text()
            target = reader.text()
            parent_endpoint = endpoints[parent_index]
            record = {"kind": "extend", "parent": parent_index, "edge": edge_id, "version": version, "target": target}
            endpoint = (parent_endpoint[0], target)
            deps = [parent_index]
            preimage = gate_extend(parent_id, edge_id, version, target)
        elif tag == 3:
            count = reader.count(index)
            if count < 2:
                raise ValueError("choice arity")
            child_ids = [reader.take(32) for _ in range(count)]
            if child_ids != sorted(set(child_ids)):
                raise ValueError("choice order")
            if any(child not in ids for child in child_ids):
                raise ValueError("forward choice ref")
            child_indexes = [ids[child] for child in child_ids]
            child_endpoints = [endpoints[child] for child in child_indexes]
            if any(endpoint != child_endpoints[0] for endpoint in child_endpoints[1:]):
                raise ValueError("choice endpoint mismatch")
            record = {"kind": "choice", "children": child_indexes}
            endpoint = child_endpoints[0]
            deps = child_indexes
            preimage = gate_choice(child_ids)
        else:
            raise ValueError("unknown gate")
        if digest_for_test(preimage) != expected_id:
            raise ValueError("bad gate digest")
        ids[expected_id] = index
        content_ids.append(expected_id)
        records.append(record)
        endpoints.append(endpoint)
        dependencies.append(deps)

    if sorted(root for root, _ in root_commitments) != context["roots"]:
        raise ValueError("root commitment set mismatch")
    scope_preimage = (
        SCOPE_DOMAIN + u16(SCOPE_VERSION) + b"sha-256\0"
        + string(context["binding"])
        + context["header"] + context["role"] + context["graph"]
        + context["relation"] + context["relation_record"] + context["projection"]
        + u64(context["valid_time"]) + u64(context["transaction_time"])
        + u32(len(context["roots"]))
    )
    for root, content_id in sorted(root_commitments):
        scope_preimage += string(root) + content_id
    if digest_for_test(scope_preimage) != declared_scope:
        raise ValueError("bad scope digest")

    # Require the unique ContentId-tiebroken topological order emitted by v1.
    remaining = [len(parents) for parents in dependencies]
    children = [[] for _ in range(gate_count)]
    for child_index, parents in enumerate(dependencies):
        for parent_index in parents:
            children[parent_index].append(child_index)
    ready = sorted((content_ids[index], index) for index, degree in enumerate(remaining) if degree == 0)
    canonical_indexes = []
    while ready:
        _, gate_index = ready.pop(0)
        canonical_indexes.append(gate_index)
        for child_index in children[gate_index]:
            remaining[child_index] -= 1
            if remaining[child_index] == 0:
                ready.append((content_ids[child_index], child_index))
                ready.sort()
    if canonical_indexes != list(range(gate_count)):
        raise ValueError("noncanonical topological gate order")

    terminal_count = reader.count(MAX_TERMINALS)
    if terminal_count == 0:
        raise ValueError("empty terminal index")
    terminals = {}
    previous = None
    terminal_indexes = []
    for _ in range(terminal_count):
        root, terminal = reader.text(), reader.text()
        key = (root, terminal)
        if previous is not None and key <= previous:
            raise ValueError("terminal ordering")
        previous = key
        content_id = reader.take(32)
        if content_id not in ids:
            raise ValueError("missing terminal gate")
        index = ids[content_id]
        if endpoints[index] != key:
            raise ValueError("terminal endpoint mismatch")
        terminals[key] = index
        terminal_indexes.append(index)
    if reader.offset != len(data):
        raise ValueError("trailing bytes")

    reached: set[int] = set()
    stack = list(terminal_indexes)
    while stack:
        index = stack.pop()
        if index in reached:
            continue
        reached.add(index)
        stack.extend(dependencies[index])
    if len(reached) != gate_count:
        raise ValueError("unreachable gates")

    return {"scope_id": declared_scope, "gate_count": gate_count, "terminals": terminals, "endpoints": endpoints}

def verify() -> dict:
    archive, sample = encode_sample()
    decoded = decode_and_verify(archive)
    test_digest_hex = digest_for_test(archive).hex()
    archive_sha256 = hashlib.sha256(archive).hexdigest()
    if len(archive) != 1153:
        raise AssertionError(f"unexpected archive byte length: {len(archive)}")
    if test_digest_hex != "37d2c8366eac372b317facd594a9d83251a43bed64e516777466f52e3a6684ba":
        raise AssertionError("Rust/Python test-digest golden vector mismatch")
    if archive_sha256 != "32b8862b2a735432a8602e81e0410d617c92505d753e2eae9e6c697e85eff240":
        raise AssertionError("archive SHA-256 golden vector mismatch")
    if decoded["scope_id"].hex() != "569dcc3a225991a475d0cc32909eace54bfe15f4250a529fb13b59475c0c324e":
        raise AssertionError("scope golden vector mismatch")

    negative_cases = 0
    mutations = [
        archive[:7],
        archive + b"\0",
        archive[:8] + b"\0\x02" + archive[10:],
        archive[:100],
    ]
    for candidate in mutations:
        try:
            decode_and_verify(candidate)
        except (ValueError, IndexError, struct.error):
            negative_cases += 1
        else:
            raise AssertionError("malformed package was accepted")

    return {
        "status": "PASS",
        "archive_bytes": len(archive),
        "archive_sha256": archive_sha256,
        "test_digest_golden": test_digest_hex,
        "scope_id_test_provider": decoded["scope_id"].hex(),
        "gate_count": decoded["gate_count"],
        "terminal_count": len(decoded["terminals"]),
        "negative_controls_rejected": negative_cases,
        "warning": "TestDigest is deliberately non-cryptographic; golden bytes verify wire layout only.",
    }

if __name__ == "__main__":
    print(verify())
