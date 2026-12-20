#!/usr/bin/env python3
"""Compare the experimental fixed binary archive with deterministic CBOR v1.

Uses only the Python standard library. The test digest is deliberately
non-cryptographic and is only for deterministic sample construction. This
script compares byte-size and round-trip/schema-shape behavior, not production
cryptographic security or full Rust implementation performance.
"""

from __future__ import annotations

import hashlib
import json

from verify_durable_circuit_format_v1 import (
    FORMAT_VERSION,
    HASH_SHA256,
    MAGIC,
    canonical_gate_ids,
    canonical_order,
    digest_for_test,
    sample_context,
    sample_gates,
    scope_id,
    valid_identifier,
    decode_and_verify,
    encode_sample,
)

MAX_BYTES = 64 * 1024 * 1024
MAX_GATES = 1_000_000
MAX_TERMINALS = 1_000_000
MAX_ROOTS = 100_000
MAX_IDENTIFIER = 256


def cbor_head(major: int, value: int) -> bytes:
    if value < 0:
        raise ValueError("negative CBOR argument")
    prefix = major << 5
    if value < 24:
        return bytes([prefix | value])
    if value <= 0xFF:
        return bytes([prefix | 24, value])
    if value <= 0xFFFF:
        return bytes([prefix | 25]) + value.to_bytes(2, "big")
    if value <= 0xFFFFFFFF:
        return bytes([prefix | 26]) + value.to_bytes(4, "big")
    if value <= 0xFFFFFFFFFFFFFFFF:
        return bytes([prefix | 27]) + value.to_bytes(8, "big")
    raise ValueError("integer exceeds uint64")


def cbor_encode(value) -> bytes:
    if isinstance(value, bool):
        raise TypeError("booleans are not part of this profile")
    if isinstance(value, int):
        if value < 0:
            raise TypeError("negative integers are not part of this profile")
        return cbor_head(0, value)
    if isinstance(value, bytes):
        return cbor_head(2, len(value)) + value
    if isinstance(value, str):
        encoded = value.encode("utf-8")
        return cbor_head(3, len(encoded)) + encoded
    if isinstance(value, list):
        return cbor_head(4, len(value)) + b"".join(cbor_encode(item) for item in value)
    raise TypeError(f"unsupported CBOR profile value: {type(value).__name__}")


class CborReader:
    def __init__(self, data: bytes):
        self.data = data
        self.offset = 0

    def take(self, count: int) -> bytes:
        end = self.offset + count
        if end > len(self.data):
            raise ValueError("truncated CBOR")
        result = self.data[self.offset:end]
        self.offset = end
        return result

    def argument(self, additional: int) -> int:
        if additional < 24:
            return additional
        if additional == 24:
            value = self.take(1)[0]
            if value < 24:
                raise ValueError("non-preferred CBOR uint8")
            return value
        if additional == 25:
            value = int.from_bytes(self.take(2), "big")
            if value <= 0xFF:
                raise ValueError("non-preferred CBOR uint16")
            return value
        if additional == 26:
            value = int.from_bytes(self.take(4), "big")
            if value <= 0xFFFF:
                raise ValueError("non-preferred CBOR uint32")
            return value
        if additional == 27:
            value = int.from_bytes(self.take(8), "big")
            if value <= 0xFFFFFFFF:
                raise ValueError("non-preferred CBOR uint64")
            return value
        raise ValueError("indefinite/reserved CBOR lengths are forbidden")

    def item(self):
        initial = self.take(1)[0]
        major, additional = initial >> 5, initial & 0x1F
        value = self.argument(additional)

        if major == 0:
            return value
        if major == 2:
            return self.take(value)
        if major == 3:
            return self.take(value).decode("utf-8")
        if major == 4:
            if value > MAX_GATES:
                raise ValueError("CBOR array count too large")
            return [self.item() for _ in range(value)]
        raise ValueError("unsupported CBOR major type")


def sample_cbor_value() -> list:
    context = sample_context()
    gates = sample_gates()
    ids = canonical_gate_ids(gates)
    ordered_gates = canonical_order(gates, ids)
    roots = sorted(context["roots"])

    gate_records = []
    for gate in ordered_gates:
        content_id = ids[gate.key]
        if gate.kind == "root":
            gate_records.append([1, content_id, gate.key])
        elif gate.kind == "extend":
            gate_records.append([
                2,
                content_id,
                ids[gate.parent_keys[0]],
                gate.edge_id,
                gate.edge_version,
                gate.target,
            ])
        elif gate.kind == "choice":
            alternatives = sorted(ids[key] for key in gate.parent_keys)
            gate_records.append([3, content_id, alternatives])
        else:
            raise AssertionError(f"unknown gate kind {gate.kind}")

    terminal_records = []
    for (root, terminal), gate_key in sorted({
        ("root", "leaf"): "shared-leaf",
        ("root", "left"): "root-left",
        ("root", "right"): "root-right",
        ("root", "root"): "root",
        ("root", "shared"): "shared-choice",
    }.items()):
        terminal_records.append([root, terminal, ids[gate_key]])

    return [
        MAGIC.decode("ascii"),
        FORMAT_VERSION,
        HASH_SHA256,
        context["binding"],
        context["header"],
        context["role"],
        context["graph"],
        context["relation"],
        context["relation_record"],
        context["projection"],
        context["valid_time"],
        context["transaction_time"],
        roots,
        scope_id(context, ids),
        gate_records,
        terminal_records,
    ]


def validate_profile(value: list) -> None:
    if not isinstance(value, list) or len(value) != 16:
        raise ValueError("top-level CBOR array must contain exactly 16 fields")
    if value[0] != MAGIC.decode("ascii") or value[1] != FORMAT_VERSION or value[2] != HASH_SHA256:
        raise ValueError("unsupported CBOR profile header")
    if not valid_identifier(value[3]):
        raise ValueError("invalid binding identifier")
    for digest in value[4:10]:
        if not isinstance(digest, bytes) or len(digest) != 32:
            raise ValueError("invalid digest")
    if not isinstance(value[10], int) or not isinstance(value[11], int):
        raise ValueError("invalid time coordinates")
    roots = value[12]
    if not isinstance(roots, list) or not 1 <= len(roots) <= MAX_ROOTS:
        raise ValueError("invalid root list")
    if roots != sorted(set(roots)) or any(not valid_identifier(root) for root in roots):
        raise ValueError("noncanonical root list")
    if not isinstance(value[13], bytes) or len(value[13]) != 32:
        raise ValueError("invalid scope ID")

    gates = value[14]
    if not isinstance(gates, list) or not 1 <= len(gates) <= MAX_GATES:
        raise ValueError("invalid gate list")
    previous_id = None
    known = set()
    root_ids = []
    for gate in gates:
        if not isinstance(gate, list) or len(gate) < 3:
            raise ValueError("malformed gate")
        tag, content_id = gate[0], gate[1]
        if not isinstance(content_id, bytes) or len(content_id) != 32 or content_id in known:
            raise ValueError("invalid/duplicate gate ContentId")
        if tag == 1 and len(gate) == 3:
            root_id = gate[2]
            if root_id not in roots or not valid_identifier(root_id):
                raise ValueError("Root outside declared role-root set")
            root_ids.append(root_id)
        elif tag == 2 and len(gate) == 6:
            parent_id, edge_id, edge_version, target = gate[2:]
            if parent_id not in known:
                raise ValueError("forward/missing Extend parent")
            if any(not valid_identifier(field) for field in (edge_id, edge_version, target)):
                raise ValueError("invalid Extend identifier")
        elif tag == 3 and len(gate) == 3:
            alternatives = gate[2]
            if not isinstance(alternatives, list) or len(alternatives) < 2:
                raise ValueError("invalid Choice arity")
            if alternatives != sorted(set(alternatives)) or any(item not in known for item in alternatives):
                raise ValueError("noncanonical/forward Choice alternatives")
        else:
            raise ValueError("unknown gate tag or arity")
        known.add(content_id)

    if sorted(root_ids) != roots:
        raise ValueError("Root gate set differs from role roots")
    terminals = value[15]
    if not isinstance(terminals, list) or not 1 <= len(terminals) <= MAX_TERMINALS:
        raise ValueError("invalid terminal index")
    keys = []
    for terminal in terminals:
        if not isinstance(terminal, list) or len(terminal) != 3:
            raise ValueError("malformed terminal index")
        root, node, content_id = terminal
        if root not in roots or not valid_identifier(node) or content_id not in known:
            raise ValueError("terminal refers to unknown root/gate")
        keys.append((root, node))
    if keys != sorted(set(keys)):
        raise ValueError("noncanonical terminal order")


def verify() -> dict:
    binary, _ = encode_sample()
    cbor_value = sample_cbor_value()
    cbor_bytes = cbor_encode(cbor_value)
    decoded_reader = CborReader(cbor_bytes)
    decoded = decoded_reader.item()
    if decoded_reader.offset != len(cbor_bytes):
        raise AssertionError("trailing CBOR bytes")
    if cbor_encode(decoded) != cbor_bytes:
        raise AssertionError("CBOR encoding is not deterministic under round-trip")
    validate_profile(decoded)

    # The binary and CBOR representations carry the same semantic sample. The
    # CBOR is compared by its decoded typed structure; the binary archive has
    # its independent strict decoder and golden vector.
    decode_and_verify(binary)

    return {
        "status": "PASS",
        "binary_archive_bytes": len(binary),
        "binary_archive_sha256": hashlib.sha256(binary).hexdigest(),
        "deterministic_cbor_bytes": len(cbor_bytes),
        "deterministic_cbor_sha256": hashlib.sha256(cbor_bytes).hexdigest(),
        "cbor_over_binary_bytes": len(cbor_bytes) - len(binary),
        "cbor_over_binary_ratio": round(len(cbor_bytes) / len(binary), 4),
        "gate_count": len(cbor_value[14]),
        "terminal_count": len(cbor_value[15]),
        "cbor_round_trip": "PASS",
        "profile_validation": "PASS",
        "warning": "The digest provider used to construct gate IDs and ScopeId is a non-cryptographic test double.",
    }


if __name__ == "__main__":
    print(json.dumps(verify(), sort_keys=True))
