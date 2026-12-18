#!/usr/bin/env python3
"""Exercise the exact pinned #5215 Rust permission owner from LEGAL-INTEROP-TCK."""
from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path
from typing import Any

import jsonschema


EXPECTED = {
    "benchmark-evaluation-allowed-v0.1.json": (
        "allowed", "admitted", "operation_explicitly_permitted_within_scope"
    ),
    "cache-denied-v0.1.json": (
        "denied", "denied", "operation_explicitly_denied"
    ),
    "indexing-unknown-v0.1.json": (
        "unknown", "unknown", "overlapping_grants_include_unknown_permission"
    ),
    "retrieval-retention-exceeded-v0.1.json": (
        "allowed", "denied", "requested_retention_exceeds_grant_limit"
    ),
    "benchmark-terms-mismatch-v0.1.json": (
        "unknown", "unknown", "terms_digest_mismatch_requires_rereview"
    ),
}


class OwnerContractError(ValueError):
    pass


def load_json(path: Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise OwnerContractError(f"cannot load {path}: {exc}") from exc


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def validate_schema(schema_path: Path, instance: Any, name: str) -> None:
    schema = load_json(schema_path)
    jsonschema.Draft202012Validator.check_schema(schema)
    errors = sorted(
        jsonschema.Draft202012Validator(schema).iter_errors(instance),
        key=lambda error: list(error.absolute_path),
    )
    if errors:
        rendered = "; ".join(
            f"{name}:{'/'.join(map(str, error.absolute_path))}: {error.message}"
            for error in errors[:5]
        )
        raise OwnerContractError(rendered)


def run_owner(owner_dir: Path, profile: Path, request: Path) -> dict[str, Any]:
    cargo_toml = owner_dir / "Cargo.toml"
    command = [
        "cargo", "run", "--quiet", "--manifest-path", str(cargo_toml),
        "--", "check", str(profile), str(request),
    ]
    completed = subprocess.run(
        command,
        cwd=owner_dir,
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise OwnerContractError(
            f"owner evaluator failed ({completed.returncode}) for {request.name}: "
            f"{completed.stderr[-3000:]}"
        )
    try:
        result = json.loads(completed.stdout)
    except json.JSONDecodeError as exc:
        raise OwnerContractError(
            f"owner evaluator did not return JSON for {request.name}: "
            f"{completed.stdout[-1000:]}"
        ) from exc
    return result


def validate_owner_binding(owner_dir: Path, binding: dict[str, Any]) -> None:
    result = subprocess.run(
        ["git", "-C", str(owner_dir), "rev-parse", "HEAD"],
        text=True, capture_output=True, check=True,
    )
    actual_sha = result.stdout.strip()
    if actual_sha != binding["owner_commit_sha"]:
        raise OwnerContractError(
            f"owner contract pin mismatch: expected {binding['owner_commit_sha']}, got {actual_sha}"
        )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--owner-dir", required=True, type=Path)
    args = parser.parse_args()

    package_dir = args.owner_dir.resolve()
    tck_root = Path(__file__).resolve().parents[1]
    binding = load_json(tck_root / "OWNER_CONTRACT_BINDINGS_001.json")
    validate_owner_binding(package_dir, binding)

    profile_schema = package_dir / binding["profile_schema"]
    request_schema = package_dir / binding["request_schema"]
    receipt_schema = package_dir / binding["receipt_schema"]
    profile_path = package_dir / binding["profile_fixture"]
    profile = load_json(profile_path)

    validate_schema(profile_schema, profile, "profile")
    profile_bytes = profile_path.read_bytes()
    expected_content = profile["source"]["content_sha256"]
    expected_terms = profile["terms"]["terms_sha256"]
    if expected_content != sha256(
        (package_dir / "fixtures" / "fictional-legal-source-snapshot-v1.txt").read_bytes()
    ):
        raise OwnerContractError("owner profile content digest does not match exact fixture bytes")
    if expected_terms != sha256(
        (package_dir / "fixtures" / "fictional-publisher-terms-v1.txt").read_bytes()
    ):
        raise OwnerContractError("owner profile terms digest does not match exact fixture bytes")

    results: list[tuple[str, str, str]] = []
    for relative in binding["request_fixtures"]:
        request_path = package_dir / relative
        request = load_json(request_path)
        validate_schema(request_schema, request, request_path.name)
        receipt = run_owner(package_dir, profile_path, request_path)
        validate_schema(receipt_schema, receipt, f"{request_path.name}.receipt")

        expected = EXPECTED[request_path.name]
        actual = (
            receipt["permission_decision"],
            receipt["admission_decision"],
            receipt["reason_code"],
        )
        if actual != expected:
            raise OwnerContractError(
                f"{request_path.name}: expected {expected}, received {actual}"
            )
        if receipt["profile_id"] != profile["profile_id"]:
            raise OwnerContractError(f"{request_path.name}: profile identity mismatch")
        if receipt["profile_sha256"] != sha256(profile_bytes):
            raise OwnerContractError(f"{request_path.name}: profile byte digest mismatch")
        request_bytes = request_path.read_bytes()
        if receipt["request_sha256"] != sha256(request_bytes):
            raise OwnerContractError(f"{request_path.name}: request byte digest mismatch")
        if receipt["request"] != request:
            raise OwnerContractError(f"{request_path.name}: embedded request does not match")
        if receipt["expected_terms_sha256"] != expected_terms:
            raise OwnerContractError(f"{request_path.name}: expected terms digest mismatch")
        if receipt["expected_source_sha256"] != expected_content:
            raise OwnerContractError(f"{request_path.name}: expected source digest mismatch")
        results.append((request_path.name, receipt["admission_decision"], receipt["reason_code"]))

    print(
        "LEGAL_INTEROP_OWNER_PERMISSION_PASS "
        f"owner_commit={binding['owner_commit_sha']} "
        f"fixtures={len(results)}"
    )
    for name, decision, reason in results:
        print(f"OWNER_PERMISSION_CASE {name} admission={decision} reason={reason}")
    print(
        "AUTHENTICITY_BOUNDARY: owner JSON receipts bind exact profile/request bytes "
        "but are unsigned; this check does not authenticate the evaluator or reviewer. "
        "See #5220 for receipt authentication work."
    )
    print(
        "NONCLAIMS: lawful use, copyright/licensing opinion, publisher ownership, "
        "source authority, legal applicability or permission beyond the exact fixture."
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except OwnerContractError as exc:
        print(f"LEGAL_INTEROP_OWNER_PERMISSION_FAIL: {exc}", file=sys.stderr)
        raise SystemExit(1)
