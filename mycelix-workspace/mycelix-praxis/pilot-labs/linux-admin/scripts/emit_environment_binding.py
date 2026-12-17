#!/usr/bin/env python3
"""Emit the environment binding required by Praxis evidence-manifest v1.

This is a build/CI adapter, not an authority or credential issuer. It hashes
Nix closure metadata and the versioned task/policy source set into a
reproducible receipt. The Rust Praxis validator remains the typed decision
boundary and does not trust this script as an independent authority.
"""

from __future__ import annotations

import hashlib
import json
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
PROFILE_PATH = ROOT / "profile.json"
TOOL_POLICY_PATH = ROOT / "tool-policy.json"
BLUEPRINT_FILES = (
    "flake.nix",
    "flake.lock",
    "configuration.nix",
    "health-service.py",
    "candidate-brief.md",
    "assessor-notes.md",
    "profile.json",
    "tool-policy.json",
)


def canonical_json(value: Any) -> bytes:
    return json.dumps(
        value,
        ensure_ascii=True,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")


def sha256_reference(payload: bytes) -> str:
    return f"sha256:{hashlib.sha256(payload).hexdigest()}"


def normalize_closure_metadata(value: Any) -> list[dict[str, Any]]:
    """Normalize Nix path-info JSON v1 maps or list-shaped responses."""
    if isinstance(value, dict):
        entries = [
            {"path": path, **metadata}
            for path, metadata in value.items()
            if path != "storeDir"
        ]
    elif isinstance(value, list):
        entries = value
    else:
        raise ValueError("nix path-info JSON must be a map or list")

    normalized: list[dict[str, Any]] = []
    for entry in entries:
        if not isinstance(entry, dict):
            raise ValueError("nix path-info entry must be an object")
        path = entry.get("path")
        nar_hash = entry.get("narHash")
        references = entry.get("references", [])
        if not isinstance(path, str) or not path.startswith("/nix/store/"):
            raise ValueError("Nix closure entry has no valid store path")
        if not isinstance(nar_hash, str) or not nar_hash:
            raise ValueError(f"Nix closure entry {path} has no NAR hash")
        if not isinstance(references, list) or any(
            not isinstance(reference, str) for reference in references
        ):
            raise ValueError(f"Nix closure entry {path} has invalid references")
        normalized.append(
            {
                "path": path,
                "narHash": nar_hash,
                "references": sorted(set(references)),
            }
        )

    normalized.sort(key=lambda item: item["path"])
    if not normalized:
        raise ValueError("Nix closure metadata is empty")
    paths = [item["path"] for item in normalized]
    if len(paths) != len(set(paths)):
        raise ValueError("Nix closure metadata contains duplicate store paths")
    return normalized


def run_checked(arguments: list[str]) -> str:
    result = subprocess.run(
        arguments,
        cwd=ROOT,
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        raise RuntimeError(
            f"command failed ({result.returncode}): {' '.join(arguments)}\n"
            f"{result.stderr.strip()}"
        )
    return result.stdout


def build_vm_path() -> str:
    output = run_checked(
        ["nix", "build", ".#linux-admin-vm", "--no-link", "--print-out-paths"]
    )
    paths = [
        line.strip()
        for line in output.splitlines()
        if line.strip().startswith("/nix/store/")
    ]
    if len(paths) != 1:
        raise ValueError(f"expected one VM build output, found {len(paths)}")
    return paths[0]


def validate_tool_policy_version(
    profile: dict[str, str],
    policy: dict[str, Any],
) -> None:
    policy_id = policy.get("policyId")
    policy_version = policy.get("version")
    if not isinstance(policy_id, str) or not policy_id.strip():
        raise ValueError("tool policy must declare a non-empty policyId")
    if not isinstance(policy_version, str) or not policy_version.strip():
        raise ValueError("tool policy must declare a non-empty version")
    expected_reference = f"{policy_id}@{policy_version}"
    if profile.get("toolPolicyVersion") != expected_reference:
        raise ValueError(
            "profile toolPolicyVersion does not match tool-policy.json "
            f"(expected {expected_reference})"
        )


def load_profile() -> dict[str, str]:
    profile = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
    policy = json.loads(TOOL_POLICY_PATH.read_text(encoding="utf-8"))
    validate_tool_policy_version(profile, policy)
    expected = (
        "environmentId",
        "runtimeProfile",
        "blueprintId",
        "blueprintVersion",
        "taskVersion",
        "toolPolicyVersion",
    )
    for field in expected:
        value = profile.get(field)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"profile field {field} must be a non-empty string")
    return {field: profile[field] for field in expected}


def blueprint_digest() -> str:
    records = []
    for relative_path in BLUEPRINT_FILES:
        path = ROOT / relative_path
        if not path.is_file():
            raise FileNotFoundError(f"blueprint source file is absent: {relative_path}")
        records.append(
            {
                "path": relative_path,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            }
        )
    return sha256_reference(canonical_json(records))


def collect_binding() -> dict[str, str]:
    profile = load_profile()
    vm_path = build_vm_path()
    path_info = run_checked(
        [
            "nix",
            "path-info",
            "--json",
            "--json-format",
            "1",
            "--recursive",
            vm_path,
        ]
    )
    closure = normalize_closure_metadata(json.loads(path_info))
    binding = {
        **profile,
        "environmentDigest": sha256_reference(canonical_json(closure)),
        "blueprintDigest": blueprint_digest(),
    }
    return binding


def main() -> int:
    try:
        print(json.dumps(collect_binding(), indent=2, sort_keys=True))
        return 0
    except (FileNotFoundError, json.JSONDecodeError, RuntimeError, ValueError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
