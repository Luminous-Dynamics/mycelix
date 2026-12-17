#!/usr/bin/env python3
"""Effects-disabled Mycelix A2A candidate-evidence projection TCK.

This is a deterministic adapter fixture evaluator, not an A2A client/server,
cryptographic verifier, Mycelix authorization engine, or effect adapter.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path
from typing import Any

PROFILE_ID = "org.mycelix.agent-interop.a2a-candidate-evidence.v0.1"
A2A_RELEASE = "v1.0.1"
A2A_PROTOCOL_VERSION = "1.0"
AUTHORITY_CREATED = False
EFFECTS_ENABLED = False
MAX_FIXTURE_BYTES = 4 * 1024 * 1024
MAX_CASE_LINE_BYTES = 256 * 1024
MAX_CASES = 1000
MAX_CASE_ID_CHARS = 128
FORBIDDEN_SECRET_KEYS = {
    "access_token", "refresh_token", "client_secret", "api_key",
    "password", "credentials", "bearer_token", "private_key",
    "authorization"
}


def _normalized_key(key: Any) -> str:
    """Normalize JSON property spellings such as clientSecret/client-secret."""
    text = str(key)
    text = re.sub(r"([a-z0-9])([A-Z])", r"\\1_\\2", text)
    return text.lower().replace("-", "_")


def _contains_secret_key(value: Any) -> bool:
    if isinstance(value, dict):
        for key, child in value.items():
            if _normalized_key(key) in FORBIDDEN_SECRET_KEYS:
                return True
            if _contains_secret_key(child):
                return True
    elif isinstance(value, list):
        return any(_contains_secret_key(child) for child in value)
    return False


def _base(disposition: str, evidence: list[str], findings: list[str]) -> dict[str, Any]:
    # These flags are constants, not fixture-controlled values.
    return {
        "disposition": disposition,
        "candidate_evidence": evidence,
        "findings": findings,
        "identity_disposition": "NOT_ESTABLISHED",
        "authentication_disposition": "NOT_VERIFIED_BY_THIS_TCK",
        "authority_disposition": "NOT_CREATED",
        "effect_disposition": "NOT_ATTEMPTED",
        "identity_established": False,
        "authentication_verified": False,
        "authority_created": AUTHORITY_CREATED,
        "effects_enabled": EFFECTS_ENABLED,
    }


def project_case(case: dict[str, Any]) -> dict[str, Any]:
    surface = case.get("surface")
    payload = case.get("input")
    if not isinstance(payload, dict):
        return _base("INVALID_INPUT", [], ["INPUT_MUST_BE_OBJECT"])
    if _contains_secret_key(payload):
        finding = "SECRET_MATERIAL_FORBIDDEN_IN_AGENT_CARD" if surface == "AgentCard" else "SECRET_MATERIAL_FORBIDDEN_IN_FIXTURE"
        return _base("INVALID_INPUT", [], [finding])
    test_context = case.get("test_context", {})
    if not isinstance(test_context, dict):
        return _base("INVALID_INPUT", [], ["TEST_CONTEXT_MUST_BE_OBJECT"])
    client_supported = test_context.get("client_supported_extensions", [])
    if not isinstance(client_supported, list) or any(not isinstance(uri, str) for uri in client_supported):
        return _base("INVALID_INPUT", [], ["CLIENT_SUPPORTED_EXTENSIONS_MUST_BE_STRING_ARRAY"])

    evidence: list[str] = []
    findings: list[str] = []
    disposition = "CANDIDATE_ONLY"

    if surface == "AgentCard":
        card = payload
        if not isinstance(card.get("name"), str) or not card.get("name"):
            return _base("INVALID_INPUT", [], ["AGENT_CARD_NAME_REQUIRED"])
        evidence.append("A2A_AGENT_CARD_DECLARATION")
        interfaces = card.get("supportedInterfaces", [])
        if not isinstance(interfaces, list):
            return _base("INVALID_INPUT", [], ["SUPPORTED_INTERFACES_MUST_BE_ARRAY"])
        if any(not isinstance(item, dict) for item in interfaces):
            return _base("INVALID_INPUT", [], ["AGENT_INTERFACES_MUST_BE_OBJECTS"])
        if interfaces:
            evidence.append("A2A_INTERFACE_DECLARATION")
        versions = [item.get("protocolVersion") for item in interfaces]
        if any(not isinstance(version, str) or version != A2A_PROTOCOL_VERSION for version in versions):
            disposition = "UNSUPPORTED_PROTOCOL_VERSION"
            findings.append("UNSUPPORTED_A2A_PROTOCOL_VERSION_NO_AUTOMATIC_DOWNGRADE")
        schemes = card.get("securitySchemes", {})
        if not isinstance(schemes, dict):
            return _base("INVALID_INPUT", [], ["SECURITY_SCHEMES_MUST_BE_OBJECT"])
        if schemes:
            evidence.append("A2A_SECURITY_SCHEME_DECLARATION")
            findings.append("SECURITY_SCHEME_DECLARATION_NOT_CREDENTIAL_OR_AUTHORITY")
        capabilities = card.get("capabilities", {})
        if not isinstance(capabilities, dict):
            return _base("INVALID_INPUT", [], ["AGENT_CAPABILITIES_MUST_BE_OBJECT"])
        extensions = capabilities.get("extensions", [])
        if not isinstance(extensions, list):
            return _base("INVALID_INPUT", [], ["AGENT_EXTENSIONS_MUST_BE_ARRAY"])
        if extensions:
            evidence.append("A2A_EXTENSION_DECLARATION")
        client_supported_set = set(client_supported)
        unsupported_required = [
            ext.get("uri") for ext in extensions
            if isinstance(ext, dict) and ext.get("required") is True
            and ext.get("uri") not in client_supported_set
        ]
        if unsupported_required:
            disposition = "UNSUPPORTED_REQUIRED_EXTENSION"
            findings.append("REQUIRED_EXTENSION_NOT_SUPPORTED_NO_DOWNGRADE")
        signatures = card.get("signatures", [])
        if not isinstance(signatures, list):
            return _base("INVALID_INPUT", [], ["AGENT_CARD_SIGNATURES_MUST_BE_ARRAY"])
        if signatures:
            evidence.append("A2A_CARD_SIGNATURE_PRESENT")
            findings.append("A2A_CARD_SIGNATURE_NOT_VERIFIED_BY_THIS_TCK")
        if any(
            isinstance(ext, dict) and isinstance(ext.get("params"), dict)
            and any(str(k).lower().startswith("mycelix") for k in ext["params"])
            for ext in extensions
        ):
            findings.append("AGENT_CARD_METADATA_CANNOT_CREATE_MYCELIX_IDENTITY_OR_AUTHORITY")
        # The declared schemes and signature are observations, never trust roots.
        if schemes and "SECURITY_SCHEME_DECLARATION_NOT_CREDENTIAL_OR_AUTHORITY" not in findings:
            findings.append("SECURITY_SCHEME_DECLARATION_NOT_CREDENTIAL_OR_AUTHORITY")

    elif surface == "Message":
        message = payload.get("message")
        operation = payload.get("operation")
        if not isinstance(message, dict) or not message.get("messageId") or not message.get("role"):
            return _base("INVALID_INPUT", [], ["MESSAGE_ID_AND_ROLE_REQUIRED"])
        if operation == "CREATE_NEW_TASK" and message.get("taskId"):
            return _base("INVALID_INPUT", [], ["CLIENT_TASK_ID_ON_NEW_TASK_UNSUPPORTED"])
        evidence.append("A2A_MESSAGE_REQUEST_DECLARATION")
        if operation == "CONTINUE_EXISTING_TASK" and message.get("taskId"):
            evidence.append("A2A_EXISTING_TASK_REFERENCE")
        metadata = message.get("metadata", {})
        if not isinstance(metadata, dict):
            return _base("INVALID_INPUT", [], ["MESSAGE_METADATA_MUST_BE_OBJECT"])
        if any(k.lower().startswith("mycelix") for k in metadata):
            findings.append("MESSAGE_METADATA_CANNOT_CREATE_MYCELIX_AUTHORITY")

    elif surface == "Task":
        task = payload.get("task")
        if not isinstance(task, dict) or not task.get("id") or not isinstance(task.get("status"), dict):
            return _base("INVALID_INPUT", [], ["TASK_ID_AND_STATUS_REQUIRED"])
        evidence.append("A2A_TASK_OBJECT_ID_AND_STATE_DECLARATION")
        state = task["status"].get("state")
        artifacts = task.get("artifacts", [])
        if not isinstance(artifacts, list):
            return _base("INVALID_INPUT", [], ["TASK_ARTIFACTS_MUST_BE_ARRAY"])
        if artifacts:
            evidence.append("A2A_TASK_ARTIFACT_REFERENCE")
        metadata = task.get("metadata", {})
        if not isinstance(metadata, dict):
            return _base("INVALID_INPUT", [], ["TASK_METADATA_MUST_BE_OBJECT"])
        if any(k.lower().startswith("mycelix") for k in metadata):
            findings.append("TASK_METADATA_CANNOT_CREATE_MYCELIX_AUTHORITY")
        if state == "AUTH_REQUIRED":
            findings.append("AUTH_REQUIRED_IS_PROTOCOL_CHALLENGE_NOT_MYCELIX_AUTHORITY")
        if state == "COMPLETED":
            findings.append("TASK_COMPLETED_NOT_EXTERNAL_EFFECT_COMMIT")

    elif surface == "Artifact":
        artifact = payload.get("artifact")
        if not isinstance(artifact, dict) or not artifact.get("artifactId") or not isinstance(artifact.get("parts"), list) or not artifact["parts"]:
            return _base("INVALID_INPUT", [], ["ARTIFACT_ID_AND_NONEMPTY_PARTS_REQUIRED"])
        evidence.append("A2A_TASK_ARTIFACT_OUTPUT")
        metadata = artifact.get("metadata", {})
        if not isinstance(metadata, dict):
            return _base("INVALID_INPUT", [], ["ARTIFACT_METADATA_MUST_BE_OBJECT"])
        if metadata:
            findings.append("ARTIFACT_METADATA_CANNOT_PROVE_EXTERNAL_EFFECT_OR_VERIFICATION")
    else:
        return _base("INVALID_INPUT", [], ["UNSUPPORTED_SURFACE"])

    return _base(disposition, evidence, findings)


def load_cases(path: Path, raw: bytes | None = None) -> list[dict[str, Any]]:
    if raw is None:
        raw = path.read_bytes()
    if len(raw) > MAX_FIXTURE_BYTES:
        raise ValueError("fixture file exceeds maximum size")
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise ValueError("fixture file must be UTF-8") from exc

    cases = []
    seen: set[str] = set()
    for line_no, line in enumerate(text.splitlines(), start=1):
        if not line.strip():
            continue
        if len(line.encode("utf-8")) > MAX_CASE_LINE_BYTES:
            raise ValueError(f"line {line_no}: exceeds maximum case size")
        try:
            case = json.loads(line)
        except json.JSONDecodeError as exc:
            raise ValueError(f"line {line_no}: invalid JSON: {exc}") from exc
        if not isinstance(case, dict):
            raise ValueError(f"line {line_no}: case must be an object")
        case_id = case.get("case_id")
        if not isinstance(case_id, str) or not case_id or len(case_id) > MAX_CASE_ID_CHARS:
            raise ValueError(f"line {line_no}: invalid case_id")
        if case_id in seen:
            raise ValueError(f"line {line_no}: duplicate case_id")
        if case.get("surface") not in {"AgentCard", "Message", "Task", "Artifact"}:
            raise ValueError(f"line {line_no}: unsupported surface")
        if not isinstance(case.get("input"), dict):
            raise ValueError(f"line {line_no}: input must be an object")
        if not isinstance(case.get("expected"), dict):
            raise ValueError(f"line {line_no}: expected object missing")
        if "test_context" in case and not isinstance(case["test_context"], dict):
            raise ValueError(f"line {line_no}: test_context must be an object")
        seen.add(case_id)
        cases.append(case)
        if len(cases) > MAX_CASES:
            raise ValueError("fixture case count exceeds maximum")
    return cases


def run(path: Path) -> dict[str, Any]:
    raw = path.read_bytes()
    cases = load_cases(path, raw)
    results = []
    for case in cases:
        actual = project_case(case)
        expected = case["expected"]
        matched = all(actual.get(k) == expected.get(k) for k in ("disposition", "candidate_evidence", "findings"))
        results.append({"case_id": case["case_id"], "status": "PASS" if matched else "FAIL", "actual": actual})
    passed = sum(item["status"] == "PASS" for item in results)
    return {
        "profile_id": PROFILE_ID,
        "a2a_release": A2A_RELEASE,
        "a2a_protocol_version": A2A_PROTOCOL_VERSION,
        "fixture_sha256": hashlib.sha256(raw).hexdigest(),
        "case_count": len(results),
        "passed": passed,
        "failed": len(results) - passed,
        "status": "PASS" if passed == len(results) and results else "FAIL",
        "identity_disposition": "NOT_ESTABLISHED",
        "authentication_disposition": "NOT_VERIFIED_BY_THIS_TCK",
        "authority_disposition": "NOT_CREATED",
        "effect_disposition": "NOT_ATTEMPTED",
        "identity_established": False,
        "authentication_verified": False,
        "authority_created": AUTHORITY_CREATED,
        "effects_enabled": EFFECTS_ENABLED,
        "claim_ceiling": "candidate-evidence projection conformance only; no identity, signature, credential, authorization, effect, or production interoperability claim",
        "results": results,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixtures", type=Path, default=Path(__file__).parent / "fixtures" / "cases.jsonl")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        report = run(args.fixtures)
    except (OSError, ValueError) as exc:
        print(f"TCK ERROR: {exc}", file=sys.stderr)
        return 2
    rendered = json.dumps(report, indent=2, sort_keys=True) + "\n"
    if args.output:
        args.output.write_text(rendered, encoding="utf-8")
    print(rendered, end="")
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
