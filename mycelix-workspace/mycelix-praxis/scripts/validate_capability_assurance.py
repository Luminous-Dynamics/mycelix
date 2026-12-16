#!/usr/bin/env python3
"""Offline schema and semantic validation for Praxis Capability Assurance fixtures.

Install the pinned development dependency from requirements-capability-assurance.txt.
This script validates local files only; it performs no network or credential verification.
"""
from __future__ import annotations

import copy
import json
from pathlib import Path
from typing import Any

try:
    from jsonschema import Draft202012Validator, FormatChecker
except ImportError as exc:
    raise SystemExit(
        "Missing dependency. Run: python -m pip install -r "
        "scripts/requirements-capability-assurance.txt"
    ) from exc

ROOT = Path(__file__).resolve().parents[1]
SCHEMA_DIR = ROOT / "schemas" / "capability-assurance"
FIXTURE_DIR = ROOT / "examples" / "capability-assurance"

FILES = {
    "contract": ("assessment-contract.v1.schema.json", "assessment-contract.json"),
    "manifest": ("evidence-manifest.v1.schema.json", "evidence-manifest.json"),
    "challenge": ("challenge-request.v1.schema.json", "challenge-request.json"),
}


def load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as handle:
        value = json.load(handle)
    if not isinstance(value, dict):
        raise ValueError(f"{path} must contain a JSON object")
    return value


def validate_schema(document: dict[str, Any], schema: dict[str, Any], name: str) -> None:
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = sorted(validator.iter_errors(document), key=lambda item: list(item.path))
    if errors:
        details = "; ".join(
            f"{name} at {list(error.path)}: {error.message}" for error in errors
        )
        raise ValueError(details)


def validate_contract_semantics(contract: dict[str, Any]) -> None:
    families = {item["family"] for item in contract["scenarioFamilies"]}
    required = {"routine", "fault", "transfer"}
    if not required.issubset(families):
        raise ValueError(f"scenario coverage missing: {sorted(required - families)}")

    permissions = contract["aiPolicy"]["permissions"]
    tools = [item["tool"] for item in permissions]
    if len(tools) != len(set(tools)):
        raise ValueError("duplicate tool permission entries are ambiguous")
    if "assistive_technology" not in tools:
        raise ValueError("assistive technology must have an explicit permission")
    assistive = next(item for item in permissions if item["tool"] == "assistive_technology")
    if assistive["permission"] == "prohibited":
        raise ValueError("assistive technology cannot be generically prohibited")

    claim_ids = {item["id"] for item in contract["competencyClaims"]}
    for item in permissions:
        if item["permission"] == "prohibited" and not item.get("relatedCompetencyIds"):
            raise ValueError(
                f"prohibited tool {item['tool']} must identify the competency it would replace"
            )
        unknown = set(item.get("relatedCompetencyIds", [])) - claim_ids
        if unknown:
            raise ValueError(f"tool permission references unknown competencies: {sorted(unknown)}")

    if not contract["decisionRule"]["criticalGatesNonCompensatory"]:
        raise ValueError("critical gates must be non-compensatory")


def validate_manifest_semantics(
    manifest: dict[str, Any], contract: dict[str, Any]
) -> None:
    claim_ids = {item["id"] for item in contract["competencyClaims"]}
    artifact_ids = {item["id"] for item in manifest["artifacts"]}
    if len(artifact_ids) != len(manifest["artifacts"]):
        raise ValueError("artifact identifiers must be unique")

    result_ids = [item["competencyId"] for item in manifest["criterionResults"]]
    if len(result_ids) != len(set(result_ids)):
        raise ValueError("each competency must have at most one final criterion result")
    if set(result_ids) != claim_ids:
        raise ValueError("manifest criterion results must cover exactly the contract claims")

    for result in manifest["criterionResults"]:
        missing = set(result["evidenceArtifactIds"]) - artifact_ids
        if missing:
            raise ValueError(f"criterion references missing artifacts: {sorted(missing)}")
        if not result["evidenceArtifactIds"]:
            raise ValueError("each criterion result requires evidence")
        if result["competencyId"] not in claim_ids:
            raise ValueError("manifest contains an unknown competency")
        if result["critical"] and not result["criticalGatePassed"]:
            if manifest["decision"]["issuedAsCapabilityClaim"]:
                raise ValueError("failed critical gate cannot result in a capability award")
            if manifest["decision"]["outcome"] == "demonstrated":
                raise ValueError("failed critical gate contradicts demonstrated outcome")

    assessor = manifest["assessor"]
    attestation = assessor["attestationArtifactId"]
    if attestation not in artifact_ids:
        raise ValueError("assessor attestation artifact is absent")
    attestation_record = next(a for a in manifest["artifacts"] if a["id"] == attestation)
    if attestation_record["kind"] != "assessor_observation":
        raise ValueError("assessor attestation reference must identify assessor_observation")

    if manifest["decision"]["issuedAsCapabilityClaim"]:
        if manifest["decision"]["outcome"] != "demonstrated":
            raise ValueError("capability claim can only be issued for demonstrated outcome")
        if not manifest["decision"]["humanReviewCompleted"]:
            raise ValueError("capability claim requires completed human review")
        if assessor["independence"] not in {"independent_assessor", "independent_two_stage"}:
            raise ValueError("capability claim requires independent assessment")
        if assessor["role"] not in {"independent_assessor", "external_assessor", "two_stage_panel"}:
            raise ValueError("capability claim requires an independent assessor role")
        if not assessor.get("schemeAuthorityReference"):
            raise ValueError("capability claim requires a scheme-authority reference")


def validate_challenge_semantics(challenge: dict[str, Any]) -> None:
    authorization = challenge["holderAuthorization"]
    if authorization["status"] == "approved" and not authorization["authorizationArtifactId"]:
        raise ValueError("approved challenge requires a holder authorization artifact")
    if not challenge["safeguards"]["noAutomaticRevocation"]:
        raise ValueError("challenge failure must not automatically revoke the original credential")
    if not challenge["safeguards"]["failureIsSeparateResult"]:
        raise ValueError("challenge result must remain separate from original credential")
    if challenge["disclosure"]["rawEvidenceIncluded"]:
        raise ValueError("challenge response must not expose raw evidence by default")


def expect_rejected(name: str, fn) -> None:
    try:
        fn()
    except (ValueError, KeyError, StopIteration):
        return
    raise AssertionError(f"negative control unexpectedly passed: {name}")


def main() -> int:
    docs: dict[str, dict[str, Any]] = {}
    schemas: dict[str, dict[str, Any]] = {}

    for name, (schema_file, fixture_file) in FILES.items():
        schemas[name] = load_json(SCHEMA_DIR / schema_file)
        docs[name] = load_json(FIXTURE_DIR / fixture_file)
        validate_schema(docs[name], schemas[name], name)

    validate_contract_semantics(docs["contract"])
    validate_manifest_semantics(docs["manifest"], docs["contract"])
    validate_challenge_semantics(docs["challenge"])

    bad_contract = copy.deepcopy(docs["contract"])
    bad_contract["scenarioFamilies"] = [
        item for item in bad_contract["scenarioFamilies"] if item["family"] != "transfer"
    ]
    expect_rejected("missing transfer family", lambda: validate_contract_semantics(bad_contract))

    bad_contract = copy.deepcopy(docs["contract"])
    for item in bad_contract["aiPolicy"]["permissions"]:
        if item["tool"] == "assistive_technology":
            item["permission"] = "prohibited"
    expect_rejected("generic assistive technology prohibition", lambda: validate_contract_semantics(bad_contract))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["decision"]["issuedAsCapabilityClaim"] = True
    bad_manifest["criterionResults"][2]["criticalGatePassed"] = False
    expect_rejected("critical gate bypass", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["decision"]["issuedAsCapabilityClaim"] = True
    bad_manifest["assessor"]["independence"] = "same_instructor_with_review"
    expect_rejected("non-independent capability assessor", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["decision"]["issuedAsCapabilityClaim"] = True
    bad_manifest["criterionResults"][0]["evidenceArtifactIds"] = ["missing-artifact"]
    expect_rejected("unresolved evidence reference", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_challenge = copy.deepcopy(docs["challenge"])
    bad_challenge["safeguards"]["noAutomaticRevocation"] = False
    expect_rejected("automatic revocation on challenge failure", lambda: validate_challenge_semantics(bad_challenge))

    bad_challenge = copy.deepcopy(docs["challenge"])
    bad_challenge["disclosure"]["rawEvidenceIncluded"] = True
    expect_rejected("raw evidence disclosure", lambda: validate_challenge_semantics(bad_challenge))

    print("PASS: all 3 JSON Schemas are valid Draft 2020-12 schemas")
    print("PASS: all 3 positive fixtures pass JSON Schema and semantic validation")
    print("PASS: 7 negative controls rejected")
    print("NOTE: validates structure and local invariants only; not cryptographic proofs, authority, assessment validity, Holochain behavior or production security")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
