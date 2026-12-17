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
    "envelope": ("capability-envelope.v1.schema.json", "capability-envelope.json"),
    # Schema-only fixture: its signature and event digests are placeholders.
    # Cryptographic verification is exercised by the native Rust tests.
    "receipt": ("attempt-receipt.v1.schema.json", "attempt-receipt.schema-fixture.json"),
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
    required_families = {"routine", "fault", "transfer"}
    if not required_families.issubset(families):
        raise ValueError(f"scenario coverage missing: {sorted(required_families - families)}")

    claim_list = [item["id"] for item in contract["competencyClaims"]]
    claim_ids = set(claim_list)
    if len(claim_ids) != len(claim_list):
        raise ValueError("competency claim identifiers must be unique")
    scenario_ids = [item["id"] for item in contract["scenarioFamilies"]]
    if len(set(scenario_ids)) != len(scenario_ids):
        raise ValueError("scenario family identifiers must be unique")
    rubric = {item["id"]: item for item in contract["rubricCriteria"]}
    if len(rubric) != len(contract["rubricCriteria"]):
        raise ValueError("rubric criterion identifiers must be unique")
    if not rubric:
        raise ValueError("at least one rubric criterion is required")

    required_by_competency = {item["competencyId"] for item in contract["rubricCriteria"] if item["requiredForClaim"]}
    if not claim_ids.issubset(required_by_competency):
        raise ValueError("every competency claim needs at least one required rubric criterion")

    for claim in contract["competencyClaims"]:
        conditions = claim["performanceConditions"]
        if (
            not conditions
            or len(conditions) != len(set(conditions))
            or any(not isinstance(condition, str) or not condition.strip() for condition in conditions)
        ):
            raise ValueError("competency performance conditions must be unique and non-empty")

    for criterion in contract["rubricCriteria"]:
        if criterion["competencyId"] not in claim_ids:
            raise ValueError(f"rubric criterion {criterion['id']} references an unknown competency")
        if criterion["critical"] and not criterion["requiredForClaim"]:
            raise ValueError("critical criteria must be required for the capability claim")
        levels = [anchor["level"] for anchor in criterion["performanceAnchors"]]
        if set(levels) != {"not_observed", "below_standard", "meets_standard", "exceeds_standard"}:
            raise ValueError(f"criterion {criterion['id']} requires all four anchored performance levels")

    covered_criteria = {
        criterion_id
        for family in contract["scenarioFamilies"]
        for criterion_id in family["assessedCriterionIds"]
    }
    if covered_criteria != set(rubric):
        raise ValueError("scenario families must cover exactly the defined rubric criteria")
    for scenario in contract["scenarioFamilies"]:
        unknown_criteria = set(scenario["assessedCriterionIds"]) - set(rubric)
        if unknown_criteria:
            raise ValueError(f"scenario references unknown rubric criteria: {sorted(unknown_criteria)}")

    permissions = contract["aiPolicy"]["permissions"]
    tools = [item["tool"] for item in permissions]
    if len(tools) != len(set(tools)):
        raise ValueError("duplicate tool permission entries are ambiguous")
    if "assistive_technology" not in tools:
        raise ValueError("assistive technology must have an explicit permission")
    assistive = next(item for item in permissions if item["tool"] == "assistive_technology")
    if assistive["permission"] == "prohibited":
        raise ValueError("assistive technology cannot be generically prohibited")

    for item in permissions:
        if item["permission"] == "prohibited" and not item.get("relatedCompetencyIds"):
            raise ValueError(f"prohibited tool {item['tool']} must identify the competency it would replace")
        unknown = set(item.get("relatedCompetencyIds", [])) - claim_ids
        if unknown:
            raise ValueError(f"tool permission references unknown competencies: {sorted(unknown)}")

    if not contract["decisionRule"]["criticalGatesNonCompensatory"]:
        raise ValueError("critical gates must be non-compensatory")



def validate_mapping_semantics(contract: dict[str, Any]) -> None:
    for competency in contract["competencyClaims"]:
        seen: set[tuple[str, str, str]] = set()
        for mapping in competency.get("externalMappings", []):
            key = (mapping["framework"], mapping["version"], mapping["concept"])
            if key in seen:
                raise ValueError("duplicate external taxonomy mapping")
            seen.add(key)
            if mapping["mappingMethod"] == "human_reviewed":
                if mapping["reviewStatus"] != "reviewed" or not mapping.get("reviewerReference"):
                    raise ValueError("human-reviewed mapping requires reviewer reference and reviewed status")
            if mapping["reviewStatus"] == "reviewed" and not mapping.get("reviewerReference"):
                raise ValueError("reviewed taxonomy mapping requires reviewer reference")


def validate_manifest_semantics(manifest: dict[str, Any], contract: dict[str, Any]) -> None:
    environment = manifest["environment"]
    for field in (
        "environmentId",
        "runtimeProfile",
        "blueprintId",
        "blueprintVersion",
        "taskVersion",
        "toolPolicyVersion",
    ):
        if not isinstance(environment[field], str) or not environment[field].strip():
            raise ValueError(f"environment provenance field {field} must be non-empty")
    for field in ("environmentDigest", "blueprintDigest"):
        value = environment[field]
        if (
            not isinstance(value, str)
            or len(value) != 71
            or not value.startswith("sha256:")
            or any(character not in "0123456789abcdef" for character in value[7:])
        ):
            raise ValueError(f"environment provenance field {field} must be a lowercase SHA-256 reference")

    rubric = {item["id"]: item for item in contract["rubricCriteria"]}
    identity_rank = {"none": 0, "account_bound": 1, "identity_checked": 2, "supervised_identity_checked": 3}
    required_identity = contract["identityAssurance"]["method"]
    actual_identity = manifest["identityAssurance"]["method"]
    if identity_rank[actual_identity] < identity_rank[required_identity]:
        raise ValueError("actual identity assurance is weaker than the assessment contract")
    if manifest["executionControl"]["mode"] != contract["executionControl"]["mode"]:
        raise ValueError("actual execution mode differs from the assessment contract")
    artifact_ids = {item["id"] for item in manifest["artifacts"]}
    if len(artifact_ids) != len(manifest["artifacts"]):
        raise ValueError("artifact identifiers must be unique")

    results = {item["criterionId"]: item for item in manifest["criterionResults"]}
    if len(results) != len(manifest["criterionResults"]):
        raise ValueError("each rubric criterion must have at most one final result")
    if set(results) != set(rubric):
        raise ValueError("manifest must report every rubric criterion exactly once")

    for criterion_id, result in results.items():
        criterion = rubric[criterion_id]
        if result["competencyId"] != criterion["competencyId"]:
            raise ValueError(f"criterion {criterion_id} is bound to the wrong competency")
        if result["critical"] != criterion["critical"]:
            raise ValueError(f"criterion {criterion_id} criticality differs from the contract")
        missing = set(result["evidenceArtifactIds"]) - artifact_ids
        if missing:
            raise ValueError(f"criterion references missing artifacts: {sorted(missing)}")
        if not result["evidenceArtifactIds"]:
            raise ValueError("each criterion result requires evidence")
        if result["critical"] and not result["criticalGatePassed"]:
            if manifest["decision"]["issuedAsCapabilityClaim"] or manifest["decision"]["outcome"] == "demonstrated":
                raise ValueError("failed critical gate cannot produce a demonstrated capability outcome")

    family_by_id = {item["id"]: item for item in contract["scenarioFamilies"]}
    observed_ids = set(manifest["observedScenarioFamilyIds"])
    if not observed_ids.issubset(family_by_id):
        raise ValueError("manifest references a scenario family not defined by the contract")
    observed_families = {family_by_id[item]["family"] for item in observed_ids}
    if not {"routine", "fault", "transfer"}.issubset(observed_families):
        raise ValueError("manifest lacks observed routine, fault and transfer scenario families")
    observed_criteria = {
        criterion_id
        for family_id in observed_ids
        for criterion_id in family_by_id[family_id]["assessedCriterionIds"]
    }
    required_criteria = {criterion_id for criterion_id, item in rubric.items() if item["requiredForClaim"]}
    if not required_criteria.issubset(observed_criteria):
        raise ValueError("observed scenario families do not cover all required claim criteria")

    actual_kinds = {item["kind"] for item in manifest["artifacts"]}
    if not set(manifest["evidenceKindsObserved"]).issubset(actual_kinds):
        raise ValueError("evidenceKindsObserved includes a kind absent from the artifact list")
    if len(manifest["evidenceKindsObserved"]) < 2:
        raise ValueError("evidence triangulation requires at least two distinct evidence kinds")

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
        independence_rank = {"same_instructor_with_review": 0, "independent_assessor": 1, "independent_two_stage": 2}
        if independence_rank[assessor["independence"]] < independence_rank[contract["assessorRequirements"]["independence"]]:
            raise ValueError("actual assessor independence is weaker than the assessment contract")
        if assessor["role"] not in {"independent_assessor", "external_assessor", "two_stage_panel"}:
            raise ValueError("capability claim requires an independent assessor role")
        if not assessor.get("schemeAuthorityReference"):
            raise ValueError("capability claim requires a scheme-authority reference")
        for criterion_id, criterion in rubric.items():
            if criterion["requiredForClaim"]:
                result = results[criterion_id]
                if result["outcome"] != "demonstrated":
                    raise ValueError(f"required criterion {criterion_id} was not demonstrated")
                level_rank = {"not_observed": 0, "below_standard": 1, "meets_standard": 2, "exceeds_standard": 3}
                if level_rank[result["performanceLevel"]] < level_rank[criterion["minimumPerformanceLevel"]]:
                    raise ValueError(f"required criterion {criterion_id} is below its minimum performance level")


def validate_challenge_semantics(challenge: dict[str, Any]) -> None:
    from datetime import datetime

    authorization = challenge["holderAuthorization"]
    requested_at = datetime.fromisoformat(authorization["requestedAt"].replace("Z", "+00:00"))
    expires_at = datetime.fromisoformat(challenge["limits"]["expiresAt"].replace("Z", "+00:00"))
    if expires_at <= requested_at:
        raise ValueError("challenge expiry must be later than request time")

    if authorization["status"] == "approved":
        if not authorization.get("authorizationArtifactId") or not authorization.get("authorizedAt"):
            raise ValueError("approved challenge requires timestamped holder authorization")
        authorized_at = datetime.fromisoformat(authorization["authorizedAt"].replace("Z", "+00:00"))
        if authorized_at < requested_at or authorized_at >= expires_at:
            raise ValueError("holder authorization timestamp is outside the request validity window")
    elif authorization["status"] == "declined":
        if not authorization.get("declinedAt") or not authorization.get("declineReason"):
            raise ValueError("declined challenge requires timestamp and reason")
    elif authorization["status"] == "withdrawn":
        if not authorization.get("withdrawnAt"):
            raise ValueError("withdrawn challenge requires a withdrawal timestamp")

    if not challenge["safeguards"]["noAutomaticRevocation"]:
        raise ValueError("challenge failure must not automatically revoke the original credential")
    if not challenge["safeguards"]["failureIsSeparateResult"]:
        raise ValueError("challenge result must remain separate from original credential")
    if challenge["disclosure"]["rawEvidenceIncluded"]:
        raise ValueError("challenge response must not expose raw evidence by default")



def validate_envelope_semantics(
    envelope: dict[str, Any],
    contract: dict[str, Any],
    manifest: dict[str, Any],
) -> None:
    """Check that a draft envelope is a faithful, non-issuable summary of its sources."""
    if envelope["subjectPseudonym"] != manifest["subjectPseudonym"]:
        raise ValueError("envelope subject does not match evidence manifest")

    contract_ref = envelope["assessmentContract"]
    if contract_ref["assessmentId"] != contract["assessmentId"]:
        raise ValueError("envelope references a different assessment contract")
    if contract_ref["schemaVersion"] != contract["schemaVersion"]:
        raise ValueError("envelope contract version differs from the source contract")
    if contract_ref["digest"] != manifest["assessmentContractDigest"]:
        raise ValueError("envelope contract digest differs from the evidence manifest")

    evidence_ref = envelope["evidenceManifest"]
    if evidence_ref["manifestId"] != manifest["manifestId"]:
        raise ValueError("envelope references a different evidence manifest")
    if evidence_ref["attemptId"] != manifest["attemptId"]:
        raise ValueError("envelope references a different assessment attempt")
    if evidence_ref["digest"] != manifest["integrity"]["manifestDigest"]:
        raise ValueError("envelope evidence digest differs from the manifest")

    claims = envelope["claims"]
    claim_ids = [item["competencyId"] for item in claims]
    if len(claim_ids) != len(set(claim_ids)):
        raise ValueError("envelope competency claims must be unique")

    contract_claim_by_id = {item["id"]: item for item in contract["competencyClaims"]}
    contract_claim_ids = set(contract_claim_by_id)
    rubric = {item["id"]: item for item in contract["rubricCriteria"]}
    results = {item["criterionId"]: item for item in manifest["criterionResults"]}
    artifact_ids = {item["id"] for item in manifest["artifacts"]}

    if not set(claim_ids).issubset(contract_claim_ids):
        raise ValueError("envelope contains a competency not defined by the contract")

    level_rank = {
        "not_observed": 0,
        "below_standard": 1,
        "meets_standard": 2,
        "exceeds_standard": 3,
    }
    for claim in claims:
        competency_id = claim["competencyId"]
        source_claim = contract_claim_by_id[competency_id]
        if claim["scope"]["environmentBinding"] != manifest["environment"]:
            raise ValueError("envelope claim environment binding differs from the evidence manifest")
        performance_conditions = claim["scope"]["performanceConditions"]
        source_conditions = source_claim["performanceConditions"]
        if (
            len(performance_conditions) != len(set(performance_conditions))
            or not performance_conditions
            or set(performance_conditions) != set(source_conditions)
            or any(not condition.strip() for condition in performance_conditions)
        ):
            raise ValueError("envelope performance conditions differ from the assessment contract")

        source_mappings = source_claim.get("externalMappings", [])
        def mapping_key(mapping: dict[str, Any]) -> tuple[str, str, str, str, str, str | None]:
            return (
                mapping["framework"],
                mapping["version"],
                mapping["concept"],
                mapping["mappingMethod"],
                mapping["reviewStatus"],
                mapping.get("reviewerReference"),
            )

        source_mapping_keys = {mapping_key(mapping) for mapping in source_mappings}
        envelope_mapping_list = claim.get("externalMappings", [])
        envelope_mapping_keys = [mapping_key(mapping) for mapping in envelope_mapping_list]
        if len(envelope_mapping_keys) != len(set(envelope_mapping_keys)):
            raise ValueError("envelope contains duplicate taxonomy mappings")
        if set(envelope_mapping_keys) != source_mapping_keys:
            raise ValueError("envelope must preserve all taxonomy mappings and review provenance")

        required_criteria = {
            criterion_id
            for criterion_id, criterion in rubric.items()
            if criterion["competencyId"] == competency_id and criterion["requiredForClaim"]
        }
        claimed_criteria = set(claim["criterionIds"])
        if claimed_criteria != required_criteria:
            raise ValueError(
                f"envelope claim {competency_id} must bind all and only its required criteria"
            )
        if claim["scope"]["aiMode"] != contract["aiPolicy"]["mode"]:
            raise ValueError("envelope AI mode differs from the assessment contract")

        expected_artifacts: set[str] = set()
        for criterion_id in claimed_criteria:
            if criterion_id not in results:
                raise ValueError(f"claimed criterion {criterion_id} has no result")
            result = results[criterion_id]
            criterion = rubric[criterion_id]
            if result["competencyId"] != competency_id:
                raise ValueError(f"criterion {criterion_id} is bound to a different competency")
            if result["outcome"] != "demonstrated":
                raise ValueError(f"claimed criterion {criterion_id} was not demonstrated")
            if level_rank[result["performanceLevel"]] < level_rank[criterion["minimumPerformanceLevel"]]:
                raise ValueError(f"claimed criterion {criterion_id} is below its minimum performance level")
            if criterion["critical"] and not result["criticalGatePassed"]:
                raise ValueError(f"claimed critical criterion {criterion_id} did not pass its gate")
            if not set(result["evidenceArtifactIds"]).issubset(artifact_ids):
                raise ValueError(f"claimed criterion {criterion_id} references missing evidence")
            expected_artifacts.update(result["evidenceArtifactIds"])

        if set(claim["evidenceArtifactIds"]) != expected_artifacts:
            raise ValueError(f"claim {competency_id} evidence references do not match its criteria")
        if not claim["assumptions"] or not claim["defeaters"]:
            raise ValueError(f"claim {competency_id} must state assumptions and defeaters")

    vector = envelope["assuranceVector"]
    identity = manifest["identityAssurance"]
    if vector["identity"]["method"] != identity["method"] or vector["identity"]["limitations"] != identity["limitations"]:
        raise ValueError("envelope identity assurance differs from the evidence manifest")
    execution = manifest["executionControl"]
    if vector["execution"]["mode"] != execution["mode"] or vector["execution"]["limitations"] != execution["limitations"]:
        raise ValueError("envelope execution assurance differs from the evidence manifest")

    assessor = manifest["assessor"]
    vector_assessor = vector["assessor"]
    if vector_assessor["assessorId"] != assessor["assessorId"]:
        raise ValueError("envelope assessor identity differs from the evidence manifest")
    if vector_assessor["role"] != assessor["role"] or vector_assessor["independence"] != assessor["independence"]:
        raise ValueError("envelope assessor role or independence differs from the evidence manifest")
    if vector_assessor["schemeAuthorityReference"] != assessor.get("schemeAuthorityReference"):
        raise ValueError("envelope assessor authority reference differs from the evidence manifest")
    if vector_assessor["authorityStatus"] != "unverified":
        raise ValueError("draft envelope cannot assert verified assessor authority")

    evidence_vector = vector["evidence"]
    if set(evidence_vector["observedScenarioFamilyIds"]) != set(manifest["observedScenarioFamilyIds"]):
        raise ValueError("envelope scenario coverage differs from the evidence manifest")
    if set(evidence_vector["evidenceKindsObserved"]) != set(manifest["evidenceKindsObserved"]):
        raise ValueError("envelope evidence kinds differ from the evidence manifest")
    if set(evidence_vector["criterionIds"]) != set(results):
        raise ValueError("envelope criterion inventory differs from the evidence manifest")

    if envelope["issuerAuthority"]["authorityStatus"] != "unverified":
        raise ValueError("draft envelope cannot assert verified issuer authority")
    if envelope["issuance"]["state"] != "not_issued":
        raise ValueError("draft envelope must remain non-issuable")

    from datetime import datetime
    assessed_at = datetime.fromisoformat(envelope["validity"]["assessedAt"].replace("Z", "+00:00"))
    valid_from = datetime.fromisoformat(envelope["validity"]["validFrom"].replace("Z", "+00:00"))
    valid_until = datetime.fromisoformat(envelope["validity"]["validUntil"].replace("Z", "+00:00"))
    if valid_from < assessed_at:
        raise ValueError("envelope validity cannot begin before its assessment")
    if valid_until <= valid_from:
        raise ValueError("envelope validity end must be later than validity start")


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
    validate_mapping_semantics(docs["contract"])
    validate_manifest_semantics(docs["manifest"], docs["contract"])
    validate_challenge_semantics(docs["challenge"])
    validate_envelope_semantics(docs["envelope"], docs["contract"], docs["manifest"])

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

    bad_contract = copy.deepcopy(docs["contract"])
    bad_contract["scenarioFamilies"][0]["assessedCriterionIds"] = []
    expect_rejected("scenario family omits criterion coverage", lambda: validate_contract_semantics(bad_contract))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["decision"]["issuedAsCapabilityClaim"] = True
    bad_manifest["criterionResults"][3]["criticalGatePassed"] = False
    expect_rejected("critical gate bypass", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["decision"]["issuedAsCapabilityClaim"] = True
    bad_manifest["assessor"]["independence"] = "same_instructor_with_review"
    expect_rejected("non-independent capability assessor", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["decision"]["issuedAsCapabilityClaim"] = True
    bad_manifest["criterionResults"][0]["evidenceArtifactIds"] = ["missing-artifact"]
    expect_rejected("unresolved evidence reference", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["criterionResults"][0]["competencyId"] = "wrong-competency"
    expect_rejected("rubric criterion bound to wrong competency", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_contract = copy.deepcopy(docs["contract"])
    bad_contract["scenarioFamilies"][0]["assessedCriterionIds"].remove("criterion.service-verify")
    bad_contract["scenarioFamilies"].append({
        "id": "linux-fault-extra-01",
        "family": "fault",
        "blueprintVersion": "1.0.0",
        "difficultyBand": "advanced",
        "assessedCriterionIds": ["criterion.service-verify"],
    })
    expect_rejected(
        "observed scenario set omits a required rubric criterion",
        lambda: validate_manifest_semantics(docs["manifest"], bad_contract),
    )

    bad_contract = copy.deepcopy(docs["contract"])
    bad_contract["assessorRequirements"]["independence"] = "independent_two_stage"
    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["decision"]["issuedAsCapabilityClaim"] = True
    expect_rejected(
        "assessor does not meet contract independence threshold",
        lambda: validate_manifest_semantics(bad_manifest, bad_contract),
    )

    bad_contract = copy.deepcopy(docs["contract"])
    bad_contract["competencyClaims"][0]["performanceConditions"].append(
        bad_contract["competencyClaims"][0]["performanceConditions"][0]
    )
    expect_rejected(
        "duplicate competency performance condition",
        lambda: validate_contract_semantics(bad_contract),
    )

    bad_contract = copy.deepcopy(docs["contract"])
    bad_contract["competencyClaims"].append(copy.deepcopy(bad_contract["competencyClaims"][0]))
    expect_rejected("duplicate competency claim identifier", lambda: validate_contract_semantics(bad_contract))

    bad_contract = copy.deepcopy(docs["contract"])
    bad_contract["scenarioFamilies"][1]["id"] = bad_contract["scenarioFamilies"][0]["id"]
    expect_rejected("duplicate scenario family identifier", lambda: validate_contract_semantics(bad_contract))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["identityAssurance"]["method"] = "account_bound"
    expect_rejected("identity assurance weaker than contract", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["executionControl"]["mode"] = "take_home"
    expect_rejected("execution mode differs from contract", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["decision"]["issuedAsCapabilityClaim"] = True
    bad_manifest["criterionResults"][0]["performanceLevel"] = "below_standard"
    expect_rejected("required criterion below minimum performance", lambda: validate_manifest_semantics(bad_manifest, docs["contract"]))

    bad_challenge = copy.deepcopy(docs["challenge"])
    bad_challenge["safeguards"]["noAutomaticRevocation"] = False
    expect_rejected("automatic revocation on challenge failure", lambda: validate_challenge_semantics(bad_challenge))

    bad_challenge = copy.deepcopy(docs["challenge"])
    bad_challenge["disclosure"]["rawEvidenceIncluded"] = True
    expect_rejected("raw evidence disclosure", lambda: validate_challenge_semantics(bad_challenge))


    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["assessmentContract"]["assessmentId"] = "different-assessment"
    expect_rejected(
        "envelope contract reference mismatch",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["evidenceManifest"]["attemptId"] = "different-attempt"
    expect_rejected(
        "envelope attempt reference mismatch",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["claims"][0]["competencyId"] = "unknown-competency"
    expect_rejected(
        "envelope unknown competency",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["claims"][0]["criterionIds"].remove("criterion.service-verify")
    expect_rejected(
        "envelope omits required criterion",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["criterionResults"][3]["performanceLevel"] = "below_standard"
    expect_rejected(
        "envelope claims criterion below performance standard",
        lambda: validate_envelope_semantics(docs["envelope"], docs["contract"], bad_manifest),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["assuranceVector"]["identity"]["method"] = "account_bound"
    expect_rejected(
        "envelope identity assurance mismatch",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["claims"][0]["evidenceArtifactIds"] = ["missing-artifact"]
    expect_rejected(
        "envelope claim evidence does not match criterion evidence",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["claims"][0]["defeaters"] = []
    expect_rejected(
        "envelope claim omits defeater conditions",
        lambda: validate_schema(bad_envelope, schemas["envelope"], "envelope"),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["issuance"]["state"] = "issued"
    expect_rejected(
        "draft envelope cannot be marked issued",
        lambda: validate_schema(bad_envelope, schemas["envelope"], "envelope"),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["privacy"]["publicRawEvidence"] = True
    expect_rejected(
        "envelope raw evidence disclosure",
        lambda: validate_schema(bad_envelope, schemas["envelope"], "envelope"),
    )


    bad_challenge = copy.deepcopy(docs["challenge"])
    bad_challenge["holderAuthorization"]["requestedAt"] = "2026-12-16T10:30:00Z"
    expect_rejected("challenge expiry before request time", lambda: validate_challenge_semantics(bad_challenge))

    pending_challenge = copy.deepcopy(docs["challenge"])
    pending_challenge["holderAuthorization"] = {"status": "pending", "requestedAt": "2026-12-16T09:55:00Z"}
    validate_schema(pending_challenge, schemas["challenge"], "challenge")
    validate_challenge_semantics(pending_challenge)

    bad_challenge = copy.deepcopy(docs["challenge"])
    bad_challenge["holderAuthorization"] = {"status": "declined", "requestedAt": "2026-12-16T09:55:00Z"}
    expect_rejected("declined challenge missing decision evidence", lambda: validate_schema(bad_challenge, schemas["challenge"], "challenge"))

    bad_contract = copy.deepcopy(docs["contract"])
    bad_contract["competencyClaims"][0]["externalMappings"] = [{
        "framework": "ESCO", "version": "1.2.1", "concept": "synthetic-example",
        "mappingMethod": "human_reviewed", "reviewStatus": "unreviewed"
    }]
    expect_rejected("human-reviewed taxonomy mapping missing review evidence", lambda: validate_schema(bad_contract, schemas["contract"], "contract"))

    bad_contract = copy.deepcopy(docs["contract"])
    bad_contract["competencyClaims"][0]["externalMappings"] = [{
        "framework": "ESCO", "version": "1.2.1", "concept": "synthetic-example",
        "mappingMethod": "machine_suggested", "reviewStatus": "reviewed"
    }]
    expect_rejected("reviewed taxonomy mapping missing reviewer reference", lambda: validate_schema(bad_contract, schemas["contract"], "contract"))

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["environment"]["toolPolicyVersion"] = " "
    expect_rejected(
        "empty environment tool policy version",
        lambda: validate_manifest_semantics(bad_manifest, docs["contract"]),
    )

    bad_manifest = copy.deepcopy(docs["manifest"])
    bad_manifest["environment"]["environmentDigest"] = "sha256:NOT-A-DIGEST"
    expect_rejected(
        "malformed environment digest",
        lambda: validate_schema(bad_manifest, schemas["manifest"], "manifest"),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["claims"][0]["scope"]["environmentBinding"]["runtimeProfile"] = "other-runtime"
    expect_rejected(
        "envelope claim environment binding mismatch",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["claims"][0]["scope"]["performanceConditions"].pop()
    expect_rejected(
        "envelope claim omits performance condition",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["claims"][0]["externalMappings"] = []
    expect_rejected(
        "envelope omits source taxonomy mapping",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["claims"][0]["externalMappings"][0]["reviewerReference"] = "unrelated-reviewer"
    expect_rejected(
        "envelope changes taxonomy reviewer provenance",
        lambda: validate_envelope_semantics(bad_envelope, docs["contract"], docs["manifest"]),
    )

    bad_envelope = copy.deepcopy(docs["envelope"])
    bad_envelope["assuranceVector"]["assessor"]["authorityStatus"] = "verified"
    expect_rejected(
        "draft envelope cannot assert verified assessor authority",
        lambda: validate_schema(bad_envelope, schemas["envelope"], "envelope"),
    )

    print("PASS: all 5 JSON Schemas are valid Draft 2020-12 schemas")
    print("PASS: all 4 semantic fixtures and 1 schema-only receipt fixture pass JSON Schema validation")
    print("PASS: 38 negative controls rejected")
    print("NOTE: receipt fixture signature/event digests are placeholders; native Rust tests perform receipt digest and Ed25519 verification")
    print("NOTE: validates structure and local invariants only; not issuer authority, assessor accreditation, assessment validity, Holochain behavior or production security")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
