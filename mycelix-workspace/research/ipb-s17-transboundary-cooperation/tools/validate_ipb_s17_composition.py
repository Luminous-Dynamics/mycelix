#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Validate the pinned IPB-S17 E0 composition plan; do not execute mechanisms."""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parents[1]
MANIFEST_PATH = ROOT / "fixtures" / "ipb-s17-composition-manifest-v0.1.json"
SCHEMA_PATH = ROOT / "schema" / "ipb-s17-composition-manifest-v0.1.schema.json"
OWNER_RECEIPT_SCHEMA_PATH = ROOT / "schema" / "ipb-s17-owner-receipt-v0.1.schema.json"
RUN_REPORT_SCHEMA_PATH = ROOT / "schema" / "ipb-s17-run-report-v0.1.schema.json"
RUN_REPORT_FIXTURE_PATH = ROOT / "fixtures" / "ipb-s17-e0-run-report-v0.1.json"

EXPECTED_ROLES = {
    "scenario_fixture",
    "casebook",
    "scenario_schema",
    "protocol",
}
EXPECTED_PATHS = {
    "scenario_fixture": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/fixtures/ipb-s17-synthetic-basin-v0.1.json",
    "casebook": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/fixtures/IPB_S17_CASEBOOK_001.csv",
    "scenario_schema": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/schema/ipb-s17-scenario-v0.1.schema.json",
    "protocol": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/IPB_S17_PROTOCOL_001.md",
}
EXPECTED_BASELINES = (
    "B0_LOCAL_NONCOOPERATION",
    "B1_STATIC_QUOTA",
    "B2_CLASSICAL_ALLOCATION",
    "B3_ONE_SHOT_BARGAINING",
    "B3A_STOCHASTIC_DYNAMIC_RUBINSTEIN",
    "B4_REPEATED_GAME",
    "B5_CENTRALIZED_PERFECT_INFO_UPPER_BOUND",
    "B6_ADAPTIVE_POLYCENTRIC_COMPACT",
)
EXPECTED_DEPENDENCIES = {
    "finite_game",
    "mechanism_properties",
    "interaction_mechanisms",
    "physical_basin_model",
    "authority_legal_evidence",
}
EXPECTED_INTERVENTIONS = (
    "M0_NO_MECHANISM_CONTROL",
    "M1_REPETITION",
    "M2_REPUTATION",
    "M3_VOLUNTARY_MEDIATION",
    "M4_OUTCOME_CONTRACTING",
)
EXPECTED_DEPENDENCY_STATUS = {
    "finite_game": "QUALIFIED_DRAFT_SCOPE_LIMITED",
    "mechanism_properties": "SPECIFICATION_ONLY_NO_EXECUTED_RECEIPT",
    "interaction_mechanisms": "SPECIFICATION_ONLY_NO_EXECUTED_RECEIPT",
    "physical_basin_model": "PROTOCOL_ONLY_NO_MODEL_RUN_RECEIPT",
    "authority_legal_evidence": "REFERENCE_ONLY_APPLICABILITY_NOT_ASSESSED",
}
EXPECTED_DEPENDENCY_OWNER = {
    "finite_game": "mycelix",
    "mechanism_properties": "mycelix",
    "interaction_mechanisms": "symtropy",
    "physical_basin_model": "symtropy",
    "authority_legal_evidence": "mycelix",
}
EXPECTED_REPORT_ARMS = (
    "B0_LOCAL_NONCOOPERATION",
    "B1_STATIC_QUOTA",
    "B2_CLASSICAL_ALLOCATION",
    "B3_ONE_SHOT_BARGAINING",
    "B3A_STOCHASTIC_DYNAMIC_RUBINSTEIN",
    "B4_REPEATED_GAME",
    "B5_CENTRALIZED_PERFECT_INFO_UPPER_BOUND",
    "B6_ADAPTIVE_POLYCENTRIC_COMPACT",
    "M0_NO_MECHANISM_CONTROL",
    "M1_REPETITION",
    "M2_REPUTATION",
    "M3_VOLUNTARY_MEDIATION",
    "M4_OUTCOME_CONTRACTING",
)
EXPECTED_RESULT_CONTRACT = {
    "run_report_schema_path": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/schema/ipb-s17-run-report-v0.1.schema.json",
    "run_report_schema_commit_sha": "b3fc315d7831c5cdca7e8e1881f7de8a05fad939",
    "run_report_schema_git_blob_sha": "64095d66f129f7bd104e072ecfc8d58be4154bdd",
    "not_run_report_fixture_path": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/fixtures/ipb-s17-e0-run-report-v0.1.json",
    "not_run_report_fixture_commit_sha": "733f15803ad88faf63ac9fa0efdece85d591626f",
    "not_run_report_fixture_git_blob_sha": "fc849f8de12c0bfa0916d72e0c9cfe3caf6a70dd",
}
EXPECTED_EXTERNAL_TRACE_REFERENCE = {
    "repository": "Luminous-Dynamics/mycelix",
    "owner_issue": 6978,
    "owner_pr": 6979,
    "owner_branch": "research/extrel-compose-001",
    "owner_commit_sha": "f6b8c22e0832642530b37ec93400184708f3b5d4",
    "trace_path": "mycelix-workspace/research/extrel-compose-001/EXTREL_COMPOSITION_TRACE_001.json",
    "trace_git_blob_sha": "43b467b7c254eb110e06c4a6029bd65902b82b42",
    "trace_schema_path": "mycelix-workspace/research/extrel-compose-001/EXTREL_COMPOSITION_TRACE_001.schema.json",
    "trace_schema_git_blob_sha": "cfb23c2aeb9511e13cae2ae9ad2a0aeac6e2c7ec",
    "profile_path": "mycelix-workspace/research/extrel-compose-001/EXTREL_COMPOSITION_PROFILE_001.md",
    "profile_git_blob_sha": "65ba48d1c0f2399ee0eb36f1f0aa642e11679331",
    "benchmark_path": "mycelix-workspace/research/extrel-compose-001/TRACE_COMPOSITION_BENCHMARK_001.md",
    "benchmark_git_blob_sha": "b9c7fb16e8e8dc24dbca4f9b3110e75c6e44bf05",
    "owner_validation_run_id": 50110719514,
    "owner_validation_conclusion": "success",
    "owner_validation_test_count": 87,
    "owner_stream_count": 10,
    "event_count": 18,
    "scope": "PARTIAL_ORDER_TRACE_STRUCTURE_ONLY",
    "integration_status": "NOT_CONSUMED",
    "claim_ceiling": "NO_LEGAL_APPLICABILITY_NO_AUTHORITY_NO_FIELD_EFFECT",
}
EXPECTED_SOURCE_DEPENDENCY_REFERENCE = {
    "repository": "Luminous-Dynamics/mycelix",
    "owner_issue": 6978,
    "owner_pr": 6979,
    "owner_branch": "research/extrel-compose-001",
    "owner_commit_sha": "f6b8c22e0832642530b37ec93400184708f3b5d4",
    "schema_path": "mycelix-workspace/research/extrel-compose-001/source_dependency_schema.json",
    "schema_git_blob_sha": "33e1bb8db946530d9757546fe771753cb014d28d",
    "evaluator_path": "mycelix-workspace/research/extrel-compose-001/source_dependency_assurance.py",
    "evaluator_git_blob_sha": "94798e2ab64adaf59f53718c4f78027a47c6ef2b",
    "benchmark_path": "mycelix-workspace/research/extrel-compose-001/benchmark_source_dependency.py",
    "benchmark_git_blob_sha": "d862d74a52feca1d58c3e58f30194ac184215965",
    "fixture_path": "mycelix-workspace/research/extrel-compose-001/SOURCE_DEPENDENCY_FIXTURE_001.json",
    "fixture_git_blob_sha": "9c94f8f303c156b029206e4362a2abd18792b6d4",
    "results_path": "mycelix-workspace/research/extrel-compose-001/BLIND_DEPENDENCY_RESULTS_001.json",
    "results_git_blob_sha": "836ce7cd4ef4aa933f20a045712e947b376263e5",
    "scale_results_path": "mycelix-workspace/research/extrel-compose-001/SOURCE_DEPENDENCY_SCALE_RESULTS_001.json",
    "scale_results_git_blob_sha": "c5c1da5c53e4a3960defef9d8fa1a5c402cb9761",
    "design_path": "mycelix-workspace/research/extrel-compose-001/SOURCE_DEPENDENCY_ASSURANCE_001.md",
    "design_git_blob_sha": "3cd5cc48aa53cceb0b980917713a1cb7a674c46d",
    "validation_run_id": 50110719514,
    "validation_conclusion": "success",
    "validation_test_count": 87,
    "case_count": 804,
    "random_case_count": 800,
    "axis_check_count": 4020,
    "dependency_axes": [
        "observation_lineage",
        "measurement_process",
        "chain_of_custody",
        "analysis_process",
        "governance_influence"
    ],
    "visible_shared_detected": 802,
    "visible_shared_total": 802,
    "hidden_common_causes": 378,
    "hidden_common_causes_abstained": 378,
    "hidden_common_causes_false_cleared": 0,
    "false_declared_overlap": 48,
    "true_negative_axes": 2840,
    "hidden_common_cause_detection_rate": 0,
    "hidden_common_cause_abstention_rate": 1,
    "classification": "SYNTHETIC_ORACLE_SEPARATED_REFERENCE_NOT_INDEPENDENT_BLIND_TRIAL",
    "independence_claim": "NOT_ESTABLISHED",
    "integration_status": "NOT_CONSUMED",
    "claim_ceiling": "DECLARED_DEPENDENCY_OVERLAP_ONLY_NOT_TRUTH_NOT_INDEPENDENCE_NOT_AUTHORITY_NOT_LEGAL_STATUS_NOT_FIELD_VALIDATION"
}
EXPECTED_ALLOCATION_ORACLE_CONTRACT = {
    "scope": "ORACLE_CONTROL_SUITE_ONLY",
    "proposal_schema_path": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/schema/ipb-s17-allocation-proposal-v0.1.schema.json",
    "proposal_schema_commit_sha": "d2650d181266a0f5e635ab526e97212d65bff52d",
    "proposal_schema_git_blob_sha": "53d07e88f431b6284d23aa74e4b8d38a45996586",
    "outcome_schema_path": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/schema/ipb-s17-allocation-outcome-v0.1.schema.json",
    "outcome_schema_commit_sha": "ac17ee29d1a676b6e355d4711c49b31d1dc7b3d1",
    "outcome_schema_git_blob_sha": "f8d30d47436fb4c4bf719c34080a0d3979548d80",
    "control_suite_path": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/fixtures/ipb-s17-allocation-oracle-controls-v0.1.json",
    "control_suite_commit_sha": "afd9bcce31782120d8b3b87c7dbc021f0c5f3efc",
    "control_suite_git_blob_sha": "0ebfbeda98cb1af138b74e00cc019e60e6504d75",
    "evaluator_path": "mycelix-workspace/research/ipb-s17-transboundary-cooperation/tools/evaluate_ipb_s17_allocation.py",
    "evaluator_commit_sha": "a1bae8e406e0f2b19f68265e9243201089cd62ec",
    "evaluator_git_blob_sha": "da93812de087a7c50f6f7547791f60376dfcddad",
    "expected_control_count": 6,
    "expected_dispositions": ["PASS", "FAIL", "FAIL", "INVALID", "PASS", "INVALID"],
    "baseline_arms_executed": 0,
    "mechanism_arms_executed": 0,
}


def git_blob_sha1(data: bytes) -> str:
    """Return Git's SHA-1 object ID for a blob, not a plain-file SHA-1."""
    header = b"blob " + str(len(data)).encode("ascii") + bytes([0])
    return hashlib.sha1(header + data).hexdigest()


def validate_manifest_payload(manifest: dict, root: Path = ROOT) -> list[str]:
    errors: list[str] = []
    schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema)
    for error in sorted(validator.iter_errors(manifest), key=lambda item: str(item.path)):
        location = "/".join(str(part) for part in error.path) or "$"
        errors.append(f"schema {location}: {error.message}")
    if errors:
        return errors

    result_contract = manifest.get("result_contract", {})
    for path_field, commit_field, blob_field in (
        ("run_report_schema_path", "run_report_schema_commit_sha", "run_report_schema_git_blob_sha"),
        ("not_run_report_fixture_path", "not_run_report_fixture_commit_sha", "not_run_report_fixture_git_blob_sha"),
    ):
        relative = result_contract.get(path_field, "")
        if result_contract.get(path_field) != EXPECTED_RESULT_CONTRACT[path_field]:
            errors.append(f"{path_field}: result contract path is not canonical")
            continue
        if result_contract.get(commit_field) != EXPECTED_RESULT_CONTRACT[commit_field]:
            errors.append(f"{path_field}: result contract commit pin is not the reviewed version")
        if result_contract.get(blob_field) != EXPECTED_RESULT_CONTRACT[blob_field]:
            errors.append(f"{path_field}: result contract Git blob pin is not the reviewed version")
        candidate = (root.parent.parent.parent / relative).resolve()
        repo_root = root.parent.parent.parent.resolve()
        if not candidate.is_relative_to(repo_root):
            errors.append(f"{path_field}: result contract path escapes repository root")
            continue
        if not candidate.is_file():
            errors.append(f"{path_field}: pinned result contract file is missing")
            continue
        actual = git_blob_sha1(candidate.read_bytes())
        if actual != result_contract.get(blob_field):
            errors.append(f"{path_field}: result contract Git blob mismatch (expected {result_contract.get(blob_field)}, got {actual})")

    allocation_contract = manifest.get("allocation_oracle_contract", {})
    for path_field, commit_field, blob_field in (
        ("proposal_schema_path", "proposal_schema_commit_sha", "proposal_schema_git_blob_sha"),
        ("outcome_schema_path", "outcome_schema_commit_sha", "outcome_schema_git_blob_sha"),
        ("control_suite_path", "control_suite_commit_sha", "control_suite_git_blob_sha"),
        ("evaluator_path", "evaluator_commit_sha", "evaluator_git_blob_sha"),
    ):
        relative = allocation_contract.get(path_field, "")
        if allocation_contract.get(path_field) != EXPECTED_ALLOCATION_ORACLE_CONTRACT[path_field]:
            errors.append(f"{path_field}: allocation-oracle contract path is not canonical")
            continue
        if allocation_contract.get(commit_field) != EXPECTED_ALLOCATION_ORACLE_CONTRACT[commit_field]:
            errors.append(f"{path_field}: allocation-oracle commit pin is not the reviewed version")
        if allocation_contract.get(blob_field) != EXPECTED_ALLOCATION_ORACLE_CONTRACT[blob_field]:
            errors.append(f"{path_field}: allocation-oracle Git blob pin is not the reviewed version")
        candidate = (root.parent.parent.parent / relative).resolve()
        repo_root = root.parent.parent.parent.resolve()
        if not candidate.is_relative_to(repo_root):
            errors.append(f"{path_field}: allocation-oracle path escapes repository root")
            continue
        if not candidate.is_file():
            errors.append(f"{path_field}: pinned allocation-oracle file is missing")
            continue
        actual = git_blob_sha1(candidate.read_bytes())
        if actual != allocation_contract.get(blob_field):
            errors.append(f"{path_field}: allocation-oracle Git blob mismatch (expected {allocation_contract.get(blob_field)}, got {actual})")
    for field in ("scope", "expected_control_count", "expected_dispositions", "baseline_arms_executed", "mechanism_arms_executed"):
        if allocation_contract.get(field) != EXPECTED_ALLOCATION_ORACLE_CONTRACT[field]:
            errors.append(f"allocation-oracle {field} differs from the reviewed control-only contract")

    external_trace = manifest.get("external_trace_reference", {})
    if external_trace != EXPECTED_EXTERNAL_TRACE_REFERENCE:
        errors.append("external_trace_reference must exactly match the reviewed reference-only EXTREL owner pin and remain NOT_CONSUMED")

    source_dependency = manifest.get("source_dependency_reference", {})
    if source_dependency != EXPECTED_SOURCE_DEPENDENCY_REFERENCE:
        errors.append("source_dependency_reference must exactly match the reviewed 804-case EXTREL synthetic oracle and remain NOT_CONSUMED")
    if source_dependency.get("independence_claim") != "NOT_ESTABLISHED":
        errors.append("source-dependency reference must not claim evidentiary independence")

    snapshot = manifest.get("source_snapshot", {})
    commit_sha = snapshot.get("commit_sha")
    files = snapshot.get("source_files", [])
    roles = [item.get("role") for item in files]
    if set(roles) != EXPECTED_ROLES or len(roles) != len(EXPECTED_ROLES):
        errors.append("source_snapshot must pin exactly one fixture, casebook, schema and protocol")

    for item in files:
        role = item.get("role")
        relative = item.get("path", "")
        if role in EXPECTED_PATHS and relative != EXPECTED_PATHS[role]:
            errors.append(f"{role}: source path does not match the canonical v0.1 path")
        item_commit = item.get("commit_sha")
        if item_commit != commit_sha:
            errors.append(f"{item.get('role')}: source file commit does not match snapshot commit")
        candidate = (root.parent.parent.parent / relative).resolve()
        repo_root = (root.parent.parent.parent).resolve()
        if not candidate.is_relative_to(repo_root):
            errors.append(f"{item.get('role')}: source path escapes repository root")
            continue
        if not candidate.is_file():
            errors.append(f"{item.get('role')}: pinned source file is missing: {relative}")
            continue
        actual = git_blob_sha1(candidate.read_bytes())
        expected = item.get("git_blob_sha")
        if actual != expected:
            errors.append(
                f"{item.get('role')}: Git blob pin mismatch (expected {expected}, got {actual})"
            )

    baseline_arms = manifest.get("baseline_arms", [])
    baseline_ids = [item.get("baseline_id") for item in baseline_arms]
    if baseline_ids != list(EXPECTED_BASELINES):
        errors.append("baseline_arms must exactly match the ordered v0.1 ladder including B3A")
    for arm in baseline_arms:
        if arm.get("execution_status") != "NOT_RUN":
            errors.append(f"{arm.get('baseline_id')}: plan-only arm must remain NOT_RUN")
        if arm.get("output_receipt") is not None:
            errors.append(f"{arm.get('baseline_id')}: plan-only arm cannot claim an output receipt")

    intervention_arms = manifest.get("intervention_arms", [])
    intervention_ids = [item.get("intervention_id") for item in intervention_arms]
    if intervention_ids != list(EXPECTED_INTERVENTIONS):
        errors.append("intervention_arms must exactly match ordered M0-M4 mechanism families")
    for arm in intervention_arms:
        if arm.get("execution_status") != "NOT_RUN":
            errors.append(f"{arm.get('intervention_id')}: intervention plan must remain NOT_RUN")
        if arm.get("output_receipt") is not None:
            errors.append(f"{arm.get('intervention_id')}: plan-only intervention cannot claim an output receipt")

    dependencies = manifest.get("owner_dependencies", [])
    dependency_ids = [item.get("dependency_id") for item in dependencies]
    if set(dependency_ids) != EXPECTED_DEPENDENCIES or len(dependency_ids) != len(EXPECTED_DEPENDENCIES):
        errors.append("owner_dependencies must contain each declared owner dependency exactly once")
    for dependency in dependencies:
        dependency_id = dependency.get("dependency_id")
        if dependency.get("integration_status") != "NOT_CONSUMED":
            errors.append(f"{dependency_id}: owner receipt must not be marked consumed")
        if dependency.get("status") != EXPECTED_DEPENDENCY_STATUS.get(dependency_id):
            errors.append(f"{dependency_id}: owner qualification status exceeds or differs from the pinned evidence state")
        if dependency.get("owner") != EXPECTED_DEPENDENCY_OWNER.get(dependency_id):
            errors.append(f"{dependency_id}: dependency owner does not match the owner map")

    finite_game = next(
        (item for item in dependencies if item.get("dependency_id") == "finite_game"),
        None,
    )
    if finite_game is not None:
        scope = finite_game.get("qualification_scope", "")
        if (
            "does not implement Rubinstein bargaining" not in scope
            or "does not implement repeated-game equilibria" not in scope
        ):
            errors.append("finite-game dependency scope must preserve the one-shot/non-Rubinstein claim ceiling")

    execution = manifest.get("execution", {})
    if execution.get("execution_status") != "NOT_RUN":
        errors.append("plan-only manifest must not claim execution")
    if execution.get("owner_receipts_consumed") != 0:
        errors.append("plan-only manifest must report zero consumed owner receipts")
    if execution.get("result_receipt") is not None:
        errors.append("plan-only manifest cannot contain a result receipt")

    ceiling = manifest.get("claim_ceiling", {})
    if ceiling.get("external_effects") is not False:
        errors.append("external effects must remain prohibited")
    if ceiling.get("field_deployment") is not False:
        errors.append("field deployment must remain unauthorized")
    return errors



def validate_owner_receipt_payload(receipt: dict) -> list[str]:
    """Validate one owner-native receipt without upgrading its claim ceiling."""
    schema = json.loads(OWNER_RECEIPT_SCHEMA_PATH.read_text(encoding="utf-8"))
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema)
    return [
        error.message
        for error in sorted(validator.iter_errors(receipt), key=lambda item: str(item.path))
    ]


def validate_run_report_payload(report: dict) -> list[str]:
    """Validate report shape and forbid metric-zero substitution for NOT_RUN."""
    schema = json.loads(RUN_REPORT_SCHEMA_PATH.read_text(encoding="utf-8"))
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema)
    errors = []
    for error in sorted(validator.iter_errors(report), key=lambda item: str(item.path)):
        location = "/".join(str(part) for part in error.path) or "$"
        errors.append(f"schema {location}: {error.message}")
    if errors:
        return errors

    arms = report.get("arms", [])
    ids = [arm.get("arm_id") for arm in arms]
    if ids != list(EXPECTED_REPORT_ARMS):
        errors.append("run report must contain the exact ordered 13 baseline/intervention arms")
    for arm in arms:
        expected_kind = "BASELINE" if arm.get("arm_id", "").startswith("B") else "INTERVENTION"
        if arm.get("arm_kind") != expected_kind:
            errors.append(f"{arm.get('arm_id')}: arm_kind does not match arm identity")
        if arm.get("run_status") == "NOT_RUN" and (
            arm.get("metrics") is not None
            or arm.get("disposition") != "NOT_RUN"
            or arm.get("comparability") != "NOT_ASSESSED"
            or not arm.get("why_not_run")
        ):
            errors.append(f"{arm.get('arm_id')}: NOT_RUN cannot carry metrics, a pass/fail disposition or assessed comparability")
        metrics = arm.get("metrics")
        if metrics is not None:
            for dimension, values in metrics.items():
                state = values.get("measurement_state")
                if state != "MEASURED":
                    for name, value in values.items():
                        if name != "measurement_state" and name != "actor_outcomes" and value is not None:
                            errors.append(f"{arm.get('arm_id')}/{dimension}/{name}: unmeasured metric must be null")
                    if dimension == "distribution" and values.get("actor_outcomes"):
                        errors.append(f"{arm.get('arm_id')}/distribution: unmeasured actor outcomes must be empty")

    if report.get("report_state") == "NOT_RUN":
        if report.get("evaluation_design", {}).get("design_status") != "NOT_RUN":
            errors.append("NOT_RUN report must keep evaluation design NOT_RUN")
        if any(arm.get("run_status") != "NOT_RUN" for arm in arms):
            errors.append("NOT_RUN report cannot contain an executed arm")
    if report.get("report_state") == "COMPLETE":
        if any(arm.get("run_status") not in {"COMPLETED", "FAILED", "TIMED_OUT"} for arm in arms):
            errors.append("COMPLETE report cannot contain partial or not-run arms")
    return errors


def validate_plan_report_consistency(manifest: dict, report: dict) -> list[str]:
    """Ensure the report describes exactly the manifest's pinned experiment plan."""
    errors = []
    source = manifest.get("source_snapshot", {})
    source_files = {item.get("role"): item for item in source.get("source_files", [])}
    report_source = report.get("source_snapshot", {})
    comparisons = (
        ("commit_sha", source.get("commit_sha")),
        ("scenario_fixture_git_blob_sha", source_files.get("scenario_fixture", {}).get("git_blob_sha")),
        ("casebook_git_blob_sha", source_files.get("casebook", {}).get("git_blob_sha")),
        ("scenario_schema_git_blob_sha", source_files.get("scenario_schema", {}).get("git_blob_sha")),
        ("protocol_git_blob_sha", source_files.get("protocol", {}).get("git_blob_sha")),
    )
    for field, expected in comparisons:
        if report_source.get(field) != expected:
            errors.append(f"run report source_snapshot/{field} does not match the composition manifest")

    expected_ids = [item.get("baseline_id") for item in manifest.get("baseline_arms", [])]
    expected_ids.extend(item.get("intervention_id") for item in manifest.get("intervention_arms", []))
    actual_ids = [item.get("arm_id") for item in report.get("arms", [])]
    if actual_ids != expected_ids:
        errors.append("run report arm IDs/order do not match the manifest baseline and intervention plan")

    if manifest.get("execution", {}).get("execution_status") == "NOT_RUN":
        if report.get("report_state") != "NOT_RUN":
            errors.append("manifest is NOT_RUN but its report fixture is not NOT_RUN")
        if report.get("evaluation_design", {}).get("design_status") != "NOT_RUN":
            errors.append("manifest is NOT_RUN but its report evaluation design is not NOT_RUN")
        if any(arm.get("run_status") != "NOT_RUN" for arm in report.get("arms", [])):
            errors.append("manifest is NOT_RUN but the report contains an executed arm")
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args()
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    errors = validate_manifest_payload(manifest)
    if not errors:
        report = json.loads(RUN_REPORT_FIXTURE_PATH.read_text(encoding="utf-8"))
        errors.extend(validate_run_report_payload(report))
        errors.extend(validate_plan_report_consistency(manifest, report))
    if errors:
        for error in errors:
            print(f"FAIL: {error}", file=sys.stderr)
        return 1
    if not args.quiet:
        print(
            "IPB_S17_PLAN_PREFLIGHT_VALID "
            f"source_pins={len(manifest['source_snapshot']['source_files'])} "
            f"baseline_arms={len(manifest['baseline_arms'])} "
            f"interventions={len(manifest['intervention_arms'])} "
            f"report_arms={len(report['arms'])} "
            f"report_state={report['report_state']} "
            f"owner_dependencies={len(manifest['owner_dependencies'])} "
            f"consumed_receipts={manifest['execution']['owner_receipts_consumed']} "
            f"execution={manifest['execution']['execution_status']}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
