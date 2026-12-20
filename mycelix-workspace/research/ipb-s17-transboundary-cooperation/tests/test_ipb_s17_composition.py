# SPDX-License-Identifier: AGPL-3.0-or-later
"""Independent plan/pin tests for the IPB-S17 composition manifest."""

import hashlib
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from validate_ipb_s17_composition import (
    MANIFEST_PATH,
    RUN_REPORT_FIXTURE_PATH,
    git_blob_sha1,
    validate_manifest_payload,
    validate_owner_receipt_payload,
    validate_plan_report_consistency,
    validate_run_report_payload,
)


class IPBS17CompositionPlanTests(unittest.TestCase):
    def sample_owner_receipt(self):
        return {
            "receipt_id": "IPB-S17-RECEIPT-TEST-0001",
            "receipt_version": "0.1.0",
            "producer": {
                "owner": "mycelix",
                "repository": "Luminous-Dynamics/mycelix",
                "component": "test-only-fixture",
            },
            "source": {
                "commit_sha": "a" * 40,
                "path": "tests/fixture.rs",
                "git_blob_sha": "b" * 40,
            },
            "qualification": {
                "status": "NOT_RUN",
                "evidence_tier": "UNCLASSIFIED",
                "scope": "Schema-shape test only; not an owner execution receipt.",
                "limitations": ["No mechanism or physical model was executed."],
                "workflow": {"status": "NOT_RUN", "run_id": None, "url": None},
            },
            "inputs": [],
            "outputs": [
                {
                    "artifact_id": "test-output",
                    "media_type": "application/json",
                    "sha256": "c" * 64,
                    "git_blob_sha": None,
                    "uri": None,
                }
            ],
            "claim_ceiling": {
                "real_world_data": False,
                "legal_applicability": "NOT_ASSESSED",
                "field_deployment": False,
                "predictive_validity": "NOT_ESTABLISHED",
                "scope_statement": "Test-only shape fixture.",
            },
            "authority_effects": {
                "external_effects": False,
                "allocations": False,
                "sanctions": False,
                "authority_grants": False,
            },
        }

    def setUp(self):
        self.manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))

    def errors(self):
        return validate_manifest_payload(self.manifest)

    def test_owner_receipt_schema_accepts_explicit_not_run_shape(self):
        self.assertEqual(validate_owner_receipt_payload(self.sample_owner_receipt()), [])

    def test_owner_receipt_schema_rejects_external_effect(self):
        receipt = self.sample_owner_receipt()
        receipt["authority_effects"]["external_effects"] = True
        self.assertTrue(validate_owner_receipt_payload(receipt))

    def test_owner_receipt_requires_sha256_output_digest(self):
        receipt = self.sample_owner_receipt()
        receipt["outputs"][0]["sha256"] = "not-a-sha256"
        self.assertTrue(validate_owner_receipt_payload(receipt))

    def load_not_run_report(self):
        return json.loads(RUN_REPORT_FIXTURE_PATH.read_text(encoding="utf-8"))

    def sample_unmeasured_metrics(self):
        return {
            "physical": {
                "measurement_state": "NOT_MEASURED",
                "water_balance_abs_residual_m3": None,
                "service_floor_breach_count": None,
                "ecological_floor_breach_count": None,
                "unmet_essential_volume_m3": None,
                "floor_shortfall_duration_steps": None,
            },
            "distribution": {
                "measurement_state": "NOT_MEASURED",
                "actor_outcomes": [],
                "minimum_actor_service_ratio": None,
                "max_actor_service_ratio_difference": None,
            },
            "mechanism": {
                "measurement_state": "NOT_MEASURED",
                "agreement_formed": None,
                "continuation_fraction": None,
                "bargaining_rounds": None,
                "mean_unilateral_regret_units": None,
                "max_unilateral_regret_units": None,
                "budget_balance_residual_units": None,
                "individual_rationality_violation_count": None,
            },
            "institutional": {
                "measurement_state": "NOT_MEASURED",
                "unauthorized_action_count": None,
                "mandate_scope_violation_count": None,
                "refusal_honored": None,
                "appeal_count": None,
                "remedy_completed_count": None,
                "median_correction_latency_steps": None,
            },
            "epistemic": {
                "measurement_state": "NOT_MEASURED",
                "false_safe_count": None,
                "false_adverse_count": None,
                "missing_evidence_abstention_count": None,
                "stale_evidence_promotion_count": None,
                "source_dependency_misclassification_count": None,
                "independent_reviewer_reconstruction_seconds": None,
            },
            "operational": {
                "measurement_state": "NOT_MEASURED",
                "elapsed_ms": None,
                "compute_budget_ms": None,
                "negotiation_cost_units": None,
                "monitoring_cost_units": None,
                "participant_disclosure_burden_bytes": None,
            },
        }

    def test_not_run_report_matches_multidimensional_contract(self):
        report = self.load_not_run_report()
        self.assertEqual(validate_run_report_payload(report), [])
        self.assertEqual(report["report_state"], "NOT_RUN")
        self.assertEqual(report["aggregate_score"], None)
        self.assertTrue(all(arm["metrics"] is None for arm in report["arms"]))

    def test_not_run_report_cannot_carry_metric_payload(self):
        report = self.load_not_run_report()
        report["arms"][0]["metrics"] = self.sample_unmeasured_metrics()
        errors = validate_run_report_payload(report)
        self.assertTrue(any("schema" in item for item in errors))

    def test_unmeasured_dimension_cannot_report_numeric_zero(self):
        report = self.load_not_run_report()
        arm = report["arms"][0]
        arm["run_status"] = "COMPLETED"
        arm["comparability"] = "COMPARABLE"
        arm["disposition"] = "PASS"
        arm["why_not_run"] = None
        arm["metrics"] = self.sample_unmeasured_metrics()
        arm["metrics"]["physical"]["water_balance_abs_residual_m3"] = 0
        report["report_state"] = "PARTIAL"
        errors = validate_run_report_payload(report)
        self.assertTrue(any("unmeasured metric must be null" in item for item in errors))

    def test_report_cannot_publish_aggregate_score(self):
        report = self.load_not_run_report()
        report["aggregate_score"] = 0.0
        self.assertTrue(validate_run_report_payload(report))

    def test_report_requires_all_thirteen_ordered_arms(self):
        report = self.load_not_run_report()
        report["arms"].pop()
        self.assertTrue(any("schema" in item or "exact ordered 13" in item for item in validate_run_report_payload(report)))

    def test_extrel_source_dependency_reference_pinned_but_not_consumed(self):
        ref = self.manifest["source_dependency_reference"]
        self.assertEqual(ref["case_count"], 804)
        self.assertEqual(ref["random_case_count"], 800)
        self.assertEqual(ref["axis_check_count"], 4020)
        self.assertEqual(ref["dependency_axes"], [
            "observation_lineage",
            "measurement_process",
            "chain_of_custody",
            "analysis_process",
            "governance_influence",
        ])
        self.assertEqual(ref["visible_shared_detected"], 802)
        self.assertEqual(ref["visible_shared_total"], 802)
        self.assertEqual(ref["hidden_common_causes"], 378)
        self.assertEqual(ref["hidden_common_causes_abstained"], 378)
        self.assertEqual(ref["hidden_common_causes_false_cleared"], 0)
        self.assertEqual(ref["independence_claim"], "NOT_ESTABLISHED")
        self.assertEqual(ref["integration_status"], "NOT_CONSUMED")

    def test_source_dependency_reference_cannot_claim_independence_or_consumption(self):
        self.manifest["source_dependency_reference"]["independence_claim"] = "PROVEN_INDEPENDENT"
        self.manifest["source_dependency_reference"]["integration_status"] = "CONSUMED"
        errors = self.errors()
        self.assertTrue(any("source_dependency_reference" in item or "independence" in item for item in errors))

    def test_extrel_trace_reference_is_pinned_but_not_consumed(self):
        ref = self.manifest["external_trace_reference"]
        self.assertEqual(ref["owner_commit_sha"], "f6b8c22e0832642530b37ec93400184708f3b5d4")
        self.assertEqual(ref["owner_stream_count"], 10)
        self.assertEqual(ref["event_count"], 18)
        self.assertEqual(ref["owner_validation_test_count"], 87)
        self.assertEqual(ref["integration_status"], "NOT_CONSUMED")
        self.assertEqual(ref["claim_ceiling"], "NO_LEGAL_APPLICABILITY_NO_AUTHORITY_NO_FIELD_EFFECT")

    def test_extrel_trace_cannot_be_promoted_to_consumed_without_new_receipt(self):
        self.manifest["external_trace_reference"]["integration_status"] = "CONSUMED"
        self.assertTrue(any("external_trace_reference" in item for item in self.errors()))

    def test_allocation_oracle_contract_pins_are_present_and_control_only(self):
        contract = self.manifest["allocation_oracle_contract"]
        self.assertEqual(contract["expected_control_count"], 6)
        self.assertEqual(contract["baseline_arms_executed"], 0)
        self.assertEqual(contract["mechanism_arms_executed"], 0)
        self.assertEqual(contract["scope"], "ORACLE_CONTROL_SUITE_ONLY")
        self.assertEqual(contract["expected_dispositions"], ["PASS", "FAIL", "FAIL", "INVALID", "PASS", "INVALID"])

    def test_manifest_rejects_stale_allocation_outcome_schema_pin(self):
        self.manifest["allocation_oracle_contract"]["outcome_schema_git_blob_sha"] = "0" * 40
        self.assertTrue(any("outcome_schema_git_blob_sha" in item for item in self.errors()))

    def test_manifest_rejects_claim_that_oracle_controls_executed_a_baseline(self):
        self.manifest["allocation_oracle_contract"]["baseline_arms_executed"] = 1
        self.assertTrue(any("baseline_arms_executed" in item for item in self.errors()))

    def test_report_source_pins_must_match_manifest(self):
        report = self.load_not_run_report()
        report["source_snapshot"]["protocol_git_blob_sha"] = "0" * 40
        self.assertTrue(any("protocol_git_blob_sha" in item for item in validate_plan_report_consistency(self.manifest, report)))

    def test_manifest_rejects_stale_result_schema_pin(self):
        self.manifest["result_contract"]["run_report_schema_git_blob_sha"] = "0" * 40
        self.assertTrue(any("run_report_schema_git_blob_sha" in item for item in self.errors()))

    def test_manifest_rejects_stale_not_run_report_pin(self):
        self.manifest["result_contract"]["not_run_report_fixture_git_blob_sha"] = "0" * 40
        self.assertTrue(any("not_run_report_fixture_git_blob_sha" in item for item in self.errors()))

    def test_manifest_not_run_cannot_reference_executed_report(self):
        report = self.load_not_run_report()
        report["report_state"] = "COMPLETE"
        self.assertTrue(any("not NOT_RUN" in item for item in validate_plan_report_consistency(self.manifest, report)))

    def test_pinned_plan_passes_preflight_without_claiming_execution(self):
        self.assertEqual(self.errors(), [])
        self.assertEqual(self.manifest["execution"]["execution_status"], "NOT_RUN")
        self.assertEqual(self.manifest["execution"]["owner_receipts_consumed"], 0)

    def test_every_baseline_is_declared_but_not_run(self):
        arms = self.manifest["baseline_arms"]
        self.assertEqual(len(arms), 8)
        self.assertTrue(all(arm["execution_status"] == "NOT_RUN" for arm in arms))
        self.assertTrue(all(arm["output_receipt"] is None for arm in arms))

    def test_all_intervention_families_are_declared_but_not_run(self):
        arms = self.manifest["intervention_arms"]
        expected = [
            "M0_NO_MECHANISM_CONTROL",
            "M1_REPETITION",
            "M2_REPUTATION",
            "M3_VOLUNTARY_MEDIATION",
            "M4_OUTCOME_CONTRACTING",
        ]
        self.assertEqual([arm["intervention_id"] for arm in arms], expected)
        self.assertTrue(all(arm["execution_status"] == "NOT_RUN" for arm in arms))

    def test_intervention_cannot_claim_execution(self):
        self.manifest["intervention_arms"][2]["execution_status"] = "PASS"
        self.assertTrue(any("intervention plan must remain NOT_RUN" in item or "schema" in item for item in self.errors()))

    def test_stochastic_dynamic_baseline_is_pinned(self):
        ids = [arm["baseline_id"] for arm in self.manifest["baseline_arms"]]
        self.assertIn("B3A_STOCHASTIC_DYNAMIC_RUBINSTEIN", ids)

    def test_git_blob_digest_uses_git_object_header(self):
        data = b"ipb-s17"
        expected = b"blob 7" + bytes([0])
        self.assertEqual(git_blob_sha1(data), hashlib.sha1(expected + data).hexdigest())

    def test_stale_source_pin_fails_closed(self):
        self.manifest["source_snapshot"]["source_files"][0]["git_blob_sha"] = "0" * 40
        self.assertTrue(any("Git blob pin mismatch" in item for item in self.errors()))

    def test_source_commit_mismatch_fails_closed(self):
        self.manifest["source_snapshot"]["source_files"][0]["commit_sha"] = "1" * 40
        self.assertTrue(any("source file commit does not match" in item for item in self.errors()))

    def test_source_role_cannot_be_rebound_to_another_path(self):
        self.manifest["source_snapshot"]["source_files"][0]["path"] = "unrelated/file.json"
        self.assertTrue(any("canonical v0.1 path" in item for item in self.errors()))

    def test_malformed_manifest_shape_fails_closed_without_exception(self):
        self.manifest["source_snapshot"] = "not-an-object"
        errors = self.errors()
        self.assertTrue(any("schema" in item for item in errors))

    def test_owner_dependency_cannot_be_promoted_without_new_receipt(self):
        dep = next(item for item in self.manifest["owner_dependencies"] if item["dependency_id"] == "physical_basin_model")
        dep["status"] = "QUALIFIED_DRAFT_SCOPE_LIMITED"
        self.assertTrue(any("qualification status exceeds" in item for item in self.errors()))

    def test_plan_cannot_claim_baseline_execution(self):
        self.manifest["baseline_arms"][0]["execution_status"] = "PASS"
        self.assertTrue(any("schema" in item or "must remain NOT_RUN" in item for item in self.errors()))

    def test_plan_cannot_claim_owner_receipts_consumed(self):
        self.manifest["owner_dependencies"][0]["integration_status"] = "CONSUMED"
        self.assertTrue(any("schema" in item or "must not be marked consumed" in item for item in self.errors()))

    def test_plan_cannot_authorize_external_effects(self):
        self.manifest["claim_ceiling"]["external_effects"] = True
        self.assertTrue(any("schema" in item or "external effects" in item for item in self.errors()))

    def test_plan_cannot_promote_finite_game_scope_to_repeated_game(self):
        finite = next(item for item in self.manifest["owner_dependencies"] if item["dependency_id"] == "finite_game")
        finite["qualification_scope"] = "Fully qualified repeated bargaining and real-world legitimacy."
        self.assertTrue(any("one-shot/non-Rubinstein claim ceiling" in item for item in self.errors()))


if __name__ == "__main__":
    unittest.main()
