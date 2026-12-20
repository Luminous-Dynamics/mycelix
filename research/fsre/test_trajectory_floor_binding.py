import copy
import json
import unittest
from pathlib import Path

from validate_trajectory_floor_binding import (
    ContractError, evaluate_case, validate_fixture,
)

FIXTURE = Path(__file__).with_name("trajectory-floor-binding-fixtures-v0.1.json")


class TrajectoryFloorBindingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.payload = json.loads(FIXTURE.read_text(encoding="utf-8"))

    def test_all_frozen_cases_match_expected(self):
        reports = validate_fixture(self.payload)
        self.assertEqual(len(reports), 21)

    def test_unknown_interval_never_passes(self):
        case = copy.deepcopy(self.payload["cases"][0])
        report = case["trajectory_report"].replace(
            "known_seconds=100", "known_seconds=90"
        ).replace("unknown_seconds=0", "unknown_seconds=10").replace("full_service_seconds=100", "full_service_seconds=90")
        import hashlib
        case["trajectory_report"] = report
        case["binding"]["trajectory_report_digest"] = "sha256:" + hashlib.sha256(report.encode()).hexdigest()
        outcome = evaluate_case(case)
        self.assertEqual(outcome["disposition"], "UNKNOWN")
        self.assertIn("TRAJECTORY_HAS_UNKNOWN_INTERVALS", outcome["reason_codes"])

    def test_quality_failure_is_not_offset_by_quantity(self):
        outcome = evaluate_case(self.payload["cases"][2])
        self.assertEqual(outcome["disposition"], "SERVICE_FLOOR_BREACHED")
        self.assertIn("REQUIRED_QUALITY_NONCOMPLIANCE", outcome["reason_codes"])

    def test_each_protected_cohort_is_evaluated_without_aggregate_compensation(self):
        outcome = evaluate_case(self.payload["cases"][13])
        self.assertEqual(outcome["disposition"], "SERVICE_FLOOR_BREACHED")

    def test_accepted_handoff_does_not_override_service_floor_breach(self):
        outcome = evaluate_case(self.payload["cases"][14])
        self.assertTrue(outcome["transfer_accepted"])
        self.assertEqual(outcome["disposition"], "SERVICE_FLOOR_BREACHED")
        self.assertFalse(outcome["service_delivery_established"])

    def test_pending_handoff_does_not_project_owner_change(self):
        outcome = evaluate_case(self.payload["cases"][15])
        self.assertEqual(outcome["disposition"], "PROSPECTIVE_SUBSTITUTE_FLOOR_MET_WITHIN_MODEL_SCOPE")
        self.assertFalse(outcome["transfer_accepted"])
        self.assertEqual(outcome["current_owner_before"], outcome["current_owner_after"])

    def test_observed_history_is_not_a_prospective_substitute(self):
        outcome = evaluate_case(self.payload["cases"][11])
        self.assertEqual(outcome["disposition"], "OBSERVED_HISTORY_FLOOR_MET_ONLY")

    def test_forecast_cannot_be_silently_promoted_to_scenario_simulation(self):
        outcome = evaluate_case(self.payload["cases"][10])
        self.assertEqual(outcome["disposition"], "UNKNOWN")
        self.assertIn("FORECAST_REQUIRES_SEPARATE_CALIBRATION_PROFILE", outcome["reason_codes"])

    def test_no_result_claims_delivery_or_resolves_need(self):
        reports = validate_fixture(self.payload)
        self.assertTrue(all(not r["service_delivery_established"] for r in reports))
        self.assertTrue(all(not r["underlying_need_resolved"] for r in reports))

    def test_report_digest_mutation_fails_closed(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["trajectory_report"] += "tamper=yes\n"
        outcome = evaluate_case(case)
        self.assertEqual(outcome["disposition"], "INVALID_INPUT")
        self.assertIn("TRAJECTORY_REPORT_DIGEST_MISMATCH", outcome["reason_codes"])

    def test_manifest_scope_mutation_fails_closed(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["manifest"]["cohort_id"] = "other-cohort"
        outcome = evaluate_case(case)
        self.assertEqual(outcome["disposition"], "INVALID_INPUT")
        self.assertIn("BINDING_COHORT_ID_MISMATCH", outcome["reason_codes"])

    def test_malformed_report_accounting_fails_closed(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["trajectory_report"] = case["trajectory_report"].replace("known_seconds=100", "known_seconds=99")
        import hashlib
        case["binding"]["trajectory_report_digest"] = "sha256:" + hashlib.sha256(case["trajectory_report"].encode()).hexdigest()
        outcome = evaluate_case(case)
        self.assertEqual(outcome["disposition"], "INVALID_INPUT")
        self.assertIn("TRAJECTORY_TIME_ACCOUNTING_MISMATCH", outcome["reason_codes"])

    def test_full_recovery_timestamp_must_remain_inside_declared_interval(self):
        import hashlib
        case = copy.deepcopy(self.payload["cases"][1])
        case["trajectory_report"] = case["trajectory_report"].replace(
            "full_recovery_at_seconds=70", "full_recovery_at_seconds=101"
        ).replace("time_to_full_recovery_seconds=50", "time_to_full_recovery_seconds=81")
        case["binding"]["trajectory_report_digest"] = "sha256:" + hashlib.sha256(case["trajectory_report"].encode()).hexdigest()
        outcome = evaluate_case(case)
        self.assertEqual(outcome["disposition"], "INVALID_INPUT")
        self.assertIn("FULL_RECOVERY_OUTSIDE_DECLARED_INTERVAL_OR_BEFORE_SAFE_RECOVERY", outcome["reason_codes"])

    def test_full_recovery_duration_must_match_its_timestamp(self):
        import hashlib
        case = copy.deepcopy(self.payload["cases"][1])
        case["trajectory_report"] = case["trajectory_report"].replace(
            "time_to_full_recovery_seconds=50", "time_to_full_recovery_seconds=49"
        )
        case["binding"]["trajectory_report_digest"] = "sha256:" + hashlib.sha256(case["trajectory_report"].encode()).hexdigest()
        outcome = evaluate_case(case)
        self.assertEqual(outcome["disposition"], "INVALID_INPUT")
        self.assertIn("FULL_RECOVERY_FIELDS_INCONSISTENT", outcome["reason_codes"])

    def test_source_frontier_after_cutoff_fails_closed(self):
        outcome = evaluate_case(self.payload["cases"][20])
        self.assertEqual(outcome["disposition"], "INVALID_INPUT")
        self.assertIn("SOURCE_FRONTIER_AFTER_DECISION_CUTOFF", outcome["reason_codes"])

    def test_duplicate_case_ids_rejected(self):
        payload = copy.deepcopy(self.payload)
        payload["cases"].append(copy.deepcopy(payload["cases"][0]))
        with self.assertRaises(ContractError):
            validate_fixture(payload)


if __name__ == "__main__":
    unittest.main()
