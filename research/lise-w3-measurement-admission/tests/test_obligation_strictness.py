from __future__ import annotations
import ast
import unittest
from pathlib import Path

from src.obligation_metrics import evaluate_minimum_threshold, evaluate_elapsed_target

ROOT = Path(__file__).resolve().parents[1]


class StrictObligationMetricTests(unittest.TestCase):
    def test_boolean_measurement_is_rejected(self):
        result = evaluate_minimum_threshold(metric_id="volume", expected_ids=["h1"], records=[{"subject_id":"h1","quality":"VALID","unit":"kL","volume":True}], value_field="volume", minimum=6, roster_complete=True, expected_unit="kL")
        self.assertEqual(result["disposition"], "BLOCKED")
        self.assertEqual(result["invalid"], 1)

    def test_numeric_string_measurement_is_rejected(self):
        result = evaluate_minimum_threshold(metric_id="volume", expected_ids=["h1"], records=[{"subject_id":"h1","quality":"VALID","unit":"kL","volume":"6.0"}], value_field="volume", minimum=6, roster_complete=True, expected_unit="kL")
        self.assertEqual(result["disposition"], "BLOCKED")
        self.assertEqual(result["invalid"], 1)

    def test_oversized_integer_measurement_and_threshold_are_rejected(self):
        huge = 10 ** 10000
        bad_measurement = evaluate_minimum_threshold(
            metric_id="volume", expected_ids=["h1"],
            records=[{"subject_id":"h1","quality":"VALID","unit":"kL","volume":huge}],
            value_field="volume", minimum=6, roster_complete=True, expected_unit="kL")
        bad_threshold = evaluate_minimum_threshold(
            metric_id="volume", expected_ids=["h1"], records=[],
            value_field="volume", minimum=huge, roster_complete=True, expected_unit="kL")
        self.assertEqual(bad_measurement["disposition"], "BLOCKED")
        self.assertEqual(bad_threshold["disposition"], "BLOCKED")

    def test_boolean_or_string_threshold_is_rejected(self):
        for threshold in (True, "6", float("nan"), float("inf")):
            result = evaluate_minimum_threshold(metric_id="volume", expected_ids=["h1"], records=[], value_field="volume", minimum=threshold, roster_complete=True, expected_unit="kL")
            self.assertEqual(result["disposition"], "BLOCKED")

    def test_missing_completion_without_open_state_stays_indeterminate_even_overdue(self):
        result = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1"], incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z"}], start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-19T00:00:00Z", roster_complete=True)
        self.assertEqual(result["disposition"], "INDETERMINATE")
        self.assertEqual(result["indeterminate"], 1)

    def test_explicit_open_overdue_incident_is_known_miss(self):
        result = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1"], incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","status":"OPEN","status_observed_at":"2026-12-18T01:00:00Z"}], start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-18T01:00:00Z", roster_complete=True)
        self.assertEqual(result["disposition"], "FAIL")
        self.assertEqual(result["known_failures"], 1)

    def test_explicit_open_at_exact_deadline_remains_pending(self):
        result = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1"], incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","status":"OPEN","status_observed_at":"2026-12-18T00:00:00Z"}], start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-18T00:00:00Z", roster_complete=True)
        self.assertEqual(result["disposition"], "INDETERMINATE")
        self.assertEqual(result["pending"], 1)

    def test_future_completion_is_not_used_without_as_of_open_state(self):
        result = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1"], incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-19T00:00:00Z"}], start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-18T00:00:00Z", roster_complete=True)
        self.assertEqual(result["disposition"], "INDETERMINATE")
        self.assertEqual(result["indeterminate"], 1)

    def test_duplicate_test_method_names_are_absent(self):
        source = (Path(__file__).resolve().parent / "test_obligation_metrics.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        names = [node.name for node in ast.walk(tree) if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name.startswith("test_")]
        self.assertEqual(len(names), len(set(names)))


    def test_unjoinable_extra_measurement_records_block_an_otherwise_passing_result(self):
        result = evaluate_minimum_threshold(
            metric_id="volume",
            expected_ids=["h1"],
            records=[
                {"subject_id": "h1", "quality": "VALID", "unit": "kL", "volume": 6},
                {"quality": "VALID", "unit": "kL", "volume": 999},
                None,
            ],
            value_field="volume",
            minimum=6,
            roster_complete=True,
            expected_unit="kL",
        )
        self.assertEqual(result["disposition"], "BLOCKED")
        self.assertIn("record_index:1:missing_subject_id", result["invalid_record_ids"])
        self.assertIn("record_index:2:not_object", result["invalid_record_ids"])

    def test_unjoinable_extra_incident_records_block_an_otherwise_passing_result(self):
        result = evaluate_elapsed_target(
            metric_id="leak",
            expected_incident_ids=["l1"],
            incidents=[
                {"incident_id": "l1", "aware_at": "2026-12-16T00:00:00Z",
                 "repaired_at": "2026-12-16T01:00:00Z"},
                {"aware_at": "2026-12-16T00:00:00Z",
                 "repaired_at": "2026-12-16T01:00:00Z"},
                None,
            ],
            start_field="aware_at",
            completion_field="repaired_at",
            maximum_hours=48,
            minimum_on_time_fraction=1.0,
            observation_cutoff="2026-12-17T00:00:00Z",
            roster_complete=True,
        )
        self.assertEqual(result["disposition"], "BLOCKED")
        self.assertIn("record_index:1:missing_incident_id", result["invalid_record_ids"])
        self.assertIn("record_index:2:not_object", result["invalid_record_ids"])

if __name__ == "__main__":
    unittest.main(verbosity=2)
