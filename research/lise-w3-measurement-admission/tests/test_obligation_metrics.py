from __future__ import annotations
import unittest
from src.obligation_metrics import evaluate_minimum_threshold, evaluate_elapsed_target


class ObligationMetricTests(unittest.TestCase):
    def test_household_month_6kl_exact_boundary_passes(self):
        r = evaluate_minimum_threshold(metric_id="volume", expected_ids=["h1"], records=[{"subject_id":"h1","volume_kL":6,"unit":"kL","quality":"VALID"}], value_field="volume_kL", minimum=6, roster_complete=True, expected_unit="kL")
        self.assertEqual(r["disposition"], "PASS")
        self.assertEqual(r["denominator"], 1)

    def test_household_month_shortfall_fails(self):
        r = evaluate_minimum_threshold(metric_id="volume", expected_ids=["h1"], records=[{"subject_id":"h1","volume_kL":5.99,"unit":"kL","quality":"VALID"}], value_field="volume_kL", minimum=6, roster_complete=True, expected_unit="kL")
        self.assertEqual(r["disposition"], "FAIL")

    def test_missing_meter_is_not_removed_from_denominator(self):
        r = evaluate_minimum_threshold(metric_id="volume", expected_ids=["h1","h2"], records=[{"subject_id":"h1","volume_kL":6,"unit":"kL","quality":"VALID"}], value_field="volume_kL", minimum=6, roster_complete=True, expected_unit="kL")
        self.assertEqual(r["denominator"], 2)
        self.assertEqual(r["indeterminate"], 1)
        self.assertEqual(r["disposition"], "INDETERMINATE")

    def test_unverified_roster_cannot_pass(self):
        r = evaluate_minimum_threshold(metric_id="volume", expected_ids=["h1"], records=[{"subject_id":"h1","volume_kL":7,"unit":"kL","quality":"VALID"}], value_field="volume_kL", minimum=6, roster_complete=False, expected_unit="kL")
        self.assertEqual(r["disposition"], "INDETERMINATE")

    def test_leak_repair_inclusive_48h(self):
        r = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1"], incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-18T00:00:00Z"}], start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-19T00:00:00Z", roster_complete=True)
        self.assertEqual(r["disposition"], "PASS_LOWER_BOUND")

    def test_leak_repair_late_fails(self):
        r = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1"], incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-18T00:00:01Z"}], start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-19T00:00:00Z", roster_complete=True)
        self.assertEqual(r["disposition"], "FAIL")

    def test_burst_95pct_lower_bound(self):
        incidents=[{"incident_id":f"b{i}","aware_at":"2026-12-16T00:00:00Z","isolated_at":"2026-12-16T04:00:00Z"} for i in range(19)]
        incidents.append({"incident_id":"b19","aware_at":"2026-12-16T00:00:00Z","isolated_at":None})
        r = evaluate_elapsed_target(metric_id="burst", expected_incident_ids=[f"b{i}" for i in range(20)], incidents=incidents, start_field="aware_at", completion_field="isolated_at", maximum_hours=4, minimum_on_time_fraction=.95, observation_cutoff="2026-12-16T04:00:00Z", roster_complete=True)
        self.assertEqual(r["disposition"], "PASS_LOWER_BOUND")
        self.assertEqual(r["lower_bound_rate"], .95)
        self.assertEqual(r["known_failures"], 0)
        self.assertEqual(r["pending"], 1)

    def test_burst_uncertainty_not_promoted(self):
        incidents=[{"incident_id":f"b{i}","aware_at":"2026-12-16T00:00:00Z","isolated_at":"2026-12-16T04:00:00Z"} for i in range(18)]
        incidents.append({"incident_id":"b18","aware_at":"2026-12-16T00:00:00Z","isolated_at":None})
        r = evaluate_elapsed_target(metric_id="burst", expected_incident_ids=[f"b{i}" for i in range(20)], incidents=incidents, start_field="aware_at", completion_field="isolated_at", maximum_hours=4, minimum_on_time_fraction=.95, observation_cutoff="2026-12-16T04:00:00Z", roster_complete=True)
        self.assertEqual(r["disposition"], "INDETERMINATE")

    def test_missing_incident_remains_in_denominator(self):
        r = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1","l2"], incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-17T00:00:00Z"}], start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-18T00:00:00Z", roster_complete=True)
        self.assertEqual(r["denominator"], 2)
        self.assertEqual(r["indeterminate"], 1)
        self.assertEqual(r["disposition"], "INDETERMINATE")

    def test_incomplete_incident_roster_blocks_pass(self):
        r = evaluate_elapsed_target(metric_id="burst", expected_incident_ids=["b1"], incidents=[{"incident_id":"b1","aware_at":"2026-12-16T00:00:00Z","isolated_at":"2026-12-16T01:00:00Z"}], start_field="aware_at", completion_field="isolated_at", maximum_hours=4, minimum_on_time_fraction=.95, observation_cutoff="2026-12-17T00:00:00Z", roster_complete=False)
        self.assertEqual(r["disposition"], "INDETERMINATE")

    def test_duplicate_subject_record_blocks_pass(self):
        rows=[{"subject_id":"h1","volume_kL":6,"unit":"kL","quality":"VALID"}]*2
        r = evaluate_minimum_threshold(metric_id="volume", expected_ids=["h1"], records=rows, value_field="volume_kL", minimum=6, roster_complete=True, expected_unit="kL")
        self.assertEqual(r["disposition"], "INDETERMINATE")
        self.assertEqual(r["duplicate_record_ids"], ["h1"])

    def test_unexpected_incident_record_blocks_denominator_claim(self):
        rows=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-17T00:00:00Z"},
              {"incident_id":"l2","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-17T00:00:00Z"}]
        r = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1"], incidents=rows, start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-18T00:00:00Z", roster_complete=True)
        self.assertEqual(r["disposition"], "INDETERMINATE")
        self.assertEqual(r["unexpected_record_ids"], ["l2"])

    def test_completion_after_cutoff_does_not_leak_into_historical_score(self):
        r = evaluate_elapsed_target(
            metric_id="leak", expected_incident_ids=["l1"],
            incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-17T00:00:00Z"}],
            start_field="aware_at", completion_field="repaired_at", maximum_hours=48,
            minimum_on_time_fraction=1.0, observation_cutoff="2026-12-16T12:00:00Z",
            roster_complete=True)
        self.assertEqual(r["disposition"], "INDETERMINATE")
        self.assertEqual(r["pending"], 1)
        self.assertEqual(r["numerator"], 0)

    def test_completion_after_deadline_and_after_cutoff_is_a_miss_at_cutoff(self):
        r = evaluate_elapsed_target(
            metric_id="leak", expected_incident_ids=["l1"],
            incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-18T02:00:00Z"}],
            start_field="aware_at", completion_field="repaired_at", maximum_hours=48,
            minimum_on_time_fraction=1.0, observation_cutoff="2026-12-18T01:00:00Z",
            roster_complete=True)
        self.assertEqual(r["disposition"], "FAIL")
        self.assertEqual(r["known_failures"], 1)
        self.assertEqual(r["numerator"], 0)

    def test_incident_start_after_cutoff_is_indeterminate(self):
        r = evaluate_elapsed_target(
            metric_id="burst", expected_incident_ids=["b1"],
            incidents=[{"incident_id":"b1","aware_at":"2026-12-17T00:00:00Z","isolated_at":"2026-12-17T01:00:00Z"}],
            start_field="aware_at", completion_field="isolated_at", maximum_hours=4,
            minimum_on_time_fraction=.95, observation_cutoff="2026-12-16T23:00:00Z",
            roster_complete=True)
        self.assertEqual(r["disposition"], "INDETERMINATE")
        self.assertEqual(r["indeterminate"], 1)

    def test_invalid_elapsed_thresholds_do_not_pass(self):
        r = evaluate_elapsed_target(
            metric_id="burst", expected_incident_ids=["b1"],
            incidents=[{"incident_id":"b1","aware_at":"2026-12-16T00:00:00Z","isolated_at":"2026-12-16T01:00:00Z"}],
            start_field="aware_at", completion_field="isolated_at", maximum_hours=-1,
            minimum_on_time_fraction=1.2, observation_cutoff="2026-12-17T00:00:00Z",
            roster_complete=True)
        self.assertEqual(r["disposition"], "INDETERMINATE")
        self.assertIn("invalid elapsed-time target parameters", r["notes"])



    def test_completion_after_cutoff_does_not_leak_into_historical_score_boundary_regression(self):
        r = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1"], incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-17T00:00:00Z"}], start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-16T12:00:00Z", roster_complete=True)
        self.assertEqual(r["disposition"], "INDETERMINATE")
        self.assertEqual(r["pending"], 1)
        self.assertEqual(r["numerator"], 0)

    def test_completion_after_deadline_and_after_cutoff_is_a_miss_at_cutoff_boundary_regression(self):
        r = evaluate_elapsed_target(metric_id="leak", expected_incident_ids=["l1"], incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":"2026-12-18T02:00:00Z"}], start_field="aware_at", completion_field="repaired_at", maximum_hours=48, minimum_on_time_fraction=1.0, observation_cutoff="2026-12-18T01:00:00Z", roster_complete=True)
        self.assertEqual(r["disposition"], "FAIL")
        self.assertEqual(r["known_failures"], 1)
        self.assertEqual(r["numerator"], 0)

    def test_incident_start_after_cutoff_is_indeterminate_boundary_regression(self):
        r = evaluate_elapsed_target(metric_id="burst", expected_incident_ids=["b1"], incidents=[{"incident_id":"b1","aware_at":"2026-12-17T00:00:00Z","isolated_at":"2026-12-17T01:00:00Z"}], start_field="aware_at", completion_field="isolated_at", maximum_hours=4, minimum_on_time_fraction=.95, observation_cutoff="2026-12-16T23:00:00Z", roster_complete=True)
        self.assertEqual(r["disposition"], "INDETERMINATE")
        self.assertEqual(r["indeterminate"], 1)

    def test_invalid_elapsed_thresholds_do_not_pass_boundary_regression(self):
        r = evaluate_elapsed_target(metric_id="burst", expected_incident_ids=["b1"], incidents=[{"incident_id":"b1","aware_at":"2026-12-16T00:00:00Z","isolated_at":"2026-12-16T01:00:00Z"}], start_field="aware_at", completion_field="isolated_at", maximum_hours=-1, minimum_on_time_fraction=1.2, observation_cutoff="2026-12-17T00:00:00Z", roster_complete=True)
        self.assertEqual(r["disposition"], "INDETERMINATE")
        self.assertIn("invalid elapsed-time target parameters", r["notes"])


    def test_unresolved_incident_at_exact_deadline_remains_pending(self):
        r = evaluate_elapsed_target(
            metric_id="leak", expected_incident_ids=["l1"],
            incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":None}],
            start_field="aware_at", completion_field="repaired_at", maximum_hours=48,
            minimum_on_time_fraction=1.0, observation_cutoff="2026-12-18T00:00:00Z",
            roster_complete=True)
        self.assertEqual(r["disposition"], "INDETERMINATE")
        self.assertEqual(r["pending"], 1)
        self.assertEqual(r["known_failures"], 0)

    def test_unresolved_incident_strictly_after_deadline_is_a_miss(self):
        r = evaluate_elapsed_target(
            metric_id="leak", expected_incident_ids=["l1"],
            incidents=[{"incident_id":"l1","aware_at":"2026-12-16T00:00:00Z","repaired_at":None}],
            start_field="aware_at", completion_field="repaired_at", maximum_hours=48,
            minimum_on_time_fraction=1.0, observation_cutoff="2026-12-18T00:00:01Z",
            roster_complete=True)
        self.assertEqual(r["disposition"], "FAIL")
        self.assertEqual(r["known_failures"], 1)
        self.assertEqual(r["pending"], 0)

if __name__ == "__main__":
    unittest.main(verbosity=2)
