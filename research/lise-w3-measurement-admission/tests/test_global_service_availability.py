from __future__ import annotations

import unittest

from src.global_service_availability import evaluate_global_service_availability


MODALITY = "intermittent_piped_household"
BOUNDARY = "HOUSEHOLD_CONNECTION"
CUT_OFF = "2026-01-02T00:00:00Z"
PROFILE = {
    "profile_id": "COUNTRY-X-WATER-RULES-v1",
    "profile_sha256": "a" * 64,
    "rule_id": "LOCAL-AVAILABILITY-01",
    "minimum_fraction": 0.8,
    "aggregation_mode": "COHORT_TIME_WEIGHTED",
}


def window(unit: str = "h1", window_id: str = "w1",
           start: str = "2026-01-01T00:00:00Z",
           end: str = "2026-01-01T10:00:00Z",
           modality: str = MODALITY,
           boundary: str = BOUNDARY) -> dict:
    return {
        "service_unit_id": unit,
        "window_id": window_id,
        "starts_at": start,
        "ends_at": end,
        "service_modality": modality,
        "service_boundary": boundary,
    }


def observation(obs_id: str, start: str, end: str, state: str,
                unit: str = "h1", window_id: str = "w1",
                observed_at: str = "2026-01-01T11:00:00Z",
                quality: str = "VALID",
                modality: str = MODALITY,
                boundary: str = BOUNDARY) -> dict:
    return {
        "observation_id": obs_id,
        "service_unit_id": unit,
        "window_id": window_id,
        "starts_at": start,
        "ends_at": end,
        "observed_at": observed_at,
        "state": state,
        "quality": quality,
        "service_modality": modality,
        "service_boundary": boundary,
    }


def evaluate(units=None, windows=None, rows=None, cutoff=CUT_OFF,
             roster_complete=True, threshold=None):
    return evaluate_global_service_availability(
        expected_service_unit_ids=["h1"] if units is None else units,
        expected_windows=[window()] if windows is None else windows,
        observations=[] if rows is None else rows,
        service_modality=MODALITY,
        service_boundary=BOUNDARY,
        service_unit_kind="HOUSEHOLD_CONNECTION",
        observation_cutoff=cutoff,
        roster_complete=roster_complete,
        threshold_binding=threshold,
    )


class GlobalServiceAvailabilityTests(unittest.TestCase):
    def test_complete_available_window_is_measured_not_globally_passed(self):
        result = evaluate(rows=[
            observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE")
        ])
        self.assertEqual(result["status"], "MEASURED_NOT_EVALUATED")
        self.assertEqual(result["time_weighted_lower_bound_fraction"], 1.0)
        self.assertEqual(result["qualified_coverage_fraction"], 1.0)

    def test_local_threshold_can_fail_known_unavailable_time(self):
        rows = [
            observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T08:00:00Z", "AVAILABLE"),
            observation("o2", "2026-01-01T08:00:00Z", "2026-01-01T10:00:00Z", "UNAVAILABLE"),
        ]
        result = evaluate(rows=rows, threshold=dict(PROFILE, minimum_fraction=0.85))
        self.assertEqual(result["status"], "FAIL")
        self.assertAlmostEqual(result["time_weighted_lower_bound_fraction"], 0.8)
        self.assertAlmostEqual(result["time_weighted_upper_bound_fraction"], 0.8)

    def test_unknown_gap_produces_bounds_not_false_pass(self):
        rows = [
            observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T07:00:00Z", "AVAILABLE"),
            observation("o2", "2026-01-01T07:00:00Z", "2026-01-01T08:00:00Z", "UNAVAILABLE"),
        ]
        result = evaluate(rows=rows, threshold=PROFILE)
        self.assertEqual(result["status"], "INDETERMINATE")
        self.assertAlmostEqual(result["time_weighted_lower_bound_fraction"], 0.7)
        self.assertAlmostEqual(result["time_weighted_upper_bound_fraction"], 0.9)
        self.assertEqual(result["unknown_seconds"], 2 * 3600)

    def test_non_valid_quality_is_unknown_not_available(self):
        result = evaluate(rows=[
            observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE", quality="UNQUALIFIED")
        ], threshold=PROFILE)
        self.assertEqual(result["status"], "INDETERMINATE")
        self.assertEqual(result["time_weighted_lower_bound_fraction"], 0.0)
        self.assertEqual(result["time_weighted_upper_bound_fraction"], 1.0)

    def test_future_observation_is_ignored_before_other_fields_are_validated(self):
        result = evaluate(
            cutoff="2026-01-01T05:00:00Z",
            rows=[{"observed_at": "2026-01-01T06:00:00Z"}],
            threshold=PROFILE,
        )
        self.assertEqual(result["future_observations_ignored"], 1)
        self.assertEqual(result["status"], "INDETERMINATE")
        self.assertEqual(result["denominator_seconds"], 5 * 3600)

    def test_valid_interval_is_clipped_to_evaluation_cutoff(self):
        result = evaluate(
            cutoff="2026-01-01T05:00:00Z",
            rows=[observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE",
                             observed_at="2026-01-01T04:00:00Z")],
        )
        self.assertEqual(result["denominator_seconds"], 5 * 3600)
        self.assertEqual(result["available_seconds"], 5 * 3600)
        self.assertEqual(result["time_weighted_lower_bound_fraction"], 1.0)

    def test_future_expected_window_is_excluded(self):
        result = evaluate(
            windows=[window(start="2026-01-02T01:00:00Z", end="2026-01-02T10:00:00Z")],
            cutoff="2026-01-02T00:00:00Z",
            threshold=PROFILE,
        )
        self.assertEqual(result["future_windows_excluded"], 1)
        self.assertEqual(result["status"], "INDETERMINATE")

    def test_missing_expected_service_unit_schedule_prevents_pass(self):
        rows = [observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE")]
        result = evaluate(units=["h1", "h2"], rows=rows, threshold=PROFILE)
        self.assertEqual(result["status"], "INDETERMINATE")
        self.assertEqual(result["units_without_elapsed_windows"], ["h2"])

    def test_incomplete_expected_roster_prevents_pass(self):
        result = evaluate(
            rows=[observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE")],
            roster_complete=False,
            threshold=PROFILE,
        )
        self.assertEqual(result["status"], "INDETERMINATE")

    def test_unjoinable_and_non_object_observations_block(self):
        result = evaluate(rows=[
            observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE"),
            {"observation_id": "o2", "observed_at": "2026-01-01T11:00:00Z"},
            None,
        ])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(any("missing_service_unit_or_window_id" in x for x in result["invalid_record_refs"]))
        self.assertTrue(any("not_object" in x for x in result["invalid_record_refs"]))

    def test_observation_for_unknown_window_blocks(self):
        result = evaluate(rows=[
            observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z",
                        "AVAILABLE", window_id="not-w1")
        ])
        self.assertEqual(result["status"], "BLOCKED")

    def test_duplicate_observation_ids_block(self):
        rows = [
            observation("same", "2026-01-01T00:00:00Z", "2026-01-01T05:00:00Z", "AVAILABLE"),
            observation("same", "2026-01-01T05:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE"),
        ]
        result = evaluate(rows=rows)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(any("duplicate_observation_id" in x for x in result["invalid_record_refs"]))

    def test_overlapping_observation_intervals_block(self):
        rows = [
            observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T06:00:00Z", "AVAILABLE"),
            observation("o2", "2026-01-01T05:00:00Z", "2026-01-01T10:00:00Z", "UNAVAILABLE"),
        ]
        result = evaluate(rows=rows)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(result["overlapping_observation_refs"])

    def test_service_boundary_or_modality_mismatch_blocks(self):
        result = evaluate(rows=[
            observation("o1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z",
                        "AVAILABLE", modality="shared_tap_or_standpipe")
        ])
        self.assertEqual(result["status"], "BLOCKED")

    def test_non_string_expected_ids_do_not_crash(self):
        result = evaluate(units=["h1", {"bad": "id"}])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(result["input_errors"])

    def test_boolean_threshold_is_rejected(self):
        bad = dict(PROFILE)
        bad["minimum_fraction"] = True
        result = evaluate(threshold=bad)
        self.assertEqual(result["status"], "BLOCKED")

    def test_each_service_unit_rule_detects_one_failing_unit(self):
        rows = [
            observation("a1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE", unit="h1"),
            observation("b1", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z", "UNAVAILABLE", unit="h2"),
        ]
        windows = [window("h1"), window("h2")]
        rule = dict(PROFILE, aggregation_mode="EACH_SERVICE_UNIT", minimum_fraction=0.5)
        result = evaluate(units=["h1", "h2"], windows=windows, rows=rows, threshold=rule)
        self.assertEqual(result["status"], "FAIL")
        self.assertEqual(result["worst_service_unit_lower_bound_fraction"], 0.0)

    def test_equal_unit_and_duration_weighted_aggregates_are_both_reported(self):
        rows = [
            observation("a1", "2026-01-01T00:00:00Z", "2026-01-01T01:00:00Z", "AVAILABLE", unit="h1"),
            observation("b1", "2026-01-01T00:00:00Z", "2026-01-01T09:00:00Z", "UNAVAILABLE", unit="h2"),
        ]
        windows = [
            window("h1", start="2026-01-01T00:00:00Z", end="2026-01-01T01:00:00Z"),
            window("h2", start="2026-01-01T00:00:00Z", end="2026-01-01T09:00:00Z"),
        ]
        result = evaluate(units=["h1", "h2"], windows=windows, rows=rows)
        self.assertAlmostEqual(result["time_weighted_lower_bound_fraction"], 0.1)
        self.assertAlmostEqual(result["equal_service_unit_mean_lower_bound_fraction"], 0.5)
        self.assertAlmostEqual(result["worst_service_unit_lower_bound_fraction"], 0.0)


    def test_future_valid_time_forecast_does_not_block_historical_evaluation(self):
        result = evaluate(
            cutoff="2026-01-01T05:00:00Z",
            rows=[observation(
                "forecast", "2026-01-01T06:00:00Z", "2026-01-01T10:00:00Z",
                "AVAILABLE", observed_at="2026-01-01T04:00:00Z"
            )],
            threshold=PROFILE,
        )
        self.assertEqual(result["future_valid_time_observations_ignored"], 1)
        self.assertEqual(result["status"], "INDETERMINATE")
        self.assertEqual(result["denominator_seconds"], 5 * 3600)

    def test_expected_window_modality_mismatch_blocks(self):
        result = evaluate(windows=[window(modality="shared_tap_or_standpipe")])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(result["invalid_record_refs"])

    def test_overlapping_expected_windows_block(self):
        result = evaluate(windows=[
            window("h1", "w1", "2026-01-01T00:00:00Z", "2026-01-01T06:00:00Z"),
            window("h1", "w2", "2026-01-01T05:00:00Z", "2026-01-01T10:00:00Z"),
        ])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(any("overlapping_expected_windows" in x for x in result["invalid_record_refs"]))

    def test_missing_interval_is_unknown_not_a_known_outage(self):
        result = evaluate(threshold=PROFILE)
        self.assertEqual(result["status"], "INDETERMINATE")
        self.assertEqual(result["available_seconds"], 0)
        self.assertEqual(result["unavailable_seconds"], 0)
        self.assertEqual(result["unknown_seconds"], 10 * 3600)
        self.assertEqual(result["time_weighted_lower_bound_fraction"], 0.0)
        self.assertEqual(result["time_weighted_upper_bound_fraction"], 1.0)

    def test_splitting_adjacent_same_state_interval_is_invariant(self):
        whole = evaluate(rows=[
            observation("whole", "2026-01-01T00:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE")
        ])
        split = evaluate(rows=[
            observation("left", "2026-01-01T00:00:00Z", "2026-01-01T04:00:00Z", "AVAILABLE"),
            observation("right", "2026-01-01T04:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE"),
        ])
        for key in ("denominator_seconds", "available_seconds", "unavailable_seconds",
                    "unknown_seconds", "qualified_coverage_fraction",
                    "time_weighted_lower_bound_fraction", "time_weighted_upper_bound_fraction"):
            self.assertEqual(whole[key], split[key])

    def test_observation_order_is_permutation_invariant(self):
        rows = [
            observation("a", "2026-01-01T00:00:00Z", "2026-01-01T03:00:00Z", "AVAILABLE"),
            observation("b", "2026-01-01T03:00:00Z", "2026-01-01T07:00:00Z", "UNAVAILABLE"),
            observation("c", "2026-01-01T07:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE"),
        ]
        forward = evaluate(rows=rows)
        reverse = evaluate(rows=list(reversed(rows)))
        for key in ("status", "denominator_seconds", "available_seconds",
                    "unavailable_seconds", "unknown_seconds",
                    "time_weighted_lower_bound_fraction", "time_weighted_upper_bound_fraction"):
            self.assertEqual(forward[key], reverse[key])

    def test_qualifying_unknown_time_as_available_is_monotonic(self):
        partial = evaluate(rows=[
            observation("known", "2026-01-01T00:00:00Z", "2026-01-01T05:00:00Z", "AVAILABLE")
        ], threshold=PROFILE)
        complete = evaluate(rows=[
            observation("known", "2026-01-01T00:00:00Z", "2026-01-01T05:00:00Z", "AVAILABLE"),
            observation("new", "2026-01-01T05:00:00Z", "2026-01-01T10:00:00Z", "AVAILABLE"),
        ], threshold=PROFILE)
        self.assertGreaterEqual(complete["time_weighted_lower_bound_fraction"],
                                partial["time_weighted_lower_bound_fraction"])
        self.assertEqual(complete["time_weighted_lower_bound_fraction"], 1.0)
        self.assertEqual(complete["time_weighted_upper_bound_fraction"], 1.0)
        self.assertGreater(complete["qualified_coverage_fraction"],
                           partial["qualified_coverage_fraction"])

if __name__ == "__main__":
    unittest.main(verbosity=2)
