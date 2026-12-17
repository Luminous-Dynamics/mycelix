from __future__ import annotations

import math
import unittest

from src.global_household_w5 import evaluate_jmp_w5_household_sufficiency


CUTOFF = "2026-12-17T00:00:00Z"
ROUND = "SURVEY-ROUND-2026-A"
BINDING = {"profile_id": "TEST-PROFILE-v1", "profile_sha256": "a" * 64}


def household(household_id, source="IMPROVED", weight=1.0, size=1,
              population_weight=None):
    row = {
        "household_id": household_id,
        "source_classification": source,
        "household_weight": weight,
        "de_jure_household_size": size,
    }
    if population_weight is not None:
        row["population_weight"] = population_weight
    return row


def response(household_id, answer="NO_ALWAYS_SUFFICIENT", response_id=None,
             interviewed_at="2026-12-16T12:00:00Z", survey_round=ROUND):
    return {
        "response_id": response_id or f"r-{household_id}",
        "household_id": household_id,
        "survey_round_id": survey_round,
        "interviewed_at": interviewed_at,
        "w5_response": answer,
    }


def evaluate(frame=None, rows=None, *, weight_basis="HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE",
             cutoff=CUTOFF, roster_complete=True, design=BINDING,
             source_binding=BINDING, response_binding=BINDING):
    return evaluate_jmp_w5_household_sufficiency(
        expected_households=frame if frame is not None else [household("h1")],
        responses=rows if rows is not None else [response("h1")],
        survey_round_id=ROUND,
        weight_basis=weight_basis,
        survey_design_binding=design,
        source_classification_binding=source_binding,
        response_mapping_binding=response_binding,
        assessment_cutoff=cutoff,
        roster_complete=roster_complete,
    )


class GlobalHouseholdW5Tests(unittest.TestCase):
    def test_household_weight_times_de_jure_size_is_population_weight(self):
        frame = [
            household("h1", weight=2.0, size=4),
            household("h2", weight=1.0, size=3),
            household("h3", source="UNIMPROVED", weight=7.0, size=2),
        ]
        rows = [
            response("h1", "NO_ALWAYS_SUFFICIENT"),
            response("h2", "YES_AT_LEAST_ONCE"),
            response("h3", "NO_ALWAYS_SUFFICIENT"),
        ]
        result = evaluate(frame, rows)
        self.assertEqual(result["status"], "MEASURED")
        self.assertEqual(result["improved_population_weight_denominator"], 11.0)
        self.assertEqual(result["sufficient_population_weight"], 8.0)
        self.assertEqual(result["known_insufficient_population_weight"], 3.0)
        self.assertEqual(result["lower_bound_sufficient_share"], 8.0 / 11.0)
        self.assertEqual(result["upper_bound_sufficient_share"], 8.0 / 11.0)
        self.assertEqual(result["non_improved_source_household_count"], 1)
        self.assertAlmostEqual(result["kish_effective_sample_size"], 121.0 / 73.0)

    def test_direct_population_weight_is_not_multiplied_by_household_size(self):
        frame = [household("h1", weight=2.0, size=8, population_weight=13.0)]
        result = evaluate(frame, weight_basis="DIRECT_POPULATION_WEIGHT")
        self.assertEqual(result["improved_population_weight_denominator"], 13.0)
        self.assertEqual(result["sufficient_population_weight"], 13.0)

    def test_dont_know_remains_unknown_in_weighted_denominator(self):
        frame = [household("h1", weight=2, size=2), household("h2", weight=1, size=2)]
        rows = [response("h1", "NO_ALWAYS_SUFFICIENT"), response("h2", "DONT_KNOW")]
        result = evaluate(frame, rows)
        self.assertEqual(result["status"], "MEASURED_WITH_UNCERTAINTY")
        self.assertEqual(result["improved_population_weight_denominator"], 6.0)
        self.assertEqual(result["sufficient_population_weight"], 4.0)
        self.assertEqual(result["unknown_response_population_weight"], 2.0)
        self.assertAlmostEqual(result["lower_bound_sufficient_share"], 4 / 6)
        self.assertEqual(result["upper_bound_sufficient_share"], 1.0)

    def test_missing_response_row_remains_unknown(self):
        frame = [household("h1"), household("h2", weight=2)]
        result = evaluate(frame, [response("h1")])
        self.assertEqual(result["response_counts"]["NO_RESPONSE"], 1)
        self.assertEqual(result["unknown_response_population_weight"], 2.0)
        self.assertEqual(result["missing_response_household_ids"], ["h2"])
        self.assertEqual(result["status"], "MEASURED_WITH_UNCERTAINTY")

    def test_not_asked_and_refused_remain_unknown(self):
        frame = [household("h1"), household("h2"), household("h3")]
        rows = [
            response("h1", "NOT_ASKED"),
            response("h2", "REFUSED"),
            response("h3", "NO_RESPONSE"),
        ]
        result = evaluate(frame, rows)
        self.assertEqual(result["unknown_response_population_weight"], 3.0)
        self.assertEqual(result["status"], "MEASURED_WITH_UNCERTAINTY")

    def test_non_improved_sources_are_excluded_from_w5_denominator(self):
        frame = [
            household("h1", "IMPROVED", weight=1, size=2),
            household("h2", "UNIMPROVED", weight=10, size=5),
            household("h3", "SURFACE_WATER", weight=20, size=4),
        ]
        result = evaluate(frame, [
            response("h1", "NO_ALWAYS_SUFFICIENT"),
            response("h2", "YES_AT_LEAST_ONCE"),
            response("h3", "YES_AT_LEAST_ONCE"),
        ])
        self.assertEqual(result["improved_population_weight_denominator"], 2.0)
        self.assertEqual(result["known_insufficient_population_weight"], 0.0)
        self.assertEqual(result["non_improved_source_household_count"], 2)

    def test_future_interview_is_ignored_and_counted_as_no_response(self):
        frame = [household("h1", weight=3, size=2)]
        rows = [response("h1", "NO_ALWAYS_SUFFICIENT",
                         interviewed_at="2026-12-18T00:00:00Z")]
        result = evaluate(frame, rows)
        self.assertEqual(result["future_interviews_ignored"], 1)
        self.assertEqual(result["response_counts"]["NO_RESPONSE"], 1)
        self.assertEqual(result["unknown_response_population_weight"], 6.0)
        self.assertEqual(result["status"], "MEASURED_WITH_UNCERTAINTY")

    def test_incomplete_roster_prevents_complete_result(self):
        result = evaluate(roster_complete=False)
        self.assertEqual(result["status"], "INDETERMINATE")

    def test_no_improved_source_households_is_indeterminate(self):
        result = evaluate([household("h1", "UNIMPROVED")],
                          [response("h1", "NO_ALWAYS_SUFFICIENT")])
        self.assertEqual(result["status"], "INDETERMINATE")
        self.assertIsNone(result["lower_bound_sufficient_share"])

    def test_duplicate_expected_household_id_blocks(self):
        result = evaluate([household("h1"), household("h1")])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(any("duplicate_household_id" in x for x in result["invalid_record_refs"]))

    def test_non_object_frame_row_blocks(self):
        result = evaluate([household("h1"), None])
        self.assertEqual(result["status"], "BLOCKED")

    def test_unknown_source_classification_blocks(self):
        result = evaluate([household("h1", "UNKNOWN")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_household_weight_blocks(self):
        for bad in (True, "1.0", 0, -1, float("nan"), float("inf"), 10 ** 10000):
            with self.subTest(weight=type(bad).__name__):
                result = evaluate([household("h1", weight=bad)])
                self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_household_size_blocks(self):
        for bad in (True, 0, -1, 2.0, "2", 10 ** 10000):
            with self.subTest(size=repr(bad)):
                result = evaluate([household("h1", size=bad)])
                self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_direct_population_weight_blocks(self):
        for bad in (True, "12", 0, float("nan"), float("inf")):
            with self.subTest(weight=repr(bad)):
                result = evaluate([household("h1", population_weight=bad)],
                                  weight_basis="DIRECT_POPULATION_WEIGHT")
                self.assertEqual(result["status"], "BLOCKED")

    def test_boolean_or_unknown_weight_basis_blocks(self):
        for bad in (True, "HOUSEHOLD", None, ["DIRECT_POPULATION_WEIGHT"]):
            with self.subTest(weight_basis=repr(bad)):
                result = evaluate(weight_basis=bad)
                self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_assessment_cutoff_blocks(self):
        for bad in ("2026-12-17T00:00:00", "not-a-date", None):
            with self.subTest(cutoff=repr(bad)):
                result = evaluate(cutoff=bad)
                self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_profile_binding_blocks(self):
        bad = {"profile_id": "X", "profile_sha256": "0" * 63}
        result = evaluate(design=bad)
        self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_response_mapping_blocks(self):
        bad = {"profile_id": "X"}
        result = evaluate(response_binding=bad)
        self.assertEqual(result["status"], "BLOCKED")

    def test_unexpected_response_household_blocks(self):
        result = evaluate([household("h1")], [response("outside-frame")])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["unexpected_response_household_ids"], ["outside-frame"])

    def test_duplicate_response_for_household_blocks(self):
        result = evaluate([household("h1")], [response("h1"), response("h1", response_id="r2")])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["duplicate_response_household_ids"], ["h1"])

    def test_duplicate_response_id_blocks(self):
        rows = [response("h1", response_id="same"), response("h1", response_id="same")]
        result = evaluate([household("h1")], rows)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(any("duplicate_response_id" in x for x in result["invalid_record_refs"]))

    def test_survey_round_mismatch_blocks(self):
        result = evaluate(rows=[response("h1", survey_round="OTHER-ROUND")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_non_object_response_blocks(self):
        result = evaluate([household("h1")], [None])
        self.assertEqual(result["status"], "BLOCKED")

    def test_kish_effective_sample_size_is_not_design_variance(self):
        result = evaluate([household("h1", weight=2, size=3), household("h2", weight=1, size=2)],
                          [response("h1"), response("h2")])
        self.assertEqual(result["design_variance_status"], "NOT_ESTIMATED")
        self.assertIsNone(result["confidence_interval"])
        self.assertAlmostEqual(result["kish_effective_sample_size"], (8 ** 2) / (6 ** 2 + 2 ** 2))


    def test_non_finite_aggregate_population_weight_blocks_before_ratio(self):
        frame = [
            household("h1", weight=1e308, size=1),
            household("h2", weight=1e308, size=1),
        ]
        rows = [response("h1"), response("h2")]
        result = evaluate(frame, rows)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(any("denominator is non-finite" in x for x in result["input_errors"]))

if __name__ == "__main__":
    unittest.main(verbosity=2)
