from __future__ import annotations

import unittest

from src.global_household_expanded import evaluate_jmp_expanded_household_water


ROUND = "SURVEY-XW-ROUND-A"
CUTOFF = "2026-12-17T00:00:00Z"
SOURCE_BINDING = {
    "profile_id": "JMP-SOURCE-v1",
    "profile_sha256": "a" * 64,
}
SURVEY_DESIGN_BINDING = {
    "profile_id": "SYNTHETIC-SURVEY-DESIGN-v1",
    "profile_sha256": "c" * 64,
}
MAPPING = {
    "profile_id": "JMP-EXPANDED-v1",
    "profile_sha256": "b" * 64,
    "xw5_scale": "FREQUENCY_5_LEVEL",
    "storage_reference_period": "MONTH",
}


def household(household_id, source="IMPROVED", code="11", source_question="W1",
              xw7="APPLICABLE", xw9="APPLICABLE", weight=1.0, size=1,
              population_weight=None):
    result = {
        "household_id": household_id,
        "source_classification": source,
        "availability_source_question": source_question,
        "availability_source_code": code,
        "xw7_applicability": xw7,
        "xw9_applicability": xw9,
        "household_weight": weight,
        "de_jure_household_size": size,
    }
    if population_weight is not None:
        result["population_weight"] = population_weight
    return result


def response(household_id, response_id=None, *,
             w5="NO_ALWAYS_SUFFICIENT",
             xw5="ALWAYS_AVAILABLE",
             xw6=None,
             xw7="HOURS_24",
             xw8=0,
             tank="YES",
             capacity=500,
             fills=1,
             storage="NO",
             period=None,
             interviewed_at="2026-12-16T12:00:00Z",
             survey_round=ROUND):
    result = {
        "response_id": response_id or f"r-{household_id}",
        "household_id": household_id,
        "survey_round_id": survey_round,
        "interviewed_at": interviewed_at,
        "w5_response": w5,
        "xw5_availability": xw5,
        "xw6_main_reason": xw6,
        "xw7_hours_band": xw7,
        "xw8_days_unavailable": xw8,
        "xw9_has_large_tank": tank,
        "xw9_capacity_litres": capacity,
        "xw9_fill_count": fills,
        "xw9_storage_insufficient": storage,
    }
    if period is not None:
        result["storage_reference_period"] = period
    return result


def evaluate(frame=None, rows=None, *, mapping=None, period="MONTH",
             weight_basis="HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE",
             cutoff=CUTOFF, roster_complete=True, source_binding=SOURCE_BINDING,
             design_binding=SURVEY_DESIGN_BINDING):
    return evaluate_jmp_expanded_household_water(
        expected_households=frame if frame is not None else [household("h1")],
        responses=rows if rows is not None else [response("h1")],
        survey_round_id=ROUND,
        weight_basis=weight_basis,
        survey_design_binding=design_binding,
        source_classification_binding=source_binding,
        response_mapping_binding=MAPPING if mapping is None else mapping,
        storage_reference_period=period,
        assessment_cutoff=cutoff,
        roster_complete=roster_complete,
    )


class GlobalHouseholdExpandedWaterTests(unittest.TestCase):
    def test_all_question_measures_are_weighted_separately(self):
        frame = [
            household("h1", weight=1, size=4, xw7="APPLICABLE", xw9="APPLICABLE"),
            household("h2", weight=2, size=3, code="14", xw7="NOT_APPLICABLE", xw9="NOT_APPLICABLE"),
            household("h3", weight=1, size=5, source="SURFACE_WATER", code="91",
                      xw7="NOT_APPLICABLE", xw9="NOT_APPLICABLE"),
        ]
        rows = [
            response("h1", w5="NO_ALWAYS_SUFFICIENT", xw5="ALWAYS_AVAILABLE",
                     xw7="HOURS_24", xw8=0, tank="YES", capacity=500, fills=1, storage="NO"),
            response("h2", w5="YES_AT_LEAST_ONCE", xw5="MOST_OF_TIME",
                     xw6="SOURCE_UNAVAILABLE", xw7=None, xw8=3,
                     tank=None, capacity=None, fills=None, storage=None),
            response("h3", w5="YES_AT_LEAST_ONCE", xw5="RARELY",
                     xw6="TOO_EXPENSIVE", xw7=None, xw8=7,
                     tank=None, capacity=None, fills=None, storage=None),
        ]
        result = evaluate(frame, rows)
        self.assertEqual(result["status"], "MEASURED_WITH_QUESTION_LEVEL_MISSINGNESS")
        self.assertEqual(result["xw5"]["weighted_denominator"], 15.0)
        self.assertEqual(result["xw5"]["category_population_weights"]["ALWAYS_AVAILABLE"], 4.0)
        self.assertEqual(result["xw5"]["category_population_weights"]["MOST_OF_TIME"], 6.0)
        self.assertEqual(result["xw6"]["weighted_denominator"], 11.0)
        self.assertEqual(result["xw6"]["category_population_weights"]["SOURCE_UNAVAILABLE"], 6.0)
        self.assertEqual(result["xw6"]["category_population_weights"]["TOO_EXPENSIVE"], 5.0)
        self.assertEqual(result["xw7"]["weighted_denominator"], 4.0)
        self.assertEqual(result["xw7"]["not_applicable_weight"], 11.0)
        self.assertEqual(result["xw8"]["eligible_weighted_denominator"], 15.0)
        self.assertAlmostEqual(result["xw8"]["weighted_mean_days_lower_bound"], 53 / 15)
        self.assertEqual(result["xw9"]["tank_presence"]["weighted_denominator"], 4.0)
        self.assertEqual(result["xw9"]["capacity_litres"]["weighted_mean_lower_bound"], 500.0)
        self.assertEqual(result["xw9"]["fill_count"]["weighted_mean_lower_bound"], 1.0)

    def test_xw5_is_not_derived_from_core_w5(self):
        result = evaluate(rows=[response("h1", w5="YES_AT_LEAST_ONCE", xw5="ALWAYS_AVAILABLE")])
        self.assertEqual(result["xw5"]["category_population_weights"]["ALWAYS_AVAILABLE"], 1.0)
        self.assertEqual(result["xw6"]["weighted_denominator"], 0.0)

    def test_binary_xw5_mapping_accepts_only_binary_scale(self):
        mapping = dict(MAPPING, xw5_scale="BINARY")
        result = evaluate(mapping=mapping, rows=[
            response("h1", xw5="NOT_ALWAYS_AVAILABLE", xw7="HOURS_24")
        ])
        self.assertIn("NOT_ALWAYS_AVAILABLE", result["xw5"]["category_counts"])

    def test_frequency_xw5_rejects_binary_not_always_response(self):
        result = evaluate(rows=[response("h1", xw5="NOT_ALWAYS_AVAILABLE")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_xw5_scale_blocks(self):
        result = evaluate(mapping=dict(MAPPING, xw5_scale="SOME_OTHER_SCALE"))
        self.assertEqual(result["status"], "BLOCKED")

    def test_storage_period_binding_mismatch_blocks(self):
        result = evaluate(mapping=dict(MAPPING, storage_reference_period="WEEK"), period="MONTH")
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw6_reason_only_applies_after_core_w5_yes(self):
        result = evaluate(rows=[response("h1", w5="NO_ALWAYS_SUFFICIENT", xw6="TOO_EXPENSIVE")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw6_dont_know_is_retained_as_unknown(self):
        result = evaluate(rows=[response("h1", w5="YES_AT_LEAST_ONCE", xw6="DONT_KNOW")])
        self.assertEqual(result["xw6"]["unknown_weight"], 1.0)
        self.assertEqual(result["xw6"]["known_response_coverage_fraction"], 0.0)

    def test_xw6_unknown_core_w5_eligibility_is_not_treated_as_not_applicable(self):
        result = evaluate(rows=[response("h1", w5="DONT_KNOW", xw6=None)])
        self.assertEqual(result["xw6"]["unknown_core_w5_eligibility_weight"], 1.0)
        self.assertEqual(result["xw6"]["not_applicable_weight_when_core_w5_not_yes"], 0.0)

    def test_xw6_is_select_one_not_multi_select(self):
        result = evaluate(rows=[response("h1", w5="YES_AT_LEAST_ONCE",
                                        xw6=["SOURCE_UNAVAILABLE", "TOO_EXPENSIVE"])])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw6_too_expensive_does_not_assert_affordability(self):
        result = evaluate(rows=[response("h1", w5="YES_AT_LEAST_ONCE", xw6="TOO_EXPENSIVE")])
        self.assertEqual(result["xw6"]["affordability_claim"], "NOT_ESTABLISHED_BY_XW6_ALONE")

    def test_xw7_not_applicable_is_separate_from_unknown(self):
        frame = [household("h1", xw7="NOT_APPLICABLE", xw9="NOT_APPLICABLE")]
        rows = [response("h1", xw7=None, tank=None, capacity=None, fills=None, storage=None)]
        result = evaluate(frame, rows)
        self.assertEqual(result["xw7"]["weighted_denominator"], 0.0)
        self.assertEqual(result["xw7"]["not_applicable_weight"], 1.0)

    def test_xw7_review_required_applicability_is_not_assumed(self):
        frame = [household("h1", xw7="REVIEW_REQUIRED", xw9="NOT_APPLICABLE")]
        rows = [response("h1", xw7=None, tank=None, capacity=None, fills=None, storage=None)]
        result = evaluate(frame, rows)
        self.assertEqual(result["xw7"]["review_required_applicability_weight"], 1.0)
        self.assertEqual(result["xw7"]["weighted_denominator"], 0.0)

    def test_xw7_answer_for_not_applicable_household_blocks(self):
        frame = [household("h1", xw7="NOT_APPLICABLE")]
        result = evaluate(frame, [response("h1", xw7="HOURS_24")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw7_ordinal_bands_are_not_converted_to_exact_hours(self):
        result = evaluate(rows=[response("h1", xw7="HOURS_18_24")])
        self.assertTrue(result["xw7"]["ordinal_categories_not_exact_hour_values"])
        self.assertIn("HOURS_18_24", result["xw7"]["category_counts"])

    def test_xw8_dont_know_98_is_unknown_not_98_days(self):
        result = evaluate(rows=[response("h1", xw8=98)])
        self.assertEqual(result["xw8"]["unknown_response_weight"], 1.0)
        self.assertEqual(result["xw8"]["known_response_weight"], 0.0)
        self.assertIsNone(result["xw8"]["weighted_mean_days_lower_bound"])

    def test_xw8_negative_or_over_31_days_blocks(self):
        for value in (-1, 32, True, "12"):
            with self.subTest(value=value):
                result = evaluate(rows=[response("h1", xw8=value)])
                self.assertEqual(result["status"], "BLOCKED")

    def test_xw8_unknown_bounds_cover_full_eligible_denominator(self):
        frame = [household("h1", size=1), household("h2", size=1)]
        rows = [response("h1", xw8=5), response("h2", xw8=98)]
        result = evaluate(frame, rows)
        self.assertEqual(result["xw8"]["eligible_weighted_denominator"], 2.0)
        self.assertAlmostEqual(result["xw8"]["weighted_mean_days_lower_bound"], 2.5)
        self.assertAlmostEqual(result["xw8"]["weighted_mean_days_upper_bound"], 18.0)

    def test_xw9_no_tank_makes_followup_variables_not_applicable(self):
        result = evaluate(rows=[response("h1", tank="NO", capacity=None, fills=None, storage=None)])
        self.assertEqual(result["xw9"]["no_large_tank_weight"], 1.0)
        self.assertEqual(result["xw9"]["capacity_litres"]["weighted_denominator"], 0.0)

    def test_xw9_capacity_9998_and_fill_98_are_unknown(self):
        result = evaluate(rows=[response("h1", tank="YES", capacity=9998, fills=98,
                                         storage="DONT_KNOW")])
        self.assertEqual(result["xw9"]["capacity_litres"]["unknown_value_weight"], 1.0)
        self.assertEqual(result["xw9"]["fill_count"]["unknown_value_weight"], 1.0)
        self.assertEqual(result["xw9"]["storage_sufficiency"]["unknown_weight"], 1.0)

    def test_xw9_period_is_bound_at_survey_round_not_per_row(self):
        result = evaluate(period="WEEK", mapping=dict(MAPPING, storage_reference_period="WEEK"),
                          rows=[response("h1", tank="YES", capacity=300, fills=2, storage="NO")])
        self.assertEqual(result["xw9"]["fill_count"]["unit"], "FILLS_PER_WEEK")

    def test_xw9_wrong_context_answer_blocks(self):
        frame = [household("h1", xw9="NOT_APPLICABLE")]
        result = evaluate(frame, [response("h1", tank="YES")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw9_review_required_context_does_not_accept_answers(self):
        frame = [household("h1", xw9="REVIEW_REQUIRED")]
        result = evaluate(frame, [response("h1", tank="YES")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw9_detail_without_tank_blocks(self):
        result = evaluate(rows=[response("h1", tank="NO", capacity=500)])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw9_capacity_zero_or_non_integer_blocks(self):
        for capacity in (0, -1, 2.5, True, "500"):
            with self.subTest(capacity=repr(capacity)):
                result = evaluate(rows=[response("h1", tank="YES", capacity=capacity)])
                self.assertEqual(result["status"], "BLOCKED")

    def test_xw9_fill_count_above_supported_code_range_blocks(self):
        result = evaluate(rows=[response("h1", tank="YES", fills=98+1)])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw9_storage_sufficiency_missing_is_unknown(self):
        result = evaluate(rows=[response("h1", tank="YES", storage=None)])
        self.assertEqual(result["xw9"]["storage_sufficiency"]["unknown_weight"], 1.0)

    def test_missing_survey_response_remains_question_level_unknown(self):
        result = evaluate(rows=[])
        self.assertEqual(result["xw5"]["category_population_weights"]["NO_RESPONSE"], 1.0)
        self.assertEqual(result["xw8"]["unknown_response_weight"], 1.0)
        self.assertEqual(result["xw9"]["tank_presence"]["category_population_weights"]["NO_RESPONSE"], 1.0)

    def test_future_interview_is_ignored_at_as_of_cutoff(self):
        result = evaluate(rows=[response("h1", interviewed_at="2026-12-18T00:00:00Z")])
        self.assertEqual(result["future_interviews_ignored"], 1)
        self.assertEqual(result["xw5"]["category_population_weights"]["NO_RESPONSE"], 1.0)

    def test_direct_population_weight_is_not_multiplied_by_household_size(self):
        frame = [household("h1", weight=99, size=8, population_weight=17)]
        result = evaluate(frame, weight_basis="DIRECT_POPULATION_WEIGHT")
        self.assertEqual(result["xw5"]["weighted_denominator"], 17.0)

    def test_duplicate_and_out_of_frame_respondents_block(self):
        frame = [household("h1")]
        rows = [response("h1", response_id="r1"), response("h1", response_id="r2")]
        self.assertEqual(evaluate(frame, rows)["status"], "BLOCKED")
        self.assertEqual(evaluate(frame, [response("outside")])["status"], "BLOCKED")

    def test_invalid_source_or_applicability_mapping_blocks(self):
        bad_frame = [household("h1", source="UNKNOWN")]
        self.assertEqual(evaluate(bad_frame)["status"], "BLOCKED")
        bad_frame = [household("h1", xw7="MAYBE")]
        self.assertEqual(evaluate(bad_frame)["status"], "BLOCKED")

    def test_incomplete_roster_is_indeterminate(self):
        result = evaluate(roster_complete=False)
        self.assertEqual(result["status"], "INDETERMINATE")

    def test_w5_and_expanded_mapping_digest_shape_are_required(self):
        result = evaluate(mapping={"profile_id": "X", "profile_sha256": "0" * 63,
                                   "xw5_scale": "FREQUENCY_5_LEVEL",
                                   "storage_reference_period": "MONTH"})
        self.assertEqual(result["status"], "BLOCKED")


    def test_xw9_dont_know_tank_presence_is_not_not_asked(self):
        result = evaluate(rows=[
            response("h1", tank="DONT_KNOW", capacity=None, fills=None, storage=None)
        ])
        self.assertEqual(result["xw9"]["dont_know_tank_presence_weight"], 1.0)
        self.assertEqual(result["xw9"]["not_asked_tank_presence_weight"], 0.0)
        self.assertEqual(result["xw9"]["no_response_tank_presence_weight"], 0.0)

    def test_xw9_not_asked_tank_presence_is_not_dont_know(self):
        result = evaluate(rows=[
            response("h1", tank="NOT_ASKED", capacity=None, fills=None, storage=None)
        ])
        self.assertEqual(result["xw9"]["not_asked_tank_presence_weight"], 1.0)
        self.assertEqual(result["xw9"]["dont_know_tank_presence_weight"], 0.0)

    def test_xw9_no_response_tank_presence_is_not_dont_know(self):
        result = evaluate(rows=[
            response("h1", tank=None, capacity=None, fills=None, storage=None)
        ])
        self.assertEqual(result["xw9"]["no_response_tank_presence_weight"], 1.0)
        self.assertEqual(result["xw9"]["dont_know_tank_presence_weight"], 0.0)

    def test_xw9_module_not_applicable_accepts_explicit_na_sentinels(self):
        frame = [household("h1", xw9="NOT_APPLICABLE")]
        result = evaluate(frame, [response(
            "h1", tank="NOT_APPLICABLE", capacity="NOT_APPLICABLE",
            fills="NOT_APPLICABLE", storage="NOT_APPLICABLE"
        )])
        self.assertEqual(result["status"], "MEASURED_WITH_QUESTION_LEVEL_MISSINGNESS")
        self.assertEqual(result["xw9"]["module_not_applicable_weight"], 1.0)

    def test_missing_or_invalid_survey_design_binding_blocks(self):
        result = evaluate(design_binding={"profile_id": "X", "profile_sha256": "0" * 63})
        self.assertEqual(result["status"], "BLOCKED")

if __name__ == "__main__":
    unittest.main(verbosity=2)
