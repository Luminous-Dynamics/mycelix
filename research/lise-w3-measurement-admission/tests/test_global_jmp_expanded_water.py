from __future__ import annotations

import unittest

from src.global_jmp_expanded_water import evaluate_jmp_expanded_household_water


ROUND = "EXPANDED-DEMO-ROUND"
CUTOFF = "2026-12-17T00:00:00Z"
BINDING = {
    "profile_id": "JMP-2018-DRINKING-WATER-SOURCE-CROSSWALK-v0.1",
    "profile_sha256": "a" * 64,
}


def household(household_id, weight=1.0, size=1, population_weight=None):
    row = {"household_id": household_id, "household_weight": weight,
           "de_jure_household_size": size}
    if population_weight is not None:
        row["population_weight"] = population_weight
    return row


def response(household_id, **values):
    row = {
        "response_id": f"r-{household_id}",
        "household_id": household_id,
        "survey_round_id": ROUND,
        "interviewed_at": "2026-12-16T12:00:00Z",
    }
    row.update(values)
    return row


def evaluate(frame=None, rows=None, *, weight_basis="HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE",
             roster_complete=True, cutoff=CUTOFF, binding=BINDING, mapping_binding=BINDING):
    return evaluate_jmp_expanded_household_water(
        expected_households=frame if frame is not None else [household("h1")],
        responses=rows if rows is not None else [response(
            "h1", w1_main_source_code="11", w5_response="NO_ALWAYS_SUFFICIENT"
        )],
        survey_round_id=ROUND,
        weight_basis=weight_basis,
        source_crosswalk_binding=binding,
        expanded_question_mapping_binding=mapping_binding,
        assessment_cutoff=cutoff,
        roster_complete=roster_complete,
    )


class GlobalJMPExpandedWaterTests(unittest.TestCase):
    def test_xw5_weighted_categories_keep_household_size_and_unknown(self):
        frame = [household("h1", 2, 4), household("h2", 1, 3), household("h3", 1, 2)]
        rows = [
            response("h1", w1_main_source_code="11", w5_response="NO_ALWAYS_SUFFICIENT",
                     xw5_availability_frequency="ALWAYS"),
            response("h2", w1_main_source_code="14", w5_response="YES_AT_LEAST_ONCE",
                     xw5_availability_frequency="SOME_OF_TIME"),
            response("h3", w1_main_source_code="21", w5_response="DONT_KNOW",
                     xw5_availability_frequency="DONT_KNOW"),
        ]
        result = evaluate(frame, rows)
        xw5 = result["question_summaries"]["xw5_availability_frequency"]
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")
        self.assertEqual(xw5["eligible_population_weight"], 13.0)
        self.assertEqual(xw5["weighted_distribution"]["ALWAYS"], 8.0)
        self.assertEqual(xw5["weighted_distribution"]["SOME_OF_TIME"], 3.0)
        self.assertEqual(xw5["dont_know_population_weight"], 2.0)

    def test_direct_population_weight_is_not_multiplied_by_household_size(self):
        frame = [household("h1", 3, 9, population_weight=17)]
        rows = [response("h1", w1_main_source_code="11", w5_response="NO_ALWAYS_SUFFICIENT",
                         xw5_availability_frequency="ALWAYS")]
        result = evaluate(frame, rows, weight_basis="DIRECT_POPULATION_WEIGHT")
        xw5 = result["question_summaries"]["xw5_availability_frequency"]
        self.assertEqual(xw5["eligible_population_weight"], 17.0)
        self.assertEqual(xw5["weighted_distribution"]["ALWAYS"], 17.0)

    def test_w4_no_collection_is_known_not_unknown_or_zero_minutes(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="14", w4_collection_minutes="NO_COLLECTION",
            w5_response="NO_ALWAYS_SUFFICIENT"
        )])
        w4 = result["question_summaries"]["w4_collection_minutes"]
        self.assertEqual(result["status"], "MEASURED")
        self.assertEqual(w4["known_response_coverage_fraction"], 1.0)
        self.assertEqual(w4["weighted_distribution"]["NO_COLLECTION"], 1.0)
        self.assertIsNone(w4["weighted_mean_among_observed"])

    def test_w4_round_trip_minutes_are_weighted_among_observed(self):
        frame = [household("h1", 2, 2), household("h2", 1, 1)]
        rows = [
            response("h1", w1_main_source_code="14", w4_collection_minutes=30),
            response("h2", w1_main_source_code="61", w4_collection_minutes=90),
        ]
        result = evaluate(frame, rows)
        w4 = result["question_summaries"]["w4_collection_minutes"]
        self.assertEqual(w4["weighted_sum"], 210.0)
        self.assertEqual(w4["weighted_mean_among_observed"], 35.0)

    def test_xw1_alternative_sources_are_multiselect_not_a_single_class(self):
        rows = [
            response("h1", w1_main_source_code="21", xw1_other_source_codes=["61", "14"]),
        ]
        result = evaluate(rows=rows)
        xw1 = result["question_summaries"]["xw1_other_source_codes"]
        self.assertEqual(xw1["weighted_source_selections"], {"14": 1.0, "61": 1.0})
        self.assertEqual(xw1["no_other_source_population_weight"], 0.0)

    def test_empty_xw1_list_means_no_other_source_and_is_known(self):
        result = evaluate(rows=[response("h1", w1_main_source_code="11", xw1_other_source_codes=[])])
        xw1 = result["question_summaries"]["xw1_other_source_codes"]
        self.assertEqual(xw1["known_response_coverage_fraction"], 1.0)
        self.assertEqual(xw1["no_other_source_population_weight"], 1.0)

    def test_xw2_collector_roles_preserve_age_gender_categories(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="14", w4_collection_minutes=20,
            xw2_collector_role="GIRL", xw3_trips_last_week=7
        )])
        self.assertEqual(result["question_summaries"]["xw2_collector_role"]["weighted_distribution"]["GIRL"], 1.0)

    def test_xw3_trips_is_weekly_trip_count_not_time_measure(self):
        frame = [household("h1", 2, 2), household("h2", 1, 1)]
        rows = [
            response("h1", w1_main_source_code="14", w4_collection_minutes=25,
                     xw2_collector_role="ADULT_WOMAN", xw3_trips_last_week=5),
            response("h2", w1_main_source_code="21", w3_source_location="ELSEWHERE",
                     w4_collection_minutes=45, xw2_collector_role="ADULT_MAN",
                     xw3_trips_last_week=9),
        ]
        result = evaluate(frame, rows)
        xw3 = result["question_summaries"]["xw3_trips_last_week"]
        self.assertEqual(xw3["weighted_sum"], 19.0)
        self.assertEqual(xw3["weighted_mean_among_observed"], 19.0 / 3.0)

    def test_xw4_piped_network_categories_are_kept_separate(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="12", xw4_piped_network_type="COMMUNITY_NETWORK"
        )])
        self.assertEqual(
            result["question_summaries"]["xw4_piped_network_type"]["weighted_distribution"],
            {"COMMUNITY_NETWORK": 1.0},
        )

    def test_xw5_dont_know_is_unknown_not_always_available(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11", xw5_availability_frequency="DONT_KNOW"
        )])
        xw5 = result["question_summaries"]["xw5_availability_frequency"]
        self.assertEqual(xw5["dont_know_population_weight"], 1.0)
        self.assertEqual(xw5["weighted_distribution"], {})
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")

    def test_xw6_cost_reason_is_distinct_and_followed_only_after_w5_yes(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="14", w5_response="YES_AT_LEAST_ONCE",
            xw6_reason_unavailable="TOO_EXPENSIVE"
        )])
        self.assertEqual(
            result["question_summaries"]["xw6_reason_unavailable"]["weighted_distribution"],
            {"TOO_EXPENSIVE": 1.0},
        )

    def test_xw6_reason_after_w5_no_blocks(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="14", w5_response="NO_ALWAYS_SUFFICIENT",
            xw6_reason_unavailable="TOO_EXPENSIVE"
        )])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw7_hours_categories_are_not_converted_to_exact_hours(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11", xw7_piped_hours_category="HOURS_12_TO_17"
        )])
        xw7 = result["question_summaries"]["xw7_piped_hours_category"]
        self.assertEqual(xw7["weighted_distribution"], {"HOURS_12_TO_17": 1.0})
        self.assertNotIn("weighted_mean_among_observed", xw7)

    def test_xw8_days_unavailable_uses_valid_numeric_weighted_mean(self):
        frame = [household("h1", 2, 2), household("h2", 1, 1)]
        rows = [
            response("h1", w1_main_source_code="14", xw8_days_unavailable=3),
            response("h2", w1_main_source_code="61", xw8_days_unavailable=6),
        ]
        result = evaluate(frame, rows)
        xw8 = result["question_summaries"]["xw8_days_unavailable"]
        self.assertAlmostEqual(xw8["weighted_mean_among_observed"], 4.0)

    def test_xw9_large_tank_no_makes_tank_subfields_not_applicable(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11", xw9_large_tank_present="NO"
        )])
        self.assertEqual(
            result["question_summaries"]["xw9_capacity_litres"]["not_applicable_population_weight"],
            1.0,
        )

    def test_xw9_fill_count_requires_week_or_month_reference_period(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11", xw9_large_tank_present="YES",
            xw9_fill_count=3
        )])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw9_storage_sufficiency_is_separate_from_source_availability(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11", xw9_large_tank_present="YES",
            xw9_capacity_litres=5000, xw9_fill_count=2,
            xw9_fill_period="LAST_WEEK",
            xw9_storage_insufficiency="YES_AT_LEAST_ONCE"
        )])
        self.assertEqual(
            result["question_summaries"]["xw9_storage_insufficiency"]["weighted_distribution"],
            {"YES_AT_LEAST_ONCE": 1.0},
        )

    def test_xw10_container_observation_is_its_own_category(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11",
            xw10_small_container_status="STORED_UNCOVERED"
        )])
        self.assertEqual(
            result["question_summaries"]["xw10_small_container_status"]["weighted_distribution"],
            {"STORED_UNCOVERED": 1.0},
        )

    def test_xw11_wet_and_dry_sources_are_separate(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11",
            xw11_wet_source_code="51", xw11_dry_source_code="61"
        )])
        self.assertEqual(result["question_summaries"]["xw11_wet_source_code"]["weighted_distribution"], {"51": 1.0})
        self.assertEqual(result["question_summaries"]["xw11_dry_source_code"]["weighted_distribution"], {"61": 1.0})

    def test_on_premises_piped_source_skips_w3_and_w4(self):
        result = evaluate(rows=[response("h1", w1_main_source_code="11")])
        self.assertEqual(result["question_summaries"]["w3_source_location"]["not_applicable_population_weight"], 1.0)
        self.assertEqual(result["question_summaries"]["w4_collection_minutes"]["not_applicable_population_weight"], 1.0)

    def test_piped_to_neighbour_skips_w3_but_keeps_w4(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="13", w4_collection_minutes=15
        )])
        self.assertEqual(result["question_summaries"]["w3_source_location"]["not_applicable_population_weight"], 1.0)
        self.assertEqual(result["question_summaries"]["w4_collection_minutes"]["weighted_mean_among_observed"], 15.0)

    def test_borehole_elsewhere_uses_w3_then_w4(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="21", w3_source_location="ELSEWHERE",
            w4_collection_minutes=35
        )])
        self.assertEqual(result["question_summaries"]["w4_collection_minutes"]["weighted_mean_among_observed"], 35.0)

    def test_borehole_in_own_yard_skips_w4(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="21", w3_source_location="IN_YARD_OR_PLOT"
        )])
        self.assertEqual(result["question_summaries"]["w4_collection_minutes"]["not_applicable_population_weight"], 1.0)

    def test_invalid_source_skip_combination_blocks(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11", w3_source_location="IN_DWELLING"
        )])
        self.assertEqual(result["status"], "BLOCKED")

    def test_packaged_water_uses_secondary_source_for_network_questions(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="81", w2_secondary_source_code="14",
            xw4_piped_network_type="UTILITY_NETWORK"
        )])
        self.assertEqual(
            result["question_summaries"]["xw4_piped_network_type"]["weighted_distribution"],
            {"UTILITY_NETWORK": 1.0},
        )

    def test_w2_secondary_source_cannot_appear_for_non_packaged_main_source(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11", w2_secondary_source_code="14"
        )])
        self.assertEqual(result["status"], "BLOCKED")

    def test_missing_response_rows_are_retained_as_no_response(self):
        result = evaluate(
            frame=[household("h1"), household("h2")],
            rows=[response("h1", w1_main_source_code="11", xw5_availability_frequency="ALWAYS")]
        )
        self.assertEqual(result["missing_response_household_ids"], ["h2"])
        self.assertEqual(
            result["question_summaries"]["xw5_availability_frequency"]["no_response_population_weight"],
            1.0,
        )
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")

    def test_future_interview_is_ignored_in_as_of_summary(self):
        result = evaluate(rows=[response(
            "h1", interviewed_at="2026-12-18T00:00:00Z",
            w1_main_source_code="11", xw5_availability_frequency="ALWAYS"
        )])
        self.assertEqual(result["future_interviews_ignored"], 1)
        self.assertEqual(
            result["question_summaries"]["xw5_availability_frequency"]["no_response_population_weight"],
            1.0,
        )
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")

    def test_duplicate_household_responses_block(self):
        result = evaluate(rows=[
            response("h1", w1_main_source_code="11"),
            response("h1", response_id="r2", w1_main_source_code="11"),
        ])
        self.assertEqual(result["status"], "BLOCKED")

    def test_out_of_frame_response_blocks(self):
        result = evaluate(rows=[response("outside", w1_main_source_code="11")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_non_finite_and_boolean_weights_block(self):
        for bad in (True, 0, -1, float("nan"), float("inf"), "2"):
            with self.subTest(weight=repr(bad)):
                result = evaluate(frame=[household("h1", weight=bad)])
                self.assertEqual(result["status"], "BLOCKED")

    def test_incomplete_roster_is_indeterminate(self):
        result = evaluate(roster_complete=False)
        self.assertEqual(result["status"], "INDETERMINATE")

    def test_invalid_source_profile_digest_blocks(self):
        result = evaluate(binding={"profile_id": "x", "profile_sha256": "0" * 63})
        self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_question_mapping_digest_blocks(self):
        result = evaluate(mapping_binding={"profile_id": "x", "profile_sha256": "0" * 63})
        self.assertEqual(result["status"], "BLOCKED")

    def test_no_composite_score_is_produced(self):
        result = evaluate()
        self.assertNotIn("composite_score", result)
        self.assertNotIn("global_sufficiency_pass", result)


    def test_packaged_secondary_source_may_also_be_an_additional_drinking_source(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="81", w2_secondary_source_code="14",
            xw1_other_source_codes=["14", "61"]
        )])
        self.assertNotEqual(result["status"], "BLOCKED")
        self.assertEqual(
            result["question_summaries"]["xw1_other_source_codes"]["weighted_source_selections"],
            {"14": 1.0, "61": 1.0},
        )

    def test_xw7_is_not_applicable_for_known_non_piped_source(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="21", w3_source_location="ELSEWHERE",
            w4_collection_minutes=30
        )])
        self.assertEqual(
            result["question_summaries"]["xw7_piped_hours_category"]["not_applicable_population_weight"],
            1.0,
        )

    def test_xw7_substantive_response_for_non_piped_source_blocks(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="21", w3_source_location="ELSEWHERE",
            w4_collection_minutes=30, xw7_piped_hours_category="HOURS_24"
        )])
        self.assertEqual(result["status"], "BLOCKED")

    def test_dont_know_is_not_accepted_for_structurally_skipped_w3(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11", w3_source_location="DONT_KNOW"
        )])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw9_refill_counts_are_never_pooled_across_periods(self):
        frame = [household("h1", 2, 2), household("h2", 1, 1)]
        rows = [
            response("h1", w1_main_source_code="11", xw9_large_tank_present="YES",
                     xw9_capacity_litres=5000, xw9_fill_count=2,
                     xw9_fill_period="LAST_WEEK"),
            response("h2", w1_main_source_code="11", xw9_large_tank_present="YES",
                     xw9_capacity_litres=1000, xw9_fill_count=4,
                     xw9_fill_period="LAST_MONTH"),
        ]
        result = evaluate(frame, rows)
        summary = result["question_summaries"]["xw9_fill_count"]
        self.assertNotIn("weighted_mean_among_observed", summary)
        self.assertNotIn("weighted_sum", summary)
        self.assertNotIn("observed_min", summary)
        self.assertNotIn("observed_max", summary)
        self.assertEqual(summary["weighted_means_by_reference_period"]["LAST_WEEK"]["weighted_mean"], 2.0)
        self.assertEqual(summary["weighted_means_by_reference_period"]["LAST_MONTH"]["weighted_mean"], 4.0)


    def test_xw13_treatment_xw14_methods_and_xw15_acceptability_are_separate(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="14",
            xw13_household_treatment="YES",
            xw14_treatment_methods=["BLEACH_CHLORINE", "WATER_FILTER"],
            xw15_acceptability="UNACCEPTABLE_TASTE",
        )])
        self.assertEqual(
            result["question_summaries"]["xw13_household_treatment"]["weighted_distribution"],
            {"YES": 1.0},
        )
        self.assertEqual(
            result["question_summaries"]["xw14_treatment_methods"]["weighted_selections"],
            {"BLEACH_CHLORINE": 1.0, "WATER_FILTER": 1.0},
        )
        self.assertEqual(
            result["question_summaries"]["xw15_acceptability"]["weighted_distribution"],
            {"UNACCEPTABLE_TASTE": 1.0},
        )

    def test_xw13_not_asked_keeps_xw14_out_of_sample(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11",
            xw13_household_treatment="NOT_ASKED",
            xw14_treatment_methods="NOT_ASKED",
            xw15_acceptability="ACCEPTABLE",
        )])
        self.assertEqual(
            result["question_summaries"]["xw13_household_treatment"]["not_asked_population_weight"], 1.0
        )
        self.assertEqual(
            result["question_summaries"]["xw14_treatment_methods"]["not_applicable_population_weight"], 1.0
        )
        self.assertEqual(
            result["question_summaries"]["xw15_acceptability"]["weighted_distribution"], {"ACCEPTABLE": 1.0}
        )

    def test_xw14_treatment_method_is_invalid_when_xw13_says_no(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11",
            xw13_household_treatment="NO",
            xw14_treatment_methods=["BOIL"],
        )])
        self.assertEqual(result["status"], "BLOCKED")

    def test_xw14_dont_know_after_xw13_yes_remains_unknown(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11",
            xw13_household_treatment="YES",
            xw14_treatment_methods="DONT_KNOW",
        )])
        self.assertEqual(
            result["question_summaries"]["xw14_treatment_methods"]["dont_know_population_weight"], 1.0
        )
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")

    def test_xw15_acceptability_dont_know_is_not_lab_unknown_or_quality_pass(self):
        result = evaluate(rows=[response(
            "h1", w1_main_source_code="11", xw15_acceptability="DONT_KNOW"
        )])
        summary = result["question_summaries"]["xw15_acceptability"]
        self.assertEqual(summary["dont_know_population_weight"], 1.0)
        self.assertEqual(summary["weighted_distribution"], {})

if __name__ == "__main__":
    unittest.main(verbosity=2)
