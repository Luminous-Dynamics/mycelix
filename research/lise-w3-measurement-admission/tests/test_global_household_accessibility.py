from __future__ import annotations

import unittest

from src.global_household_accessibility import evaluate_jmp_w3_w4_household_accessibility


ROUND = "DEMO-ROUND-A"
CUTOFF = "2026-12-17T00:00:00Z"
DESIGN_BINDING = {"profile_id": "DESIGN-v1", "profile_sha256": "a" * 64}
SOURCE_BINDING = {"profile_id": "SOURCE-v1", "profile_sha256": "b" * 64}
FLOW_W1 = {
    "11": "SKIP_W3_W4_TO_W5", "12": "SKIP_W3_W4_TO_W5",
    "13": "ASK_W4_ONLY", "14": "ASK_W4_ONLY",
    "21": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "31": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "32": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "41": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "42": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "51": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "61": "ASK_W4_ONLY", "62": "ASK_W4_ONLY",
    "72": "ASK_W4_ONLY",
    "81": "ROUTE_TO_W2_SECONDARY_SOURCE", "82": "ROUTE_TO_W2_SECONDARY_SOURCE",
    "91": "ASK_W4_ONLY",
    "96": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
}
FLOW_W2 = {
    "11": "SKIP_W3_W4_TO_W5", "12": "SKIP_W3_W4_TO_W5",
    "13": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "14": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "21": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "31": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "32": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "41": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "42": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "51": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
    "61": "ASK_W4_ONLY", "62": "ASK_W4_ONLY",
    "72": "ASK_W4_ONLY", "81": "SKIP_W3_W4_TO_W5",
    "82": "SKIP_W3_W4_TO_W5", "91": "ASK_W4_ONLY",
    "96": "ASK_W3_THEN_W4_IF_W3_ELSEWHERE",
}
SKIP_BINDING = {
    "profile_id": "JMP-W3-W4-MAP-v1",
    "profile_sha256": "c" * 64,
    "w4_max_minutes": 999,
    "source_code_paths": (
        [{"source_question": "W1", "code": code, "flow": flow} for code, flow in FLOW_W1.items()]
        + [{"source_question": "W2", "code": code, "flow": flow} for code, flow in FLOW_W2.items()]
    ),
}


def household(household_id, code="14", source="IMPROVED", weight=1, size=1,
              population_weight=None, question="W2"):
    row = {
        "household_id": household_id,
        "availability_source_question": question,
        "availability_source_code": code,
        "source_classification": source,
        "household_weight": weight,
        "de_jure_household_size": size,
    }
    if population_weight is not None:
        row["population_weight"] = population_weight
    return row


def response(household_id, response_id=None, *, w3=None, w4=None, minutes=None,
             interviewed_at="2026-12-16T12:00:00Z", survey_round=ROUND):
    row = {
        "response_id": response_id or f"r-{household_id}",
        "household_id": household_id,
        "survey_round_id": survey_round,
        "interviewed_at": interviewed_at,
    }
    if w3 is not None:
        row["w3_location"] = w3
    if w4 is not None:
        row["w4_response"] = w4
    if minutes is not None:
        row["w4_minutes"] = minutes
    return row


def evaluate(frame=None, rows=None, *, weight_basis="HOUSEHOLD_WEIGHT_X_DE_JURE_SIZE",
             cutoff=CUTOFF, roster_complete=True, design=DESIGN_BINDING,
             source_binding=SOURCE_BINDING, skip_binding=SKIP_BINDING):
    return evaluate_jmp_w3_w4_household_accessibility(
        expected_households=frame if frame is not None else [household("h1")],
        responses=rows if rows is not None else [response("h1", w3="ELSEWHERE", w4="MINUTES", minutes=12)],
        survey_round_id=ROUND,
        weight_basis=weight_basis,
        survey_design_binding=design,
        source_crosswalk_binding=source_binding,
        source_skip_mapping_binding=skip_binding,
        assessment_cutoff=cutoff,
        roster_complete=roster_complete,
    )


class GlobalHouseholdAccessibilityTests(unittest.TestCase):
    def test_w1_and_w2_source_skip_paths_remain_distinct(self):
        frame = [
            household("h1", "11", weight=1, size=4, question="W1"),
            household("h2", "14", weight=2, size=3, question="W1"),
            household("h3", "61", weight=1, size=5, question="W1"),
            household("h4", "81", weight=1, size=2, question="W1"),
        ]
        rows = [
            response("h2", w4="MINUTES", minutes=25),
            response("h3", w4="MEMBERS_DO_NOT_COLLECT"),
        ]
        result = evaluate(frame, rows)
        self.assertEqual(result["status"], "MEASURED")
        self.assertEqual(result["source_question_scope"], "W1")
        self.assertEqual(result["source_question_scope_label"], "MAIN_DRINKING_WATER_SOURCE")
        self.assertEqual(result["source_category_on_premises_weight"], 4.0)
        self.assertEqual(result["on_premises_by_w3_weight"], 0.0)
        self.assertEqual(result["off_premises_by_w3_weight"], 0.0)
        self.assertEqual(result["w2_secondary_source_required_weight"], 2.0)
        self.assertEqual(result["not_established_by_w3_skip_weight"], 13.0)
        self.assertEqual(result["on_premises"]["population_weight_denominator"], 17.0)
        self.assertAlmostEqual(result["on_premises"]["lower_bound_population_share"], 4 / 17)
        self.assertAlmostEqual(result["on_premises"]["upper_bound_population_share"], 1.0)
        self.assertEqual(result["w3"]["eligible_weighted_denominator"], 0.0)
        self.assertEqual(result["w4"]["eligible_weighted_denominator"], 11.0)
        self.assertEqual(result["w4"]["members_do_not_collect_weight"], 5.0)
        self.assertEqual(result["w4"]["numeric_minute_denominator"], 6.0)
        self.assertEqual(result["w4"]["weighted_mean_round_trip_minutes_lower_bound"], 25.0)

def test_w3_own_dwelling_establishes_on_premises_and_skips_w4(self):
        result = evaluate(rows=[response("h1", w3="IN_OWN_DWELLING")])
        self.assertEqual(result["on_premises_by_w3_weight"], 1.0)
        self.assertEqual(result["w4"]["not_applicable_after_W3_on_premises_weight"], 1.0)
        self.assertEqual(result["w4"]["eligible_weighted_denominator"], 0.0)

    def test_w3_own_yard_plot_establishes_on_premises(self):
        result = evaluate(rows=[response("h1", w3="IN_OWN_YARD_PLOT")])
        self.assertEqual(result["on_premises_by_w3_weight"], 1.0)
        self.assertEqual(result["off_premises_by_w3_weight"], 0.0)

    def test_w3_elsewhere_establishes_off_premises(self):
        result = evaluate(rows=[response("h1", w3="ELSEWHERE", w4="DONT_KNOW")])
        self.assertEqual(result["off_premises_by_w3_weight"], 1.0)
        self.assertEqual(result["w4"]["unknown_minutes_weight"], 1.0)

    def test_w3_missing_retained_and_w4_eligibility_unknown(self):
        result = evaluate(rows=[])
        self.assertEqual(result["w3"]["category_population_weights"]["NO_RESPONSE"], 1.0)
        self.assertEqual(result["unknown_w3_weight"], 1.0)
        self.assertEqual(result["w4"]["eligibility_unknown_after_missing_W3_weight"], 1.0)
        self.assertEqual(result["on_premises"]["lower_bound_population_share"], 0.0)
        self.assertEqual(result["on_premises"]["upper_bound_population_share"], 1.0)

    def test_w3_response_for_code_11_instrument_skip_blocks(self):
        result = evaluate([household("h1", "11")], [response("h1", w3="IN_OWN_DWELLING")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_w4_response_for_code_11_instrument_skip_blocks(self):
        result = evaluate([household("h1", "11")], [response("h1", w4="MEMBERS_DO_NOT_COLLECT")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_w3_or_w4_response_for_code_81_w5_skip_path_blocks(self):
        frame = [household("h1", "81")]
        self.assertEqual(evaluate(frame, [response("h1", w3="ELSEWHERE")])["status"], "BLOCKED")
        self.assertEqual(evaluate(frame, [response("h1", w4="DONT_KNOW")])["status"], "BLOCKED")

    def test_w3_response_for_w4_only_code_blocks(self):
        result = evaluate([household("h1", "61")], [response("h1", w3="ELSEWHERE", w4="DONT_KNOW")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_w4_only_path_does_not_infer_on_premises(self):
        result = evaluate([household("h1", "61")], [response("h1", w4="MINUTES", minutes=10)])
        self.assertEqual(result["not_established_by_w3_skip_weight"], 1.0)
        self.assertEqual(result["on_premises"]["lower_bound_population_share"], 0.0)
        self.assertEqual(result["on_premises"]["upper_bound_population_share"], 1.0)

    def test_members_do_not_collect_is_not_zero_minutes(self):
        result = evaluate(rows=[response("h1", w3="ELSEWHERE", w4="MEMBERS_DO_NOT_COLLECT")])
        self.assertTrue(result["w4"]["members_do_not_collect_is_not_zero_minutes"])
        self.assertEqual(result["w4"]["members_do_not_collect_weight"], 1.0)
        self.assertEqual(result["w4"]["numeric_minute_denominator"], 0.0)
        self.assertIsNone(result["w4"]["weighted_mean_round_trip_minutes_lower_bound"])

    def test_dont_know_998_is_not_998_minutes(self):
        result = evaluate(rows=[response("h1", w3="ELSEWHERE", w4="DONT_KNOW")])
        self.assertEqual(result["w4"]["unknown_minutes_weight"], 1.0)
        self.assertIsNone(result["w4"]["weighted_mean_round_trip_minutes_lower_bound"])

    def test_w4_missing_after_elsewhere_is_no_response_not_zero(self):
        result = evaluate(rows=[response("h1", w3="ELSEWHERE")])
        self.assertEqual(result["w4"]["category_population_weights"]["NO_RESPONSE"], 1.0)
        self.assertEqual(result["w4"]["unknown_minutes_weight"], 1.0)
        self.assertEqual(result["w4"]["weighted_mean_round_trip_minutes_lower_bound"], 0.0)

    def test_w4_round_trip_numeric_mean_is_reported_in_minutes(self):
        result = evaluate(rows=[response("h1", w3="ELSEWHERE", w4="MINUTES", minutes=25)])
        self.assertEqual(result["w4"]["weighted_mean_round_trip_minutes_lower_bound"], 25.0)
        self.assertEqual(result["w4"]["unit"], "MINUTES_PER_SINGLE_ROUND_TRIP_INCLUDING_QUEUE")

    def test_invalid_w4_minute_values_block(self):
        for value in (0, 998, 1000, -1, 2.5, True, "25"):
            with self.subTest(minutes=repr(value)):
                result = evaluate(rows=[response("h1", w3="ELSEWHERE", w4="MINUTES", minutes=value)])
                self.assertEqual(result["status"], "BLOCKED")

    def test_w4_minutes_with_non_minutes_state_blocks(self):
        for state in ("DONT_KNOW", "MEMBERS_DO_NOT_COLLECT", "NOT_ASKED", "NOT_APPLICABLE"):
            with self.subTest(state=state):
                result = evaluate(rows=[response("h1", w3="ELSEWHERE", w4=state, minutes=12)])
                self.assertEqual(result["status"], "BLOCKED")

    def test_w4_unknown_state_blocks(self):
        result = evaluate(rows=[response("h1", w3="ELSEWHERE", w4="UNKNOWN")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_w4_answer_after_w3_on_premises_blocks(self):
        result = evaluate(rows=[response("h1", w3="IN_OWN_YARD_PLOT", w4="MINUTES", minutes=12)])
        self.assertEqual(result["status"], "BLOCKED")

    def test_w4_is_asked_for_w4_only_source_without_w3(self):
        result = evaluate([household("h1", "72")], [response("h1", w4="MINUTES", minutes=8)])
        self.assertEqual(result["w4"]["eligible_weighted_denominator"], 1.0)
        self.assertEqual(result["w3"]["eligible_weighted_denominator"], 0.0)

    def test_missing_response_for_w4_only_path_is_unknown(self):
        result = evaluate([household("h1", "91")], [])
        self.assertEqual(result["w4"]["category_population_weights"]["NO_RESPONSE"], 1.0)

    def test_future_interview_is_ignored(self):
        result = evaluate(rows=[response("h1", w3="ELSEWHERE", w4="MINUTES", minutes=5,
                                         interviewed_at="2026-12-18T00:00:00Z")])
        self.assertEqual(result["future_interviews_ignored"], 1)
        self.assertEqual(result["w3"]["category_population_weights"]["NO_RESPONSE"], 1.0)

    def test_direct_population_weight_is_not_multiplied_by_household_size(self):
        result = evaluate(
            [household("h1", "14", weight=99, size=8, population_weight=17)],
            [response("h1", w3="ELSEWHERE", w4="MINUTES", minutes=8)],
            weight_basis="DIRECT_POPULATION_WEIGHT"
        )
        self.assertEqual(result["w4"]["eligible_weighted_denominator"], 17.0)

    def test_duplicate_and_out_of_frame_response_blocks(self):
        frame=[household("h1")]
        self.assertEqual(evaluate(frame,[response("h1",response_id="r1"),response("h1",response_id="r2")])["status"],"BLOCKED")
        self.assertEqual(evaluate(frame,[response("outside")])["status"],"BLOCKED")

    def test_invalid_or_duplicate_expected_ids_block(self):
        self.assertEqual(evaluate([household("h1"),household("h1")])["status"],"BLOCKED")
        self.assertEqual(evaluate([None])["status"],"BLOCKED")

    def test_malformed_profile_bindings_block(self):
        self.assertEqual(evaluate(design={"profile_id":"X","profile_sha256":"0"*63})["status"],"BLOCKED")
        self.assertEqual(evaluate(source_binding={"profile_id":"X"})["status"],"BLOCKED")
        self.assertEqual(evaluate(skip_binding={"profile_id":"X","profile_sha256":"c"*64})["status"],"BLOCKED")

    def test_unknown_source_code_or_invalid_skip_flow_blocks(self):
        self.assertEqual(evaluate([household("h1","99")])["status"],"BLOCKED")
        bad=dict(SKIP_BINDING)
        bad["source_code_paths"]=[dict(item) for item in SKIP_BINDING["source_code_paths"]]
        next(item for item in bad["source_code_paths"] if item["source_question"]=="W2" and item["code"]=="14")["flow"]="MAGIC"
        self.assertEqual(evaluate(skip_binding=bad)["status"],"BLOCKED")

    def test_incomplete_roster_is_indeterminate(self):
        result=evaluate(roster_complete=False)
        self.assertEqual(result["status"],"INDETERMINATE")

    def test_w3_w4_population_bounds_are_non_compensatory(self):
        frame=[household("h1","11"),household("h2","14")]
        rows=[response("h2",w3="ELSEWHERE",w4="MINUTES",minutes=30)]
        result=evaluate(frame,rows)
        self.assertEqual(result["source_category_on_premises_weight"],1.0)
        self.assertEqual(result["off_premises_by_w3_weight"],1.0)
        self.assertAlmostEqual(result["on_premises"]["lower_bound_population_share"],0.5)
        self.assertAlmostEqual(result["on_premises"]["upper_bound_population_share"],0.5)


    def test_w4_999_minutes_is_allowed_by_three_digit_field_profile(self):
        result = evaluate(rows=[response("h1", w3="ELSEWHERE", w4="MINUTES", minutes=999)])
        self.assertEqual(result["status"], "MEASURED_WITH_QUESTION_LEVEL_MISSINGNESS")
        self.assertEqual(result["w4"]["weighted_mean_round_trip_minutes_lower_bound"], 999.0)

    def test_w1_codes_13_and_14_route_directly_to_w4(self):
        for code in ("13", "14"):
            with self.subTest(code=code):
                result = evaluate([household("h1", code, question="W1")],
                                  [response("h1", w4="MINUTES", minutes=10)])
                self.assertEqual(result["source_question_scope"], "W1")
                self.assertEqual(result["w3"]["eligible_weighted_denominator"], 0.0)
                self.assertEqual(result["w4"]["eligible_weighted_denominator"], 1.0)
                self.assertEqual(result["not_established_by_w3_skip_weight"], 1.0)

    def test_w2_codes_13_and_14_route_to_w3_then_w4_if_elsewhere(self):
        for code in ("13", "14"):
            with self.subTest(code=code):
                result = evaluate([household("h1", code, question="W2")],
                                  [response("h1", w3="ELSEWHERE", w4="MINUTES", minutes=12)])
                self.assertEqual(result["source_question_scope"], "W2")
                self.assertEqual(result["source_question_scope_label"], "SECONDARY_WATER_SOURCE_OTHER_DOMESTIC_USES")
                self.assertEqual(result["w3"]["eligible_weighted_denominator"], 1.0)
                self.assertEqual(result["w4"]["eligible_weighted_denominator"], 1.0)

    def test_w1_packaged_water_routes_to_w2_without_claiming_w1_premises(self):
        result = evaluate(
            [household("h1", "81", question="W1")],
            [response("h1")]
        )
        self.assertEqual(result["w2_secondary_source_required_weight"], 1.0)
        self.assertEqual(result["w3"]["eligible_weighted_denominator"], 0.0)
        self.assertEqual(result["w4"]["eligible_weighted_denominator"], 0.0)
        self.assertEqual(result["on_premises"]["lower_bound_population_share"], 0.0)
        self.assertEqual(result["on_premises"]["upper_bound_population_share"], 1.0)

    def test_w1_packaged_water_cannot_answer_w3_before_w2_source(self):
        result = evaluate(
            [household("h1", "82", question="W1")],
            [response("h1", w3="ELSEWHERE")]
        )
        self.assertEqual(result["status"], "BLOCKED")

    def test_one_run_cannot_mix_w1_and_w2_source_estimands(self):
        frame = [
            household("h1", "14", question="W1"),
            household("h2", "14", question="W2"),
        ]
        result = evaluate(frame, [
            response("h1", w4="MINUTES", minutes=10),
            response("h2", w3="ELSEWHERE", w4="MINUTES", minutes=10),
        ])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(any("must contain either W1 main-source rows or W2 secondary-source rows" in x
                            for x in result["input_errors"]))


    def test_valid_instrument_skip_is_not_missing_response(self):
        result = evaluate(
            [household("h1", "11", question="W1")],
            []
        )
        self.assertEqual(result["status"], "MEASURED")
        self.assertEqual(result["missing_response_household_ids"], [])
        self.assertEqual(result["source_category_on_premises_weight"], 1.0)

if __name__ == "__main__":
    unittest.main(verbosity=2)
