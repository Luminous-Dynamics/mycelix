from __future__ import annotations

import unittest

from src.global_jmp_household_water_quality import evaluate_jmp_household_water_quality


ROUND = "QUALITY-SURVEY-ROUND"
CUTOFF = "2026-12-17T00:00:00Z"
BINDING = {"profile_id": "JMP-WATER-QUALITY-METHOD-v1", "profile_sha256": "a" * 64}
SAMPLING = {"profile_id": "QUALITY-SUBSAMPLE-DESIGN-v1", "profile_sha256": "b" * 64}


def pair(pair_id="p1", household_id="h1", cluster="c1", weight=2.0):
    return {
        "sample_pair_id": pair_id,
        "household_id": household_id,
        "cluster_id": cluster,
        "final_population_weight": weight,
    }


def test_record(test_id, pair_id="p1", household_id="h1", cluster="c1",
                point="W6_SOURCE", count=0,
                collected="2026-12-16T10:00:00Z",
                tested="2026-12-16T10:20:00Z",
                qc="PASS", expiry="2027-01-01",
                method_id="JMP-WATER-QUALITY-METHOD-v1"):
    return {
        "test_id": test_id,
        "sample_pair_id": pair_id,
        "household_id": household_id,
        "cluster_id": cluster,
        "point": point,
        "collected_at": collected,
        "tested_at": tested,
        "ecoli_cfu_per_100ml": count,
        "quality_control_status": qc,
        "test_method_profile_id": method_id,
        "kit_id": "KIT-01",
        "lot_id": "LOT-01",
        "kit_expiry_date": expiry,
        "analyst_pseudonym": "ANALYST-01",
    }


def context(pair_id="p1", household_id="h1", treatment="YES",
            methods=None, interviewed_at="2026-12-16T12:00:00Z"):
    return {
        "sample_pair_id": pair_id,
        "household_id": household_id,
        "interviewed_at": interviewed_at,
        "survey_round_id": ROUND,
        "xw13_household_treatment": treatment,
        "xw14_treatment_methods": ["BOIL", "WATER_FILTER"] if methods is None else methods,
    }


def evaluate(pairs=None, tests=None, contexts=None, *, roster_complete=True,
             cutoff=CUTOFF, sampling=SAMPLING, method=BINDING):
    return evaluate_jmp_household_water_quality(
        expected_sample_pairs=[pair()] if pairs is None else pairs,
        test_records=[] if tests is None else tests,
        household_context_responses=[] if contexts is None else contexts,
        survey_round_id=ROUND,
        quality_sampling_design_binding=sampling,
        test_method_binding=method,
        assessment_cutoff=cutoff,
        roster_complete=roster_complete,
    )


class GlobalJMPHouseholdWaterQualityTests(unittest.TestCase):
    def test_source_and_household_samples_are_kept_separate(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=0),
            test_record("xw12", point="XW12_HOUSEHOLD", count=4),
        ])
        self.assertEqual(result["status"], "MEASURED")
        self.assertEqual(result["point_summaries"]["W6_SOURCE"]["no_ecoli_detected_weight"], 2.0)
        self.assertEqual(result["point_summaries"]["W6_SOURCE"]["ecoli_detected_weight"], 0.0)
        self.assertEqual(result["point_summaries"]["XW12_HOUSEHOLD"]["no_ecoli_detected_weight"], 0.0)
        self.assertEqual(result["point_summaries"]["XW12_HOUSEHOLD"]["ecoli_detected_weight"], 2.0)
        self.assertEqual(result["paired_outcomes"]["source_no_ecoli_household_detected_weight"], 2.0)

    def test_zero_colonies_is_valid_no_detection(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=0),
            test_record("xw12", point="XW12_HOUSEHOLD", count=0),
        ])
        self.assertEqual(result["point_summaries"]["W6_SOURCE"]["no_ecoli_detected_weight"], 2.0)
        self.assertEqual(result["point_summaries"]["XW12_HOUSEHOLD"]["no_ecoli_detected_weight"], 2.0)

    def test_101_is_right_censored_not_exact_count(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=101),
            test_record("xw12", point="XW12_HOUSEHOLD", count=101),
        ])
        source = result["point_summaries"]["W6_SOURCE"]
        self.assertEqual(source["ecoli_detected_weight"], 2.0)
        self.assertEqual(source["topcoded_at_least_101_weight"], 2.0)
        self.assertEqual(source["exact_count_weight"], 0.0)
        self.assertIsNone(source["weighted_mean_among_exact_counts_only"])

    def test_unreadable_or_lost_is_unknown_never_zero(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count="UNREADABLE_OR_LOST"),
            test_record("xw12", point="XW12_HOUSEHOLD", count=0),
        ])
        source = result["point_summaries"]["W6_SOURCE"]
        self.assertEqual(source["unknown_weight"], 2.0)
        self.assertEqual(source["no_ecoli_detected_weight"], 0.0)
        self.assertEqual(source["unreadable_or_lost_pair_count"], 1)

    def test_raw_998_code_is_unreadable_unknown_not_zero(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=998),
        ])
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")
        source = result["point_summaries"]["W6_SOURCE"]
        self.assertEqual(source["unreadable_or_lost_pair_count"], 1)
        self.assertEqual(source["unknown_weight"], 2.0)
        self.assertEqual(source["no_ecoli_detected_weight"], 0.0)

    def test_test_over_30_minutes_is_unknown_and_flagged(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=0,
                        collected="2026-12-16T10:00:00Z",
                        tested="2026-12-16T10:31:00Z"),
            test_record("xw12", point="XW12_HOUSEHOLD", count=0),
        ])
        source = result["point_summaries"]["W6_SOURCE"]
        self.assertEqual(source["timing_nonconforming_pair_count"], 1)
        self.assertEqual(source["unknown_weight"], 2.0)
        self.assertEqual(source["no_ecoli_detected_weight"], 0.0)

    def test_exact_30_minute_test_meets_timing_rule(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=0,
                        collected="2026-12-16T10:00:00Z",
                        tested="2026-12-16T10:30:00Z"),
            test_record("xw12", point="XW12_HOUSEHOLD", count=0),
        ])
        self.assertEqual(result["point_summaries"]["W6_SOURCE"]["no_ecoli_detected_weight"], 2.0)

    def test_future_test_is_ignored_and_does_not_rewrite_as_of_result(self):
        result = evaluate(
            cutoff="2026-12-16T10:15:00Z",
            tests=[test_record("w6", point="W6_SOURCE", count=0,
                               tested="2026-12-16T10:20:00Z")],
        )
        self.assertEqual(result["future_tests_ignored"], 1)
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")
        self.assertEqual(result["point_summaries"]["W6_SOURCE"]["unknown_weight"], 2.0)

    def test_missing_one_side_of_pair_remains_unknown(self):
        result = evaluate(tests=[test_record("w6", point="W6_SOURCE", count=0)])
        self.assertEqual(result["missing_household_pair_ids"], ["p1"])
        self.assertEqual(result["point_summaries"]["XW12_HOUSEHOLD"]["unknown_weight"], 2.0)
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")

    def test_no_tests_does_not_mean_safe_water(self):
        result = evaluate()
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")
        self.assertEqual(result["point_summaries"]["W6_SOURCE"]["no_ecoli_detected_lower_share"], 0.0)
        self.assertEqual(result["point_summaries"]["W6_SOURCE"]["no_ecoli_detected_upper_share"], 1.0)

    def test_duplicate_test_id_blocks(self):
        rows = [
            test_record("same", point="W6_SOURCE"),
            test_record("same", point="XW12_HOUSEHOLD"),
        ]
        result = evaluate(tests=rows)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["duplicate_test_ids"], ["same"])

    def test_duplicate_point_test_blocks(self):
        rows = [
            test_record("w6-1", point="W6_SOURCE"),
            test_record("w6-2", point="W6_SOURCE"),
        ]
        result = evaluate(tests=rows)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(result["duplicate_point_tests"])

    def test_unmatched_sample_pair_blocks(self):
        result = evaluate(tests=[test_record("w6", pair_id="unknown")])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["unmatched_test_pair_ids"], ["unknown"])

    def test_household_or_cluster_join_mismatch_blocks(self):
        result = evaluate(tests=[test_record("w6", household_id="other")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_unknown_sampling_point_blocks(self):
        result = evaluate(tests=[test_record("w6", point="NETWORK_TREATMENT_PLANT")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_test_method_profile_mismatch_blocks(self):
        result = evaluate(tests=[test_record("w6", method_id="OTHER-METHOD")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_expired_kit_result_is_unknown_not_no_detection(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=0, expiry="2026-12-15"),
        ])
        source = result["point_summaries"]["W6_SOURCE"]
        self.assertEqual(source["expired_kit_pair_count"], 1)
        self.assertEqual(source["unknown_weight"], 2.0)
        self.assertEqual(source["no_ecoli_detected_weight"], 0.0)

    def test_failed_quality_control_result_is_unknown(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=0, qc="FAIL"),
        ])
        self.assertEqual(result["point_summaries"]["W6_SOURCE"]["quality_control_nonpass_pair_count"], 1)
        self.assertEqual(result["point_summaries"]["W6_SOURCE"]["unknown_weight"], 2.0)

    def test_test_before_collection_blocks(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", collected="2026-12-16T10:30:00Z",
                        tested="2026-12-16T10:20:00Z"),
        ])
        self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_expected_sample_weight_blocks(self):
        for bad in (True, 0, -1, float("nan"), float("inf"), "2"):
            with self.subTest(weight=repr(bad)):
                result = evaluate(pairs=[pair(weight=bad)])
                self.assertEqual(result["status"], "BLOCKED")

    def test_duplicate_expected_household_blocks(self):
        result = evaluate(pairs=[pair(), pair(pair_id="p2", household_id="h1")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_method_or_sampling_binding_blocks(self):
        self.assertEqual(
            evaluate(method={"profile_id": "x", "profile_sha256": "0" * 63})["status"],
            "BLOCKED",
        )
        self.assertEqual(
            evaluate(sampling={"profile_id": "x", "profile_sha256": "0" * 63})["status"],
            "BLOCKED",
        )

    def test_xw13_and_xw14_are_household_reported_not_laboratory_results(self):
        result = evaluate(contexts=[context(
            treatment="YES", methods=["BOIL", "WATER_FILTER"]
        )])
        self.assertEqual(result["quality_context_summaries"]["xw13_household_treatment"]["YES"], 2.0)
        self.assertEqual(result["quality_context_summaries"]["xw14_treatment_method_selection_weights"]["BOIL"], 2.0)
        self.assertNotIn("xw15_acceptability", result["quality_context_summaries"])

    def test_xw14_methods_must_be_multi_select_only_after_xw13_yes(self):
        result = evaluate(contexts=[context(treatment="NO", methods=["BOIL"])])
        self.assertEqual(result["status"], "BLOCKED")

    def test_context_missingness_does_not_create_lab_result(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=0),
            test_record("xw12", point="XW12_HOUSEHOLD", count=0),
        ])
        self.assertEqual(result["quality_context_summaries"]["xw13_household_treatment"]["NO_RESPONSE"], 2.0)
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")

    def test_incomplete_selected_sample_roster_is_indeterminate(self):
        result = evaluate(roster_complete=False)
        self.assertEqual(result["status"], "INDETERMINATE")


    def test_xw14_dont_know_after_household_treatment_yes_is_preserved(self):
        result = evaluate(contexts=[context(treatment="YES", methods="DONT_KNOW")])
        self.assertEqual(
            result["quality_context_summaries"]["xw14_treatment_method_selection_weights"]["DONT_KNOW"],
            2.0,
        )

    def test_future_household_context_is_not_used_in_historical_result(self):
        result = evaluate(
            tests=[
                test_record("w6", point="W6_SOURCE", count=0),
                test_record("xw12", point="XW12_HOUSEHOLD", count=0),
            ],
            contexts=[context(interviewed_at="2026-12-18T00:00:00Z")],
            cutoff="2026-12-17T00:00:00Z",
        )
        self.assertEqual(result["status"], "MEASURED_WITH_UNKNOWN")
        self.assertEqual(
            result["quality_context_summaries"]["xw13_household_treatment"]["NO_RESPONSE"], 2.0
        )

    def test_aggregate_sample_weight_overflow_blocks(self):
        result = evaluate(pairs=[
            pair("p1", "h1", "c1", 1e308),
            pair("p2", "h2", "c1", 1e308),
        ])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(any("denominator is non-finite" in x for x in result["input_errors"]))

    def test_context_survey_round_mismatch_blocks(self):
        row = context()
        row["survey_round_id"] = "OTHER-ROUND"
        result = evaluate(contexts=[row])
        self.assertEqual(result["status"], "BLOCKED")

    def test_non_string_point_or_quality_state_blocks_without_exception(self):
        result = evaluate(tests=[
            test_record("w6", point="W6_SOURCE", count=0),
            test_record("xw12", point="XW12_HOUSEHOLD", count=0),
            {
                **test_record("bad", point="W6_SOURCE", count=0),
                "sample_pair_id": ["not", "hashable"],
            },
        ])
        self.assertEqual(result["status"], "BLOCKED")

if __name__ == "__main__":
    unittest.main(verbosity=2)
