from __future__ import annotations

import unittest

from src.global_jmp_safely_managed import aggregate_jmp_2025_safely_managed_components


BINDING = {"profile_id": "JMP-2025-ANNEX1-METHOD-v1", "profile_sha256": "a" * 64}
SHARES = {
    "on_premises": 0.9,
    "available_when_needed": 0.7,
    "free_from_contamination": 0.95,
}
ALL_AVAILABLE = {key: True for key in SHARES}


def aggregate(**overrides):
    args = {
        "scope": "COUNTRY",
        "improved_source_population_share": 0.8,
        "criterion_share_among_improved": dict(SHARES),
        "criterion_data_available": dict(ALL_AVAILABLE),
        "country_relevant_population_coverage_fraction": 0.9,
        "regional_criterion_data_coverage_fraction": None,
        "method_binding": dict(BINDING),
    }
    args.update(overrides)
    return aggregate_jmp_2025_safely_managed_components(**args)


class JmpSafelyManagedAggregationTests(unittest.TestCase):
    def test_country_component_multiplies_each_criterion_then_takes_minimum(self):
        result = aggregate()
        self.assertEqual(result["status"], "AGGREGATED_COMPONENT_NOT_OFFICIAL_ESTIMATE")
        self.assertAlmostEqual(result["criterion_population_shares"]["on_premises"], 0.72)
        self.assertAlmostEqual(result["criterion_population_shares"]["available_when_needed"], 0.56)
        self.assertAlmostEqual(result["criterion_population_shares"]["free_from_contamination"], 0.76)
        self.assertAlmostEqual(result["safely_managed_population_share"], 0.56)
        self.assertEqual(result["limiting_criterion"], "available_when_needed")

    def test_method_is_non_compensatory_not_weighted_average(self):
        result = aggregate(
            criterion_share_among_improved={
                "on_premises": 1.0,
                "available_when_needed": 0.1,
                "free_from_contamination": 1.0,
            }
        )
        self.assertAlmostEqual(result["safely_managed_population_share"], 0.08)
        self.assertNotAlmostEqual(result["safely_managed_population_share"], 0.56)

    def test_country_coverage_below_80_percent_is_gated(self):
        result = aggregate(country_relevant_population_coverage_fraction=0.7999)
        self.assertEqual(result["status"], "BELOW_JMP_COUNTRY_COVERAGE_GATE")
        self.assertIsNone(result["safely_managed_population_share"])

    def test_country_coverage_at_80_percent_is_included(self):
        result = aggregate(country_relevant_population_coverage_fraction=0.8)
        self.assertEqual(result["status"], "AGGREGATED_COMPONENT_NOT_OFFICIAL_ESTIMATE")

    def test_regional_scope_uses_30_percent_criterion_coverage_not_country_gate(self):
        result = aggregate(
            scope="REGIONAL_GLOBAL",
            country_relevant_population_coverage_fraction=None,
            regional_criterion_data_coverage_fraction={
                "on_premises": 0.3,
                "available_when_needed": 0.4,
                "free_from_contamination": 0.31,
            },
        )
        self.assertEqual(result["status"], "AGGREGATED_COMPONENT_NOT_OFFICIAL_ESTIMATE")

    def test_regional_scope_below_30_percent_is_gated(self):
        result = aggregate(
            scope="REGIONAL_GLOBAL",
            country_relevant_population_coverage_fraction=None,
            regional_criterion_data_coverage_fraction={
                "on_premises": 0.3,
                "available_when_needed": 0.2999,
                "free_from_contamination": 0.8,
            },
        )
        self.assertEqual(result["status"], "BELOW_JMP_REGIONAL_CRITERION_COVERAGE_GATE")

    def test_regional_scope_requires_all_criterion_coverage_metadata(self):
        result = aggregate(
            scope="REGIONAL_GLOBAL",
            country_relevant_population_coverage_fraction=None,
            regional_criterion_data_coverage_fraction={"on_premises": 0.9},
        )
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(result["input_errors"])

    def test_country_estimate_requires_quality_and_one_other_criterion(self):
        availability = {
            "on_premises": False,
            "available_when_needed": False,
            "free_from_contamination": True,
        }
        result = aggregate(criterion_data_available=availability)
        self.assertEqual(result["status"], "NOT_ELIGIBLE_UNDER_PUBLISHED_JMP_DATA_REQUIREMENT")

    def test_missing_one_of_three_components_is_not_imputed_by_this_helper(self):
        availability = dict(ALL_AVAILABLE)
        availability["on_premises"] = False
        result = aggregate(criterion_data_available=availability)
        self.assertEqual(result["status"], "INDETERMINATE_COMPONENTS_INCOMPLETE")
        self.assertIsNone(result["safely_managed_population_share"])

    def test_criterion_value_missing_is_not_assumed_zero_or_one(self):
        shares = dict(SHARES)
        shares.pop("free_from_contamination")
        result = aggregate(criterion_share_among_improved=shares)
        self.assertEqual(result["status"], "INDETERMINATE_COMPONENTS_INCOMPLETE")
        self.assertIsNone(result["safely_managed_population_share"])

    def test_boolean_or_nonfinite_inputs_are_rejected(self):
        for value in (True, "0.7", float("nan"), float("inf"), -0.1, 1.1):
            with self.subTest(value=repr(value)):
                shares = dict(SHARES)
                shares["on_premises"] = value
                result = aggregate(criterion_share_among_improved=shares)
                self.assertEqual(result["status"], "BLOCKED")

    def test_invalid_method_digest_is_rejected(self):
        result = aggregate(method_binding={"profile_id": "x", "profile_sha256": "0" * 63})
        self.assertEqual(result["status"], "BLOCKED")

    def test_unknown_scope_is_rejected(self):
        result = aggregate(scope="GLOBAL_AND_COUNTRY")
        self.assertEqual(result["status"], "BLOCKED")

    def test_no_arithmetic_aggregation_is_done_without_country_or_region_coverage(self):
        result = aggregate(country_relevant_population_coverage_fraction=None)
        self.assertEqual(result["status"], "BLOCKED")


    def test_country_scope_rejects_regional_coverage_metadata(self):
        result = aggregate(
            regional_criterion_data_coverage_fraction={
                "on_premises": 0.9,
                "available_when_needed": 0.9,
                "free_from_contamination": 0.9,
            }
        )
        self.assertEqual(result["status"], "BLOCKED")

    def test_regional_scope_rejects_country_coverage_metadata(self):
        result = aggregate(
            scope="REGIONAL_GLOBAL",
            country_relevant_population_coverage_fraction=0.9,
            regional_criterion_data_coverage_fraction={
                "on_premises": 0.9,
                "available_when_needed": 0.9,
                "free_from_contamination": 0.9,
            }
        )
        self.assertEqual(result["status"], "BLOCKED")

if __name__ == "__main__":
    unittest.main(verbosity=2)
