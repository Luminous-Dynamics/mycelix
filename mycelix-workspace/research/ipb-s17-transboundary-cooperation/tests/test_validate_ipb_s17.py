# SPDX-License-Identifier: AGPL-3.0-or-later
"""Mutation tests for the IPB-S17 synthetic fixture."""

import copy
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from validate_ipb_s17 import load_inputs, validate_casebook, validate_fixture


class IPBS17Tests(unittest.TestCase):
    def setUp(self):
        self.schema, fixture, self.cases = load_inputs()
        self.fixture = copy.deepcopy(fixture)

    def errors(self):
        return validate_fixture(self.schema, self.fixture, self.cases)

    def test_baseline_fixture_passes(self):
        self.assertEqual(self.errors(), [])

    def test_water_balance_mutation_fails(self):
        self.fixture["physical_trajectory"][0]["closing_storage_m3"] += 1
        self.assertTrue(any("water balance does not close" in error for error in self.errors()))

    def test_household_floor_mutation_fails(self):
        self.fixture["physical_trajectory"][1]["essential_delivery_by_actor_m3"]["DOWNSTREAM"] = 200
        self.fixture["physical_trajectory"][1]["essential_delivery_m3"] = 450
        self.assertTrue(any("essential floor breached" in error for error in self.errors()))

    def test_environmental_floor_mutation_fails(self):
        self.fixture["physical_trajectory"][1]["environmental_release_m3"] = 50
        self.fixture["physical_trajectory"][1]["closing_storage_m3"] = 200
        self.assertTrue(any("environmental minimum breached" in error for error in self.errors()))

    def test_duplicate_actor_identity_fails(self):
        self.fixture["actors"][1]["actor_id"] = self.fixture["actors"][0]["actor_id"]
        self.assertTrue(any("actor_id values must be unique" in error for error in self.errors()))

    def test_real_measurement_promotion_fails(self):
        self.fixture["claim_ceiling"]["contains_real_measurements"] = True
        self.assertTrue(any("schema:" in error or "contains_real_measurements" in error for error in self.errors()))

    def test_transitive_authority_safeguard_fails(self):
        self.fixture["safeguards"]["no_transitive_authority"] = False
        self.assertTrue(any("no_transitive_authority" in error for error in self.errors()))

    def test_duplicate_case_id_fails(self):
        cases = copy.deepcopy(self.cases)
        cases[1]["case_id"] = cases[0]["case_id"]
        errors = validate_casebook(cases)
        self.assertTrue(any("duplicate case_id" in error for error in errors))

    def test_unknown_case_disposition_fails(self):
        cases = copy.deepcopy(self.cases)
        cases[0]["expected_disposition"] = "PASS_EVERYTHING"
        errors = validate_casebook(cases)
        self.assertTrue(any("unknown disposition" in error for error in errors))

    def test_casebook_contains_positive_and_negative_controls(self):
        control_types = {case["control_type"] for case in self.cases}
        self.assertTrue({"positive", "negative", "benign", "indeterminate"}.issubset(control_types))

    def test_casebook_has_exact_v0_1_identity_set(self):
        self.assertEqual(len(self.cases), 37)
        self.assertEqual(
            [case["case_id"] for case in self.cases],
            [f"S17-{index:03d}" for index in range(1, 38)],
        )

    def test_fixture_includes_stochastic_dynamic_bargaining_arm(self):
        self.assertIn(
            "B3A_STOCHASTIC_DYNAMIC_RUBINSTEIN",
            self.fixture["baseline_profiles"],
        )

    def test_missing_or_reordered_baseline_arm_fails_closed(self):
        self.fixture["baseline_profiles"].remove("B3A_STOCHASTIC_DYNAMIC_RUBINSTEIN")
        self.assertTrue(any("baseline_profiles must exactly match" in error for error in self.errors()))

    def test_missing_case_fails_closed(self):
        cases = copy.deepcopy(self.cases)
        cases.pop()
        self.assertTrue(any("v0.1 requires 37" in error for error in validate_casebook(cases)))

    def test_unknown_severity_fails_closed(self):
        cases = copy.deepcopy(self.cases)
        cases[0]["severity"] = "catastrophic-but-untyped"
        self.assertTrue(any("unknown severity" in error for error in validate_casebook(cases)))

    def test_unknown_control_type_fails_closed(self):
        cases = copy.deepcopy(self.cases)
        cases[0]["control_type"] = "oracle-positive"
        self.assertTrue(any("unknown control type" in error for error in validate_casebook(cases)))

    def test_blank_required_casebook_field_fails_closed(self):
        cases = copy.deepcopy(self.cases)
        cases[0]["mutation"] = " "
        self.assertTrue(any("mutation must not be empty" in error for error in validate_casebook(cases)))

    def test_unexpected_casebook_column_fails_closed(self):
        cases = copy.deepcopy(self.cases)
        cases[0]["unexpected_column"] = "not-in-v0.1"
        self.assertTrue(any("unexpected columns" in error for error in validate_casebook(cases)))


if __name__ == "__main__":
    unittest.main()
