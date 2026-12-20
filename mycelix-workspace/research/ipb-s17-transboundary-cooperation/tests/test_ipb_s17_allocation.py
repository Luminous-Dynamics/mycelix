# SPDX-License-Identifier: AGPL-3.0-or-later
"""Adversarial tests for the independent IPB-S17 allocation outcome oracle."""

import copy
import json
import sys
import unittest
from decimal import Decimal
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from evaluate_ipb_s17_allocation import (
    AllocationValidationError,
    CONTROL_SUITE_PATH,
    OUTCOME_SCHEMA_PATH,
    PROPOSAL_SCHEMA_PATH,
    SCENARIO_PATH,
    evaluate_allocation_proposal,
    evaluate_control_suite,
    load_inputs,
)


class IPBS17AllocationOracleTests(unittest.TestCase):
    def setUp(self):
        self.scenario, self.proposal_schema, self.outcome_schema, self.suite = load_inputs()

    def case(self, case_id):
        return copy.deepcopy(next(
            case["proposal"]
            for case in self.suite["cases"]
            if case["case_id"] == case_id
        ))

    def evaluate(self, proposal):
        return evaluate_allocation_proposal(
            proposal,
            self.scenario,
            self.proposal_schema,
            self.outcome_schema,
            Decimal(str(self.suite["tolerance_m3"])),
        )

    def test_full_control_suite_matches_independent_expected_dispositions(self):
        result = evaluate_control_suite()
        self.assertEqual(result["case_count"], 6)
        self.assertEqual(
            [item["outcome"]["disposition"] for item in result["results"]],
            ["PASS", "FAIL", "FAIL", "INVALID", "PASS", "INVALID"],
        )
        self.assertEqual(result["claim_ceiling"]["legal_applicability"], "NOT_ASSESSED")

    def test_reference_replay_closes_each_year_and_meets_all_floors(self):
        outcome = self.evaluate(self.case("REF-CONSERVATION-SERVICE-PASS"))
        self.assertEqual(outcome["disposition"], "PASS")
        self.assertEqual(outcome["dimensions"]["physical"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["essential_service"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["ecological"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["physical"]["storage_continuity"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["physical"]["max_abs_residual_m3"], 0.0)
        self.assertTrue(all(
            row["residual_m3"] == 0.0
            for row in outcome["dimensions"]["physical"]["periods"]
        ))

    def test_service_floor_breach_is_not_hidden_by_closed_water_balance(self):
        outcome = self.evaluate(self.case("NEG-ESSENTIAL-SERVICE-BREACH"))
        self.assertEqual(outcome["disposition"], "FAIL")
        self.assertEqual(outcome["dimensions"]["physical"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["essential_service"]["status"], "FAIL")
        self.assertEqual(outcome["dimensions"]["essential_service"]["breach_count"], 1)
        self.assertEqual(outcome["dimensions"]["essential_service"]["unmet_essential_volume_m3"], 1.0)
        breach = outcome["dimensions"]["essential_service"]["breaches"][0]
        self.assertEqual(breach["actor_id"], "DOWNSTREAM")
        self.assertEqual(breach["unmet_m3"], 1.0)

    def test_ecological_floor_breach_is_separate_from_human_service(self):
        outcome = self.evaluate(self.case("NEG-ECOLOGICAL-FLOW-BREACH"))
        self.assertEqual(outcome["disposition"], "FAIL")
        self.assertEqual(outcome["dimensions"]["physical"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["essential_service"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["ecological"]["status"], "FAIL")
        self.assertEqual(outcome["dimensions"]["ecological"]["breach_count"], 1)
        self.assertEqual(outcome["dimensions"]["ecological"]["breaches"][0]["shortfall_m3"], 1.0)

    def test_mass_balance_residual_is_invalid_not_forced_to_zero(self):
        outcome = self.evaluate(self.case("INVALID-MASS-BALANCE-RESIDUAL"))
        self.assertEqual(outcome["disposition"], "INVALID")
        self.assertEqual(outcome["dimensions"]["physical"]["status"], "INVALID")
        self.assertEqual(outcome["dimensions"]["physical"]["max_abs_residual_m3"], 1.0)
        self.assertEqual(outcome["dimensions"]["essential_service"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["ecological"]["status"], "PASS")

    def test_storage_discontinuity_is_invalid_even_when_each_period_balances(self):
        outcome = self.evaluate(self.case("INVALID-STORAGE-CONTINUITY"))
        self.assertEqual(outcome["dimensions"]["physical"]["max_abs_residual_m3"], 0.0)
        self.assertEqual(outcome["dimensions"]["physical"]["storage_continuity"]["status"], "INVALID")
        self.assertEqual(outcome["dimensions"]["physical"]["storage_continuity"]["max_abs_residual_m3"], 1.0)
        self.assertEqual(outcome["dimensions"]["essential_service"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["ecological"]["status"], "PASS")
        self.assertEqual(outcome["disposition"], "INVALID")

    def test_distribution_shift_remains_visible_per_actor(self):
        outcome = self.evaluate(self.case("BENIGN-DISTRIBUTION-SENSITIVITY"))
        self.assertEqual(outcome["disposition"], "PASS")
        actors = {
            item["actor_id"]: item
            for item in outcome["dimensions"]["essential_service"]["actor_outcomes"]
        }
        self.assertEqual(actors["UPSTREAM"]["discretionary_delivered_m3"], 150.0)
        self.assertEqual(actors["MIDSTREAM"]["discretionary_delivered_m3"], 0.0)
        self.assertEqual(actors["DOWNSTREAM"]["discretionary_delivered_m3"], 150.0)
        self.assertEqual(outcome["dimensions"]["distribution"]["status"], "MEASURED")

    def test_unknown_actor_is_rejected_not_ignored(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        proposal["periods"][0]["essential_delivery_by_actor_m3"]["FOURTH_ACTOR"] = 10
        with self.assertRaises(AllocationValidationError):
            self.evaluate(proposal)

    def test_proposal_cannot_override_exogenous_scenario_inputs(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        proposal["periods"][0]["inflow_m3"] = 999999
        with self.assertRaises(AllocationValidationError):
            self.evaluate(proposal)

    def test_proposal_must_bind_exact_scenario_commit_and_blob(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        proposal["scenario_binding"]["scenario_git_blob_sha"] = "0" * 40
        with self.assertRaises(AllocationValidationError):
            self.evaluate(proposal)

    def test_duplicate_period_year_is_rejected(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        proposal["periods"][1]["year"] = 1
        with self.assertRaises(AllocationValidationError):
            self.evaluate(proposal)

    def test_nonfinite_quantity_is_rejected(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        proposal["periods"][0]["environmental_release_m3"] = float("nan")
        with self.assertRaises(AllocationValidationError):
            self.evaluate(proposal)

    def test_negative_quantity_is_rejected(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        proposal["periods"][0]["closing_storage_m3"] = -1
        with self.assertRaises(AllocationValidationError):
            self.evaluate(proposal)

    def test_unrepresentably_large_physical_quantity_is_rejected(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        proposal["periods"][0]["closing_storage_m3"] = 1e400
        with self.assertRaises(AllocationValidationError):
            self.evaluate(proposal)

    def test_actor_order_permutation_preserves_actor_keyed_outcomes(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        forward = self.evaluate(proposal)
        reversed_scenario = copy.deepcopy(self.scenario)
        reversed_scenario["actors"].reverse()
        reverse = evaluate_allocation_proposal(
            proposal,
            reversed_scenario,
            self.proposal_schema,
            self.outcome_schema,
            Decimal(str(self.suite["tolerance_m3"])),
        )
        forward_actors = {
            item["actor_id"]: item
            for item in forward["dimensions"]["essential_service"]["actor_outcomes"]
        }
        reverse_actors = {
            item["actor_id"]: item
            for item in reverse["dimensions"]["essential_service"]["actor_outcomes"]
        }
        self.assertEqual(forward_actors, reverse_actors)
        self.assertEqual(forward["dimensions"]["physical"], reverse["dimensions"]["physical"])
        self.assertEqual(forward["dimensions"]["distribution"], reverse["dimensions"]["distribution"])

    def test_essential_floor_is_monotone_under_stricter_requirement(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        stricter = copy.deepcopy(self.scenario)
        stricter["actors"][-1]["essential_floor_m3_by_year"][0] += 1
        outcome = evaluate_allocation_proposal(
            proposal, stricter, self.proposal_schema, self.outcome_schema,
            Decimal(str(self.suite["tolerance_m3"])),
        )
        self.assertEqual(outcome["dimensions"]["physical"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["essential_service"]["status"], "FAIL")
        self.assertEqual(outcome["dimensions"]["essential_service"]["breaches"][0]["unmet_m3"], 1.0)

    def test_ecological_minimum_is_monotone_under_stricter_requirement(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        stricter = copy.deepcopy(self.scenario)
        stricter["physical_trajectory"][0]["environmental_minimum_m3"] = (
            proposal["periods"][0]["environmental_release_m3"] + 1
        )
        outcome = evaluate_allocation_proposal(
            proposal, stricter, self.proposal_schema, self.outcome_schema,
            Decimal(str(self.suite["tolerance_m3"])),
        )
        self.assertEqual(outcome["dimensions"]["physical"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["essential_service"]["status"], "PASS")
        self.assertEqual(outcome["dimensions"]["ecological"]["status"], "FAIL")
        self.assertEqual(outcome["dimensions"]["ecological"]["breaches"][0]["shortfall_m3"], 1.0)

    def test_mass_balance_and_storage_continuity_tolerance_boundary(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        proposal["periods"][0]["closing_storage_m3"] += 0.0000005
        within = self.evaluate(proposal)
        self.assertEqual(within["dimensions"]["physical"]["status"], "PASS")
        self.assertEqual(within["dimensions"]["physical"]["storage_continuity"]["status"], "PASS")

        proposal["periods"][0]["closing_storage_m3"] = 600.0000015
        outside = self.evaluate(proposal)
        self.assertEqual(outside["dimensions"]["physical"]["status"], "INVALID")
        self.assertEqual(outside["dimensions"]["physical"]["storage_continuity"]["status"], "INVALID")

    def test_per_actor_discretionary_distribution_is_not_collapsed_to_scalar(self):
        outcome = self.evaluate(self.case("BENIGN-DISTRIBUTION-SENSITIVITY"))
        deliveries = outcome["dimensions"]["essential_service"]["actor_outcomes"]
        self.assertEqual(
            {item["actor_id"] for item in deliveries},
            {"UPSTREAM", "MIDSTREAM", "DOWNSTREAM"},
        )
        self.assertEqual(sum(item["discretionary_delivered_m3"] for item in deliveries), 300.0)
        self.assertNotIn("fairness_score", outcome["dimensions"]["distribution"])

    def test_proposal_cannot_claim_external_effects_or_real_authority(self):
        proposal = self.case("REF-CONSERVATION-SERVICE-PASS")
        proposal["claim_ceiling"]["allocation_authority"] = True
        with self.assertRaises(AllocationValidationError):
            self.evaluate(proposal)

    def test_outcome_schema_rejects_aggregate_fairness_score(self):
        outcome = self.evaluate(self.case("REF-CONSERVATION-SERVICE-PASS"))
        outcome["aggregate_fairness_score"] = 1.0
        from jsonschema import Draft202012Validator
        schema = json.loads(OUTCOME_SCHEMA_PATH.read_text(encoding="utf-8"))
        errors = list(Draft202012Validator(schema).iter_errors(outcome))
        self.assertTrue(errors)

    def test_outcome_receipt_carries_no_legal_or_authority_claim(self):
        outcome = self.evaluate(self.case("REF-CONSERVATION-SERVICE-PASS"))
        self.assertEqual(outcome["claim_ceiling"]["legal_applicability"], "NOT_ASSESSED")
        self.assertFalse(outcome["claim_ceiling"]["allocation_authority"])
        self.assertFalse(outcome["claim_ceiling"]["external_effects"])


if __name__ == "__main__":
    unittest.main()
