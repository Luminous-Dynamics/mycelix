import unittest

from validate import validate_documents


def fixture():
    scenario = {
        "evidence_scope": "synthetic_only",
        "evaluation": {"claim_disposition": "NOT_ESTIMABLE", "identification_status": "not_identified"},
        "water": {
            "physical_balance": {
                "system_input_volume_m3": 50000,
                "billed_authorized_consumption_m3": 20000,
                "derived_non_revenue_water_m3": 30000,
                "unbilled_authorized_consumption_m3": 1000,
                "apparent_losses_m3": 3000,
                "real_losses_m3": 24000,
                "accounted_nrw_components_m3": 28000,
                "unallocated_nrw_component_gap_m3": 2000,
                "water_balance_residual_m3": 2000,
                "closure_tolerance_m3": 100,
                "residual_is_nrw_loss_component": False,
                "closure_status": "not_closed",
            },
            "service_observation": {
                "household_tap_measurement": "not_available",
                "claim_ceiling": "reported_supply_status_only",
            },
        },
        "intervention": {
            "public_support": [
                {"id": "G1", "kind": "grant", "amount_minor": 25000000, "cash_contribution": True},
                {"id": "W1", "kind": "guarantee", "notional_minor": 40000000, "cash_contribution": False},
            ]
        },
        "sources": [
            {"id": "SRC-THIRD-PARTY-COMPILATION", "independence_group": "OPERATOR-01", "claim_ceiling": "derived_operator_report_not_independent_corroboration"}
        ],
        "enterprise": {"outcomes": {"status": "not_estimable"}},
    }
    hostile = {"count": 2, "cases": [
        {"id": "H1", "expected_disposition": "BLOCKED"},
        {"id": "H2", "expected_disposition": "NOT_ESTIMABLE"},
    ]}
    return scenario, {"type": "object"}, hostile


class ValidatorTests(unittest.TestCase):
    def test_valid_reference_fixture(self):
        scenario, schema, hostile = fixture()
        self.assertEqual(validate_documents(scenario, schema, hostile), [])

    def test_unclosed_residual_cannot_be_leakage_component(self):
        scenario, schema, hostile = fixture()
        scenario["water"]["physical_balance"]["residual_is_nrw_loss_component"] = True
        self.assertTrue(any("residual" in e for e in validate_documents(scenario, schema, hostile)))

    def test_nrw_must_equal_system_input_minus_billed_authorized(self):
        scenario, schema, hostile = fixture()
        scenario["water"]["physical_balance"]["derived_non_revenue_water_m3"] = 32000
        self.assertTrue(any("NRW must equal" in e for e in validate_documents(scenario, schema, hostile)))

    def test_guarantee_notional_is_not_cash(self):
        scenario, schema, hostile = fixture()
        scenario["intervention"]["public_support"][1]["cash_contribution"] = True
        scenario["intervention"]["public_support"][1]["amount_minor"] = 40000000
        self.assertTrue(any("misrepresented as cash" in e for e in validate_documents(scenario, schema, hostile)))

    def test_non_independent_derived_source_cannot_claim_independence(self):
        scenario, schema, hostile = fixture()
        scenario["sources"][0]["claim_ceiling"] = "independent_corroboration"
        self.assertTrue(any("independent corroboration" in e for e in validate_documents(scenario, schema, hostile)))

    def test_unidentified_counterfactual_cannot_support_impact(self):
        scenario, schema, hostile = fixture()
        scenario["evaluation"]["claim_disposition"] = "SUPPORTED"
        scenario["enterprise"]["outcomes"]["status"] = "observed"
        self.assertTrue(any("unidentified counterfactual" in e for e in validate_documents(scenario, schema, hostile)))

    def test_hostile_case_ids_must_be_unique(self):
        scenario, schema, hostile = fixture()
        hostile["cases"][1]["id"] = "H1"
        self.assertTrue(any("not unique" in e for e in validate_documents(scenario, schema, hostile)))

    def test_bad_closure_state_is_rejected(self):
        scenario, schema, hostile = fixture()
        scenario["water"]["physical_balance"]["closure_status"] = "closed"
        self.assertTrue(any("closure status should be" in e for e in validate_documents(scenario, schema, hostile)))


if __name__ == "__main__":
    unittest.main()
