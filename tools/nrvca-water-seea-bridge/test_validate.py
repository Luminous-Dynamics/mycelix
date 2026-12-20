import unittest

from validate import validate_schema_subset, validate_semantics


def fixture():
    scenario = {
        "evidence_scope": "synthetic_only",
        "metadata": {"can_aggregate_nationally": False, "source_vintage_status": "synthetic_fixture_no_external_source_bytes_ingested", "period": {"period_id":"HYDRO-2025-26","start":"2025-10-01","end":"2026-09-30","time_basis":"hydrological_year_october_september"}},
        "physical_accounts": {
            "period_ref":"HYDRO-2025-26",
            "flows": [
                {"flow_id":"F1","concept":"abstraction_from_environment","quantity":1000,"unit":"m3","from":"environment","to":"water_supplier","mapping_status":"exact","target_account":"SEEA_WATER_PHYSICAL_FLOW","mapping_loss":""},
                {"flow_id":"F2","concept":"distribution_loss_operational_subaccount","quantity":100,"unit":"m3","from":"water_supplier","to":"unallocated_distribution_loss","mapping_status":"narrower","target_account":"UTILITY_OPERATIONAL_SUBACCOUNT","mapping_loss":"subaccount"},
                {"flow_id":"F3","concept":"supply_to_economy","quantity":900,"unit":"m3","from":"water_supplier","to":"economy","mapping_status":"exact","target_account":"SEEA_WATER_PHYSICAL_FLOW","mapping_loss":""},
                {"flow_id":"F4","concept":"use_by_households","quantity":600,"unit":"m3","from":"economy","to":"households","mapping_status":"exact","target_account":"SEEA_WATER_PHYSICAL_FLOW","mapping_loss":""},
                {"flow_id":"F5","concept":"use_by_industry","quantity":300,"unit":"m3","from":"economy","to":"industry","mapping_status":"exact","target_account":"SEEA_WATER_PHYSICAL_FLOW","mapping_loss":""},
                {"flow_id":"F6","concept":"return_flow_to_environment","quantity":400,"unit":"m3","from":"economy","to":"environment","mapping_status":"exact","target_account":"SEEA_WATER_PHYSICAL_FLOW","mapping_loss":""},
                {"flow_id":"F7","concept":"derived_consumptive_use","quantity":500,"unit":"m3","from":"economy","to":"consumptive_use","mapping_status":"narrower","target_account":"DERIVED_PHYSICAL_INDICATOR","mapping_loss":"derived"}
            ]
        },
        "physical_asset_account":{"period_ref":"HYDRO-2025-26","opening_stock_m3":5000,"net_stock_change_m3":-100,"closing_stock_m3":4900},
        "utility_dma_subaccount":{
            "period_ref":"HYDRO-2025-26",
            "system_input_m3":850,"billed_authorized_consumption_m3":600,
            "unbilled_authorized_consumption_m3":20,"apparent_losses_m3":30,"real_losses_m3":170,
            "derived_nrw_m3":250,"classified_nrw_components_m3":220,"unallocated_nrw_component_gap_m3":30,
            "water_balance_residual_m3":30,"closure_tolerance_m3":10,"closure_status":"not_closed","catchment_account_equivalence":False
        },
        "economic_accounts":{
            "period_ref":"HYDRO-2025-26",
            "currency":"ZAR",
            "production_accounts":[
                {"account_id":"WATER-SUPPLIER-001","gross_output_minor":30000000,"intermediate_consumption_minor":17000000,"gross_value_added_minor":13000000},
                {"account_id":"SME-001","gross_output_minor":5000000,"intermediate_consumption_minor":2000000,"gross_value_added_minor":3000000}
            ],
            "transactions":[{"transaction_id":"TXN-001","seller_id":"SME-001","buyer_id":"WATER-SUPPLIER-001","amount_minor":5000000,"currency":"ZAR"}],
            "public_support":[
                {"instrument_id":"G1","kind":"grant","amount_minor":2500000000,"cash_contribution":True,"counts_as_private_principal":False},
                {"instrument_id":"G2","kind":"guarantee","notional_minor":4000000000,"cash_contribution":False,"counts_as_private_principal":False}
            ]
        },
        "crosswalk":[
            {"mapping_id":"M1","mapping_status":"narrower","target_account":"UTILITY_OPERATIONAL_SUBACCOUNT","mapping_loss":"narrower"},
            {"mapping_id":"M2","mapping_status":"not_mappable","target_account":"none","mapping_loss":"no target"}
        ],
        "claim_disposition":{"official_statistical_status":"not_claimed","national_account_claim":"not_estimable","causal_additionality":"not_estimable"}
    }
    hostile={"evidence_scope":"synthetic_only","count":1,"cases":[{"id":"H001","expected_disposition":"BLOCKED"}]}
    return scenario, hostile


class NRVCAWaterBridgeTests(unittest.TestCase):
    def test_valid_fixture(self):
        scenario, hostile = fixture()
        self.assertEqual(validate_semantics(scenario, hostile), [])

    def test_abstraction_not_equated_to_dma_input(self):
        scenario, hostile = fixture()
        scenario["utility_dma_subaccount"]["catchment_account_equivalence"] = True
        errors = validate_semantics(scenario, hostile)
        self.assertTrue(any("must not be equated" in x for x in errors))

    def test_dma_nrw_is_not_catchment_depletion(self):
        scenario, hostile = fixture()
        scenario["utility_dma_subaccount"]["derived_nrw_m3"] = 300
        self.assertTrue(any("DMA NRW must equal" in x for x in validate_semantics(scenario, hostile)))

    def test_missing_return_flow_is_not_zero(self):
        scenario, hostile = fixture()
        scenario["physical_accounts"]["flows"] = [x for x in scenario["physical_accounts"]["flows"] if x["concept"] != "return_flow_to_environment"]
        self.assertTrue(any("expected exactly one" in x for x in validate_semantics(scenario, hostile)))

    def test_stock_identity_must_reconcile(self):
        scenario, hostile = fixture()
        scenario["physical_asset_account"]["closing_stock_m3"] = 4800
        self.assertTrue(any("opening stock" in x for x in validate_semantics(scenario, hostile)))

    def test_gva_must_reconcile(self):
        scenario, hostile = fixture()
        scenario["economic_accounts"]["production_accounts"][0]["gross_value_added_minor"] = 14000000
        self.assertTrue(any("GVA must equal" in x for x in validate_semantics(scenario, hostile)))

    def test_duplicate_transaction_id_rejected(self):
        scenario, hostile = fixture()
        scenario["economic_accounts"]["transactions"].append(dict(scenario["economic_accounts"]["transactions"][0]))
        self.assertTrue(any("transaction IDs must be unique" in x for x in validate_semantics(scenario, hostile)))

    def test_guarantee_notional_not_cash(self):
        scenario, hostile = fixture()
        scenario["economic_accounts"]["public_support"][1]["cash_contribution"] = True
        self.assertTrue(any("guarantee must be notional" in x for x in validate_semantics(scenario, hostile)))

    def test_not_mappable_requires_loss_report_and_no_target(self):
        scenario, hostile = fixture()
        scenario["crosswalk"][1]["target_account"] = "SEEA_WATER_PHYSICAL_FLOW"
        self.assertTrue(any("not_mappable mapping must not name" in x for x in validate_semantics(scenario, hostile)))

    def test_no_national_aggregate_from_single_catchment(self):
        scenario, hostile = fixture()
        scenario["metadata"]["can_aggregate_nationally"] = True
        self.assertTrue(any("cannot be aggregated nationally" in x for x in validate_semantics(scenario, hostile)))

    def test_mismatched_economic_period_is_rejected(self):
        scenario, hostile = fixture()
        scenario["metadata"]["period"] = {"period_id":"HYDRO-2025-26","start":"2025-10-01","end":"2026-09-30","time_basis":"hydrological_year_october_september"}
        scenario["physical_accounts"]["period_ref"] = "HYDRO-2025-26"
        scenario["physical_asset_account"]["period_ref"] = "HYDRO-2025-26"
        scenario["utility_dma_subaccount"]["period_ref"] = "HYDRO-2025-26"
        scenario["economic_accounts"]["period_ref"] = "FY-2025-26"
        self.assertTrue(any("economic_accounts: period_ref" in x for x in validate_semantics(scenario, hostile)))

    def test_hydrological_period_boundaries_are_checked(self):
        scenario, hostile = fixture()
        scenario["metadata"]["period"] = {"period_id":"HYDRO-2025-26","start":"2025-01-01","end":"2025-12-31","time_basis":"hydrological_year_october_september"}
        scenario["physical_accounts"]["period_ref"] = "HYDRO-2025-26"
        scenario["physical_asset_account"]["period_ref"] = "HYDRO-2025-26"
        scenario["utility_dma_subaccount"]["period_ref"] = "HYDRO-2025-26"
        scenario["economic_accounts"]["period_ref"] = "HYDRO-2025-26"
        self.assertTrue(any("hydrological-year period must run" in x for x in validate_semantics(scenario, hostile)))

    def test_official_statistical_status_not_claimed(self):
        scenario, hostile = fixture()
        scenario["claim_disposition"]["official_statistical_status"] = "official"
        self.assertTrue(any("cannot claim official" in x for x in validate_semantics(scenario, hostile)))


if __name__ == "__main__":
    unittest.main()
