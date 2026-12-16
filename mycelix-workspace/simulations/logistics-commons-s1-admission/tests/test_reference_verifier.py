import copy
import json
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from log_commons_s1_verify import (  # noqa: E402
    AdmissionError,
    CLAIM_CEILING,
    sha256_json,
    verify_proposal,
    verify_proposal_json,
)


def edge(edge_id, source, target, capacity, unit, base):
    return {
        "id": edge_id,
        "from": source,
        "to": target,
        "capacity": capacity,
        "capacity_unit": unit,
        "metrics": {
            "distance_metres": base,
            "elapsed_seconds": base // 10,
            "operator_cost_minor_units": base // 5,
            "user_cash_cost_minor_units": base // 8,
            "external_cost_minor_units": base // 20,
            "energy_wh": base // 4,
            "ghg_grams_co2e": base // 50,
            "safety_risk_micro_units": base // 100,
            "disruption_risk_micro_units": base // 200,
        },
    }


def build_proposal():
    network = {
        "id": "synthetic-network-01",
        "revision": "r7",
        "edges": [
            edge("e-common", "A", "H", 5, "Passengers", 1000),
            edge("e-d1", "H", "B", 3, "Passengers", 1500),
            edge("e-d2", "H", "C", 3, "Passengers", 2000),
        ],
    }
    demands = [
        {"id": "d-001", "origin": "A", "destination": "B", "quantity": 2, "quantity_unit": "Passengers"},
        {"id": "d-002", "origin": "A", "destination": "C", "quantity": 1, "quantity_unit": "Passengers"},
    ]
    manifest = {"generator": "fixed-fixture-v1", "seed": 7, "evidence_class": "synthetic"}
    metrics = {name: 0 for name in (
        "distance_metres", "elapsed_seconds", "operator_cost_minor_units",
        "user_cash_cost_minor_units", "external_cost_minor_units", "energy_wh",
        "ghg_grams_co2e", "safety_risk_micro_units", "disruption_risk_micro_units"
    )}
    usage = {}
    edge_by_id = {x["id"]: x for x in network["edges"]}
    routes = {"d-001": ["e-common", "e-d1"], "d-002": ["e-common", "e-d2"]}
    for demand in demands:
        qty = demand["quantity"]
        for edge_id in routes[demand["id"]]:
            e = edge_by_id[edge_id]
            for field, value in e["metrics"].items():
                metrics[field] += value if field in ("distance_metres", "elapsed_seconds") else value * qty
            slot = usage.setdefault(edge_id, {
                "edge_id": edge_id,
                "quantity_unit": e["capacity_unit"],
                "quantity_used": 0,
                "capacity_limit": e["capacity"],
                "demand_ids": [],
            })
            slot["quantity_used"] += qty
            slot["demand_ids"].append(demand["id"])
    capacity_uses = []
    for edge_id in sorted(usage):
        usage[edge_id]["demand_ids"].sort()
        capacity_uses.append(usage[edge_id])
    for edge_id, slot in usage.items():
        assert slot["quantity_used"] <= edge_by_id[edge_id]["capacity"]
    demand_digest = sha256_json(demands)
    scenario_digest = sha256_json(manifest)
    objective = "OperatorCostMinorUnits"
    proposal = {
        "schema": "log-commons/symtropy-transport-proposal/v0.1",
        "evidence_class": "synthetic",
        "proposal_id": "proposal-0001",
        "generated_at_ms": 1050,
        "valid_until_ms": 1900,
        "search_steps": 17,
        "producer": {
            "repository": "Luminous-Dynamics/symtropy",
            "commit": "a" * 40,
            "crate": "symtropy-transport-optimization",
        },
        "model_profile": {"id": "multimodal-static-v0", "version": "0.1", "sha256": "b" * 64},
        "scenario": {"id": "scenario-01", "manifest": manifest, "sha256": scenario_digest},
        "source_snapshot": {
            "id": "network-snapshot-01",
            "observed_at_ms": 1000,
            "valid_until_ms": 2000,
            "sha256": sha256_json(network),
            "demand_set_sha256": demand_digest,
        },
        "network_snapshot": network,
        "demands": demands,
        "currency": "ZAR",
        "objective": objective,
        "objective_value": metrics["operator_cost_minor_units"],
        "optimality_scope": "ExactOverSuppliedCandidatePools",
        "candidate_pools": [
            {"demand_id": "d-001", "completeness": "HeuristicSubset", "search_domain_id": None,
             "routes": [["e-common", "e-d1"], ["e-common", "e-d2"]]},
            {"demand_id": "d-002", "completeness": "ParetoFrontierOnly", "search_domain_id": None,
             "routes": [["e-common", "e-d2"]]},
        ],
        "assignments": [
            {"demand_id": "d-001", "route_edge_ids": ["e-common", "e-d1"]},
            {"demand_id": "d-002", "route_edge_ids": ["e-common", "e-d2"]},
        ],
        "unserved": [],
        "reported_metrics": metrics,
        "reported_capacity_uses": capacity_uses,
        "proposal_state": "PROPOSAL_ONLY",
        "claim_ceiling": CLAIM_CEILING,
    }
    proposal["source_snapshot"]["candidate_pools_sha256"] = sha256_json(proposal["candidate_pools"])
    return proposal


class ProposalVerifierTests(unittest.TestCase):
    def setUp(self):
        self.proposal = build_proposal()
        self.expected = {
            "expected_network_snapshot_sha256": self.proposal["source_snapshot"]["sha256"],
            "expected_demand_set_sha256": self.proposal["source_snapshot"]["demand_set_sha256"],
            "expected_candidate_pools_sha256": self.proposal["source_snapshot"]["candidate_pools_sha256"],
            "expected_scenario_sha256": self.proposal["scenario"]["sha256"],
            "expected_model_profile_sha256": self.proposal["model_profile"]["sha256"],
        }

    def verify(self, proposal=None, **overrides):
        args = {**self.expected, "now_ms": 1200}
        args.update(overrides)
        return verify_proposal(proposal or self.proposal, **args)

    def test_accepts_valid_proposal_without_granting_authority(self):
        result = self.verify()
        self.assertEqual(result["disposition"], "ACCEPTED_NONAUTHORITATIVE_PROPOSAL")
        self.assertIn("NO_DISPATCH_AUTHORIZATION", result["non_authorities"])
        self.assertEqual(result["producer_authentication"], "NOT_EVALUATED_BY_THIS_REFERENCE_VERIFIER")

    def test_recomputes_shared_edge_capacity_across_distinct_demands(self):
        result = self.verify()
        common = next(x for x in result["recomputed_capacity_uses"] if x["edge_id"] == "e-common")
        self.assertEqual(common["quantity_used"], 3)
        self.assertEqual(common["demand_ids"], ["d-001", "d-002"])

    def test_rejects_edge_overcapacity_even_if_reported_ledger_is_forged(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["network_snapshot"]["edges"][0]["capacity"] = 2
        proposal["source_snapshot"]["sha256"] = sha256_json(proposal["network_snapshot"])
        self.expected["expected_network_snapshot_sha256"] = proposal["source_snapshot"]["sha256"]
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "EDGE_CAPACITY_EXCEEDED")

    def test_rejects_forged_metric_totals(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["reported_metrics"]["energy_wh"] += 1
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "AGGREGATE_METRIC_MISMATCH")

    def test_rejects_omitted_demand(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["assignments"].pop()
        proposal["reported_metrics"] = {k: 0 for k in proposal["reported_metrics"]}
        proposal["objective_value"] = 0
        proposal["reported_capacity_uses"] = []
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "DEMAND_COVERAGE_INCOMPLETE")

    def test_rejects_route_not_in_candidate_pool(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["assignments"][0]["route_edge_ids"] = ["e-d1", "e-common"]
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "ROUTE_NOT_IN_CANDIDATE_POOL")

    def test_rejects_disconnected_route(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["candidate_pools"][0]["routes"] = [["e-common", "e-d1"], ["e-d1", "e-common"]]
        proposal["source_snapshot"]["candidate_pools_sha256"] = sha256_json(proposal["candidate_pools"])
        self.expected["expected_candidate_pools_sha256"] = proposal["source_snapshot"]["candidate_pools_sha256"]
        proposal["assignments"][0]["route_edge_ids"] = ["e-d1", "e-common"]
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "DISCONNECTED_ROUTE")

    def test_stale_external_snapshot_is_indeterminate(self):
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(expected_network_snapshot_sha256="0" * 64)
        self.assertEqual(ctx.exception.disposition, "INDETERMINATE")

    def test_expired_snapshot_is_indeterminate(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["valid_until_ms"] = 3000
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal, now_ms=2500)
        self.assertEqual(ctx.exception.code, "STALE_SOURCE_SNAPSHOT")
        self.assertEqual(ctx.exception.disposition, "INDETERMINATE")

    def test_preserves_explicit_unserved_demand(self):
        proposal = copy.deepcopy(self.proposal)
        third = {"id": "d-003", "origin": "A", "destination": "D", "quantity": 1, "quantity_unit": "Passengers"}
        proposal["demands"].append(third)
        proposal["source_snapshot"]["demand_set_sha256"] = sha256_json(proposal["demands"])
        self.expected["expected_demand_set_sha256"] = proposal["source_snapshot"]["demand_set_sha256"]
        proposal["candidate_pools"].append({"demand_id": "d-003", "completeness": "Unknown", "search_domain_id": None,
                                            "routes": [["e-common", "e-d1"]]})
        proposal["source_snapshot"]["candidate_pools_sha256"] = sha256_json(proposal["candidate_pools"])
        self.expected["expected_candidate_pools_sha256"] = proposal["source_snapshot"]["candidate_pools_sha256"]
        proposal["unserved"] = [{"demand_id": "d-003", "reason": "NO_FEASIBLE_ASSIGNMENT"}]
        result = self.verify(proposal)
        self.assertEqual(result["unserved_demand_count"], 1)

    def test_never_promotes_caller_exhaustiveness_to_global_optimality(self):
        proposal = copy.deepcopy(self.proposal)
        for pool in proposal["candidate_pools"]:
            pool["completeness"] = "ExhaustiveWithinDeclaredSearch"
            pool["search_domain_id"] = "declared-domain-v1"
        proposal["source_snapshot"]["candidate_pools_sha256"] = sha256_json(proposal["candidate_pools"])
        self.expected["expected_candidate_pools_sha256"] = proposal["source_snapshot"]["candidate_pools_sha256"]
        proposal["optimality_scope"] = "ExactOverCallerAssertedSearchDomains"
        result = self.verify(proposal)
        self.assertEqual(result["optimality_scope"], "ExactOverCallerAssertedSearchDomains")
        self.assertNotIn("GLOBAL_NETWORK_OPTIMAL", result["claim_ceiling"])

    def test_rejects_proposal_as_dispatch_authorization(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["proposal_state"] = "DISPATCH_AUTHORIZED"
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "INVALID_PROPOSAL_STATE")

    def test_rejects_candidate_pool_scope_overclaim(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["optimality_scope"] = "ExactOverCallerAssertedSearchDomains"
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "OPTIMALITY_SCOPE_MISMATCH")

    def test_rejects_mismatched_capacity_ledger(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["reported_capacity_uses"][0]["quantity_used"] += 1
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "CAPACITY_LEDGER_MISMATCH")

    def test_rejects_duplicate_json_keys(self):
        from log_commons_s1_verify import load_json_strict
        with self.assertRaises(AdmissionError) as ctx:
            load_json_strict('{"proposal_id":"a","proposal_id":"b"}')
        self.assertEqual(ctx.exception.code, "DUPLICATE_JSON_KEY")


    def test_rejects_unrecognized_evidence_class(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["evidence_class"] = "verified-physical" 
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "INVALID_EVIDENCE_CLASS")

    def test_model_profile_mismatch_is_indeterminate(self):
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(expected_model_profile_sha256="c" * 64)
        self.assertEqual(ctx.exception.disposition, "INDETERMINATE")

    def test_rejects_scenario_manifest_digest_tampering(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["scenario"]["manifest"]["seed"] = 999
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "SCENARIO_DIGEST_MISMATCH")

    def test_rejects_duplicate_edge_identity(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["network_snapshot"]["edges"].append(copy.deepcopy(proposal["network_snapshot"]["edges"][0]))
        proposal["network_snapshot"]["edges"].sort(key=lambda x: x["id"])
        proposal["source_snapshot"]["sha256"] = sha256_json(proposal["network_snapshot"])
        self.expected["expected_network_snapshot_sha256"] = proposal["source_snapshot"]["sha256"]
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "DUPLICATE_EDGE_ID")

    def test_rejects_demand_classified_as_assigned_and_unserved(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["unserved"] = [{"demand_id": "d-001", "reason": "CONFLICT"}]
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "DEMAND_DOUBLE_CLASSIFIED")

    def test_rejects_forged_objective_value(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["objective_value"] += 1
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "OBJECTIVE_VALUE_MISMATCH")

    def test_candidate_pool_input_digest_is_bound(self):
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(expected_candidate_pools_sha256="d" * 64)
        self.assertEqual(ctx.exception.disposition, "INDETERMINATE")

    def test_rejects_capacity_unit_mismatch(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["network_snapshot"]["edges"][0]["capacity_unit"] = "Tonnes"
        proposal["source_snapshot"]["sha256"] = sha256_json(proposal["network_snapshot"])
        self.expected["expected_network_snapshot_sha256"] = proposal["source_snapshot"]["sha256"]
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "CAPACITY_UNIT_MISMATCH")


    def test_strict_json_entrypoint_verifies_parsed_proposal(self):
        raw = json.dumps(self.proposal, sort_keys=True, separators=(",", ":"))
        result = verify_proposal_json(raw, now_ms=1200, **self.expected)
        self.assertEqual(result["disposition"], "ACCEPTED_NONAUTHORITATIVE_PROPOSAL")

    def test_rejects_proposal_validity_that_outlives_source(self):
        proposal = copy.deepcopy(self.proposal)
        proposal["valid_until_ms"] = 2100
        with self.assertRaises(AdmissionError) as ctx:
            self.verify(proposal)
        self.assertEqual(ctx.exception.code, "PROPOSAL_OUTLIVES_SOURCE")


if __name__ == "__main__":
    unittest.main()
