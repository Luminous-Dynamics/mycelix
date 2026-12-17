import copy
import json
import pathlib
import unittest

from capability_composition import Disposition, evaluate_case, audit_resilience_alternatives

ROOT = pathlib.Path(__file__).parent
CASES = json.loads((ROOT / "fixtures" / "composition_cases.json").read_text())
BASE = json.loads((ROOT / "fixtures" / "base_factory_case.json").read_text())


def materialize(descriptor):
    case = copy.deepcopy(BASE)
    case["case_id"] = descriptor["case_id"]
    m = descriptor.get("mutations", {})
    claim = case["evidence"]["capability_claims"][0]
    pool = case["evidence"]["capacity_pools"][0]
    booking = case["evidence"]["reservations"][0]
    req = case["routes"][0]["requirements"][0]
    if "claim_site" in m: claim["site_id"] = m["claim_site"]
    if "claim_valid_until" in m: claim["valid_until"] = m["claim_valid_until"]
    if "claim_state" in m: claim["evidence_state"] = m["claim_state"]
    if "claim_scope_digest" in m: claim["scope_digest"] = m["claim_scope_digest"]
    if "qualification_state" in m: claim["qualification_state"] = m["qualification_state"]
    if "claim_issuer_role" in m: claim["issuer_role"] = m["claim_issuer_role"]
    if "claim_type" in m: claim["claim_type"] = m["claim_type"]
    if "claim_authorized_for_type" in m: claim["issuer_authorized_for_claim_type"] = m["claim_authorized_for_type"]
    if "booking_capacity_revision" in m: booking["capacity_revision"] = m["booking_capacity_revision"]
    if "pool_issuer_role" in m: pool["issuer_role"] = m["pool_issuer_role"]
    if m.get("remove_reservation"): case["evidence"]["reservations"].clear()
    if "reservation_state" in m: booking["state"] = m["reservation_state"]
    if "capacity" in m: pool["segments"][0]["capacity"] = m["capacity"]
    if m.get("add_competing_reservation"):
        case["evidence"]["reservations"].append({
            "reservation_id":"res-competing", "order_id":"order-b", "site_id":"coega-site-01",
            "resource_id":"hv-test-bay-01", "scope_digest":"sha256:scope-a", "unit":"test_bay_slots",
            "start":100, "end":200, "quantity":1, "state":"COMMITTED", "owner_authorized":True,
            "authorization_ref":"owner-receipt-02", "booking_authority_role":"resource_owner",
            "capacity_revision":"cap-rev-3", "valid_from":0, "valid_until":500, "revoked":False})
    if "capacity_semantics" in m: req["capacity_semantics"] = m["capacity_semantics"]
    if "pool_unit" in m: pool["unit"] = m["pool_unit"]
    if "pool_capacity_kind" in m: pool["capacity_kind"] = m["pool_capacity_kind"]
    if "pool_valid_until" in m: pool["valid_until"] = m["pool_valid_until"]
    if m.get("add_valid_alternative_route") or m.get("add_mismatched_alternative_route"):
        cap_b = copy.deepcopy(claim)
        cap_b.update({"claim_id":"cap-b", "site_id":"coega-site-01", "resource_id":"hv-test-bay-02"})
        pool_b = copy.deepcopy(pool)
        pool_b.update({"pool_id":"pool-b", "resource_id":"hv-test-bay-02", "site_id":"coega-site-01"})
        res_b = copy.deepcopy(booking)
        res_b.update({"reservation_id":"res-b", "resource_id":"hv-test-bay-02", "order_id":"order-a", "state":"COMMITTED", "owner_authorized":True, "revoked":False})
        case["evidence"]["capability_claims"].append(cap_b)
        case["evidence"]["capacity_pools"].append(pool_b)
        case["evidence"]["reservations"].append(res_b)
        req_b = copy.deepcopy(req)
        req_b.update({"requirement_id":"req-b", "resource_id":"hv-test-bay-02", "capability_claim_id":"cap-b", "capacity_pool_id":"pool-b", "reservation_id":"res-b"})
        if m.get("add_mismatched_alternative_route"):
            case["evidence"]["capability_claims"][-1]["site_id"] = "wrong-site"
            case["evidence"]["capability_claims"][0]["site_id"] = "wrong-site"
        case["routes"].append({"route_id":"route-b", "requirements":[req_b]})
        if m.get("add_valid_alternative_route"):
            case["evidence"]["capability_claims"][0]["site_id"] = "wrong-site"
    if m.get("add_adjacent_reservation"):
        adjacent = copy.deepcopy(booking)
        adjacent.update({"reservation_id":"res-before", "order_id":"order-before", "start":50, "end":100, "quantity":2})
        case["evidence"]["reservations"].append(adjacent)
    if m.get("duplicate_reservation"):
        case["evidence"]["reservations"].append(copy.deepcopy(booking))
    if m.get("duplicate_reservation_outside_window"):
        duplicate = copy.deepcopy(booking)
        duplicate.update({"start":250, "end":300, "order_id":"order-later"})
        case["evidence"]["reservations"].append(duplicate)
    if m.get("truncate_capacity_segments"):
        pool["segments"] = [{"start":0, "end":400, "capacity":2}]
    if m.get("reservation_revoked"): booking["revoked"] = True
    if m.get("add_missing_and_requirement"):
        missing = copy.deepcopy(req)
        missing.update({"requirement_id":"req-missing", "capability_claim_id":"cap-missing"})
        case["routes"][0]["requirements"].append(missing)
    return case


class CompositionConformanceTests(unittest.TestCase):
    def assert_case(self, case_id, expected):
        descriptor = next(c for c in CASES if c["case_id"] == case_id)
        result = evaluate_case(materialize(descriptor))
        self.assertEqual(result.disposition, Disposition(expected), result.to_dict())

    def test_expected_labels_match_every_frozen_case(self):
        for descriptor in CASES:
            with self.subTest(case=descriptor["case_id"]):
                result = evaluate_case(materialize(descriptor))
                self.assertEqual(result.disposition.value, descriptor["expected"], result.to_dict())

    def test_valid_cross_owner_composition(self): self.assert_case("CC-001", "FEASIBLE")
    def test_wrong_site_is_hard_scope_mismatch(self): self.assert_case("CC-002", "INFEASIBLE")
    def test_expired_passport_abstains(self): self.assert_case("CC-003", "UNKNOWN")
    def test_self_declaration_does_not_qualify(self): self.assert_case("CC-004", "UNKNOWN")
    def test_exact_scope_digest_mismatch_is_hard_mismatch(self): self.assert_case("CC-005", "INFEASIBLE")
    def test_missing_owner_reservation_is_unknown(self): self.assert_case("CC-006", "UNKNOWN")
    def test_pending_hold_is_not_committed_reservation(self): self.assert_case("CC-007", "UNKNOWN")
    def test_over_capacity_booking_is_infeasible(self): self.assert_case("CC-008", "INFEASIBLE")
    def test_throughput_rate_not_concurrency_capacity(self): self.assert_case("CC-009", "UNSUPPORTED")
    def test_capacity_unit_mismatch_blocks(self): self.assert_case("CC-010", "INFEASIBLE")
    def test_stale_capacity_evidence_abstains(self): self.assert_case("CC-011", "UNKNOWN")
    def test_or_route_can_succeed_when_first_route_fails(self):
        result = evaluate_case(materialize(next(c for c in CASES if c["case_id"] == "CC-012")))
        self.assertEqual(result.disposition, Disposition.FEASIBLE)
        self.assertEqual(result.selected_route_id, "route-b")
    def test_all_or_routes_blocked_is_infeasible(self): self.assert_case("CC-013", "INFEASIBLE")
    def test_half_open_adjacent_reservations_do_not_overlap(self): self.assert_case("CC-014", "FEASIBLE")
    def test_duplicate_booking_reference_is_unknown(self): self.assert_case("CC-015", "UNKNOWN")
    def test_incomplete_capacity_window_is_unknown(self): self.assert_case("CC-016", "UNKNOWN")
    def test_revoked_reservation_is_unknown(self): self.assert_case("CC-017", "UNKNOWN")
    def test_multiple_requirements_are_and_composed(self): self.assert_case("CC-018", "UNKNOWN")
    def test_pool_cannot_label_throughput_as_concurrent_slots(self): self.assert_case("CC-019", "UNSUPPORTED")
    def test_duplicate_reservation_outside_window_is_still_ambiguous(self): self.assert_case("CC-020", "UNKNOWN")
    def test_independent_verification_without_qualification_does_not_pass(self): self.assert_case("CC-021", "UNKNOWN")
    def test_qualification_issuer_role_must_match(self): self.assert_case("CC-022", "INFEASIBLE")
    def test_stale_capacity_revision_invalidates_booking(self): self.assert_case("CC-023", "UNKNOWN")
    def test_wrong_capacity_issuer_role_remains_unknown(self): self.assert_case("CC-024", "UNKNOWN")

    def test_route_and_evidence_input_order_invariance(self):
        descriptor = next(c for c in CASES if c["case_id"] == "CC-001")
        case = materialize(descriptor)
        expected = evaluate_case(case).to_dict()
        case["evidence"]["capability_claims"].reverse()
        case["evidence"]["capacity_pools"].reverse()
        case["evidence"]["reservations"].reverse()
        case["routes"].reverse()
        actual = evaluate_case(case).to_dict()
        self.assertEqual(actual["disposition"], expected["disposition"])
        self.assertEqual(actual["selected_route_id"], expected["selected_route_id"])

    def test_shared_upstream_cut_set_defeats_naive_dual_sourcing(self):
        graph = {"supplier_paths": [
            {"target":"inverter-controller", "supplier_id":"supplier-a", "qualified":True, "upstream_roots":["chip-fab-x", "firmware-root"]},
            {"target":"inverter-controller", "supplier_id":"supplier-b", "qualified":True, "upstream_roots":["chip-fab-x", "firmware-root"]}]}
        result = audit_resilience_alternatives(graph, "inverter-controller")
        self.assertFalse(result["independent_alternatives"])
        self.assertEqual(result["blockers"], ["SHARED_UPSTREAM_CUT_SET"])

    def test_disjoint_qualified_paths_are_independent_in_this_graph_model(self):
        graph = {"supplier_paths": [
            {"target":"transformer-bushing", "supplier_id":"supplier-a", "qualified":True, "upstream_roots":["root-a", "root-b"]},
            {"target":"transformer-bushing", "supplier_id":"supplier-b", "qualified":True, "upstream_roots":["root-c", "root-d"]}]}
        result = audit_resilience_alternatives(graph, "transformer-bushing")
        self.assertTrue(result["independent_alternatives"])

    def test_supplier_paths_with_same_supplier_identity_are_not_independent(self):
        graph = {"supplier_paths": [
            {"target":"transformer-bushing", "supplier_id":"supplier-a", "qualified":True, "upstream_roots":["root-a"]},
            {"target":"transformer-bushing", "supplier_id":"supplier-a", "qualified":True, "upstream_roots":["root-b"]}]}
        result = audit_resilience_alternatives(graph, "transformer-bushing")
        self.assertFalse(result["independent_alternatives"])
        self.assertEqual(result["blockers"], ["DUPLICATE_SUPPLIER_ID"])

    def test_single_supplier_is_not_dual_sourced(self):
        graph = {"supplier_paths": [{"target":"transformer-bushing", "supplier_id":"supplier-a", "qualified":True, "upstream_roots":["root-a"]}]}
        result = audit_resilience_alternatives(graph, "transformer-bushing")
        self.assertFalse(result["independent_alternatives"])
        self.assertEqual(result["blockers"], ["INSUFFICIENT_QUALIFIED_PATHS"])

    def test_missing_dependency_roots_remains_unknown(self):
        graph = {"supplier_paths": [
            {"target":"transformer-bushing", "supplier_id":"supplier-a", "qualified":True, "upstream_roots":["root-a"]},
            {"target":"transformer-bushing", "supplier_id":"supplier-b", "qualified":True, "upstream_roots":[]}]}
        result = audit_resilience_alternatives(graph, "transformer-bushing")
        self.assertIsNone(result["independent_alternatives"])
        self.assertEqual(result["blockers"], ["INDEPENDENCE_EVIDENCE_INCOMPLETE"])

    def test_pairwise_shared_roots_detected_even_without_global_intersection(self):
        # A naive intersection across every path is empty here, although A/B
        # and B/C each share a critical upstream root.
        graph = {"supplier_paths": [
            {"target":"power-module", "supplier_id":"supplier-a", "qualified":True, "upstream_roots":["root-a", "shared-ab"]},
            {"target":"power-module", "supplier_id":"supplier-b", "qualified":True, "upstream_roots":["shared-ab", "shared-bc"]},
            {"target":"power-module", "supplier_id":"supplier-c", "qualified":True, "upstream_roots":["shared-bc", "root-c"]}]}
        result = audit_resilience_alternatives(graph, "power-module")
        self.assertFalse(result["independent_alternatives"])
        self.assertEqual(result["shared_roots"], ["shared-ab", "shared-bc"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
