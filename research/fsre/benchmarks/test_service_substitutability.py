import copy
import json
import unittest
from pathlib import Path

from validate_service_substitutability import (
    QUALIFIED_ACCEPTED, QUALIFIED_STANDBY, INVALID, UNAVAILABLE, UNKNOWN,
    ContractError, evaluate_case, validate_fixture,
)

FIXTURE = Path(__file__).with_name("service-substitutability-fixtures-v0.1.json")


class ServiceSubstitutabilityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.payload = json.loads(FIXTURE.read_text(encoding="utf-8"))

    def test_frozen_fixture_all_expected(self):
        reports = validate_fixture(self.payload)
        self.assertEqual(len(reports), len(self.payload["cases"]))

    def test_unknown_dependency_never_passes(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["dependency_assessment"]["disposition"] = "UNKNOWN_DEPENDENCY"
        case["expected"] = {"disposition": UNKNOWN, "reason_codes": ["DEPENDENCY_LINEAGE_UNKNOWN"]}
        case["candidate"]["dependency_assessment"]["inventory_complete"] = True
        case["candidate"]["dependency_assessment"]["frontier_complete"] = True
        case["candidate"]["dependency_assessment"]["source_set_complete"] = True
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], UNKNOWN)

    def test_shared_failure_domain_is_unavailable(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["dependency_assessment"]["disposition"] = "SHARED_DEPENDENCY"
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], UNAVAILABLE)
        self.assertIn("SHARES_DECLARED_FAILURE_DOMAIN", report["reason_codes"])

    def test_pending_transfer_does_not_release_current_owner(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["handoff"]["state"] = "PENDING"
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], QUALIFIED_STANDBY)
        self.assertEqual(report["current_owner_before"], report["current_owner_after"])
        self.assertFalse(report["transfer_accepted"])

    def test_accepted_transfer_preserves_residual_components(self):
        case = copy.deepcopy(self.payload["cases"][0])
        h = case["candidate"]["handoff"]
        h.update({"state":"ACCEPTED", "accepted_by":h["intended_recipient"], "accepted_at":150,
                  "residual_components_before":["repair-A", "inspection-B"],
                  "residual_components_after":["repair-A", "inspection-B"]})
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], QUALIFIED_ACCEPTED)
        self.assertEqual(report["current_owner_after"], h["intended_recipient"])
        self.assertFalse(report["service_delivery_established"])
        self.assertFalse(report["underlying_need_resolved"])

    def test_wrong_recipient_is_invalid(self):
        case = copy.deepcopy(self.payload["cases"][0])
        h = case["candidate"]["handoff"]
        h.update({"state":"ACCEPTED", "accepted_by":"attacker", "accepted_at":150,
                  "residual_components_before":[], "residual_components_after":[]})
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertIn("TRANSFER_ACCEPTED_BY_WRONG_RECIPIENT", report["reason_codes"])

    def test_residual_loss_is_invalid(self):
        case = copy.deepcopy(self.payload["cases"][0])
        h = case["candidate"]["handoff"]
        h.update({"state":"ACCEPTED", "accepted_by":h["intended_recipient"], "accepted_at":150,
                  "residual_components_before":["repair-A"], "residual_components_after":[]})
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertIn("RESIDUAL_OBLIGATION_LOST_ON_TRANSFER", report["reason_codes"])

    def test_resource_double_allocation_fails(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["resource_allocation"]["status"] = "DOUBLE_ALLOCATED"
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], UNAVAILABLE)
        self.assertIn("RESOURCE_DOUBLE_ALLOCATION", report["reason_codes"])

    def test_insufficient_uncommitted_capacity_fails(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["capacity"]["reserved_quantity"] = 5
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], UNAVAILABLE)
        self.assertIn("INSUFFICIENT_UNCOMMITTED_CAPACITY", report["reason_codes"])

    def test_authority_expiry_fails(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["authority"]["valid_until"] = 180
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], UNAVAILABLE)
        self.assertIn("AUTHORITY_NOT_VALID_FOR_FULL_INTERVAL", report["reason_codes"])

    def test_scope_mismatch_is_invalid(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["capacity"]["cohort_id"] = "other-cohort"
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertIn("CAPACITY_SCOPE_MISMATCH", report["reason_codes"])

    def test_booleans_are_not_accepted_as_integer_capacity(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["capacity"]["quantity"] = True
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertIn("INVALID_CAPACITY_QUANTITY", report["reason_codes"])

    def test_duplicate_case_ids_rejected(self):
        payload = copy.deepcopy(self.payload)
        payload["cases"].append(copy.deepcopy(payload["cases"][0]))
        with self.assertRaises(ContractError):
            validate_fixture(payload)

    def test_no_declared_common_domain_is_not_called_independence(self):
        report = evaluate_case(self.payload["cases"][0])
        self.assertNotIn("INDEPENDENT", report["disposition"])
        self.assertIn("physical/statistical independence", report["claim_ceiling"])

    def test_provider_completion_assertion_does_not_establish_delivery(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["delivery_assertion"] = {
            "status": "PROVIDER_ASSERTED_COMPLETE",
            "independent_verification": "NOT_VERIFIED",
        }
        report = evaluate_case(case)
        self.assertFalse(report["service_delivery_established"])
        self.assertFalse(report["underlying_need_resolved"])

    def test_dependency_snapshot_digest_is_mandatory_and_typed(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["dependency_assessment"]["snapshot_digest"] = "not-a-digest"
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertIn("INVALID_DEPENDENCY_SNAPSHOT_DIGEST", report["reason_codes"])

    def test_future_evidence_frontier_cannot_silently_pass(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["dependency_assessment"]["frontier_complete"] = False
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], UNKNOWN)
        self.assertIn("DEPENDENCY_INVENTORY_OR_FRONTIER_INCOMPLETE", report["reason_codes"])

    def test_failure_domain_id_mismatch_is_invalid(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["dependency_assessment"]["failure_domain_id"] = "grid-other"
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertIn("FAILURE_DOMAIN_ID_MISMATCH", report["reason_codes"])

    def test_same_owner_is_not_a_substitute_handoff(self):
        case = copy.deepcopy(self.payload["cases"][0])
        h = case["candidate"]["handoff"]
        h["intended_recipient"] = h["current_owner"]
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertIn("INVALID_HANDOFF_PARTIES", report["reason_codes"])

    def test_untyped_residual_component_fails_closed(self):
        case = copy.deepcopy(self.payload["cases"][0])
        h = case["candidate"]["handoff"]
        h.update({"state": "ACCEPTED", "accepted_by": h["intended_recipient"], "accepted_at": 150,
                  "residual_components_before": [42], "residual_components_after": ["repair-A"]})
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertIn("INVALID_RESIDUAL_COMPONENT_LIST", report["reason_codes"])

    def test_accepted_handoff_is_separate_from_unknown_substitutability(self):
        case = copy.deepcopy(self.payload["cases"][0])
        h = case["candidate"]["handoff"]
        h.update({"state": "ACCEPTED", "accepted_by": h["intended_recipient"], "accepted_at": 150,
                  "residual_components_before": ["repair-A"], "residual_components_after": ["repair-A"]})
        case["candidate"]["dependency_assessment"]["disposition"] = "UNKNOWN_DEPENDENCY"
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], UNKNOWN)
        self.assertTrue(report["transfer_accepted"])
        self.assertEqual(report["current_owner_after"], h["intended_recipient"])
        self.assertFalse(report["service_delivery_established"])

    def test_accepted_handoff_does_not_override_shared_dependency(self):
        case = copy.deepcopy(self.payload["cases"][0])
        h = case["candidate"]["handoff"]
        h.update({"state": "ACCEPTED", "accepted_by": h["intended_recipient"], "accepted_at": 150,
                  "residual_components_before": [], "residual_components_after": []})
        case["candidate"]["dependency_assessment"]["disposition"] = "SHARED_DEPENDENCY"
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], UNAVAILABLE)
        self.assertTrue(report["transfer_accepted"])
        self.assertEqual(report["current_owner_after"], h["intended_recipient"])

    def test_invalid_scope_does_not_project_owner_transfer(self):
        case = copy.deepcopy(self.payload["cases"][0])
        h = case["candidate"]["handoff"]
        h.update({"state": "ACCEPTED", "accepted_by": h["intended_recipient"], "accepted_at": 150,
                  "residual_components_before": [], "residual_components_after": []})
        case["candidate"]["capacity"]["cohort_id"] = "wrong-cohort"
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertFalse(report["transfer_accepted"])
        self.assertEqual(report["current_owner_before"], report["current_owner_after"])

    def test_access_evidence_reference_is_required(self):
        case = copy.deepcopy(self.payload["cases"][0])
        case["candidate"]["access"]["evidence_ref"] = 17
        report = evaluate_case(case)
        self.assertEqual(report["disposition"], INVALID)
        self.assertIn("ACCESS_EVIDENCE_REFERENCE_MISSING", report["reason_codes"])


if __name__ == "__main__":
    unittest.main()
