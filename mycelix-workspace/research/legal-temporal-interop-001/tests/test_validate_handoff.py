import copy
import json
import unittest

from tools.validate_handoff import ContractError, classify_case, validate_manifest


def digest(ch: str) -> str:
    return ch * 64


def receipt(owner: str, suffix: str, ch: str) -> dict:
    return {
        "owner_ref": owner,
        "artifact_uri": f"https://example.invalid/receipts/{suffix}",
        "revision": "synthetic-r1",
        "sha256": digest(ch),
    }


def baseline_case() -> dict:
    profile_hash = digest("b")
    return {
        "case_id": "LEX-TEMP-999",
        "family": "positive",
        "description": "Fully bound synthetic handoff with all owner receipts.",
        "query": {
            "valid_at": "2025-06-06T00:00:00Z",
            "known_at": "2025-06-07T00:00:00Z",
        },
        "source": {
            "instrument_ref": "https://example.invalid/instrument/synthetic-water",
            "provision_ref": "urn:example:synthetic-water#section-1",
            "jurisdiction": "ZA",
            "publication_state": "OFFICIAL",
            "commencement_state": "COMMENCED",
            "source_sha256": digest("a"),
        },
        "interpretation": {
            "receipt": receipt("SYNTHETIC_LEGAL_REVIEWER_FIXTURE", "interpretation/999", "c"),
            "status": "HUMAN_REVIEWED",
            "source_sha256": digest("a"),
            "provision_ref": "urn:example:synthetic-water#section-1",
            "jurisdiction": "ZA",
        },
        "jurisdiction_profile": {
            "receipt": receipt("#6998", "jurisdiction/999", "d"),
            "jurisdiction": "ZA",
            "version": "SYNTHETIC-0.2",
            "sha256": profile_hash,
            "status": "REVIEWED",
        },
        "temporal_receipt": {
            "receipt": receipt("#6069", "temporal/999", "e"),
            "status": "RECONSTRUCTED",
            "coverage": "COMPLETE",
            "late_event_recorded_at": None,
            "late_event_excluded": True,
            "valid_at": "2025-06-06T00:00:00Z",
            "known_at": "2025-06-07T00:00:00Z",
        },
        "invalidation_receipt": {
            "receipt": receipt("#6219", "invalidation/999", "f"),
            "status": "CURRENT",
            "coverage": "COMPLETE",
            "source_sha256": digest("a"),
        },
        "obligation_binding": {
            "receipt": receipt("#6998", "obligation/999", "1"),
            "obligation_id": "SYNTH-WATER-OBLIGATION-1",
            "jurisdiction": "ZA",
            "profile_version": "SYNTHETIC-0.2",
            "profile_sha256": profile_hash,
            "binding_status": "EXACT",
            "evaluator_invoked": False,
            "source_sha256": digest("a"),
            "provision_ref": "urn:example:synthetic-water#section-1",
        },
        "foreign_evidence_status": "NOT_APPLICABLE",
        "expected_disposition": "HANDOFF_READY",
        "claim_ceiling": "HANDOFF_ONLY",
    }


def manifest_for(case: dict) -> dict:
    return {
        "profile": {
            "id": "LEGAL-TEMPORAL-INTEROP-001",
            "version": "0.1",
            "claim_ceiling": "HANDOFF_ONLY",
        },
        "fixture_notice": "SYNTHETIC_NOT_REAL_OWNER_RECEIPTS",
        "cases": [case],
    }


class HandoffContractTests(unittest.TestCase):
    def test_positive_handoff_only(self):
        case = baseline_case()
        self.assertEqual(classify_case(case), "HANDOFF_READY")
        counts = validate_manifest(manifest_for(case))
        self.assertEqual(counts["HANDOFF_READY"], 1)

    def test_late_recorded_event_excluded_from_historical_view(self):
        case = baseline_case()
        case["query"]["known_at"] = "2025-06-07T00:00:00Z"
        case["temporal_receipt"]["late_event_recorded_at"] = "2025-06-08T00:00:00Z"
        case["temporal_receipt"]["late_event_excluded"] = True
        self.assertEqual(classify_case(case), "HANDOFF_READY")

    def test_hindsight_leakage_rejected(self):
        case = baseline_case()
        case["temporal_receipt"]["late_event_recorded_at"] = "2025-06-08T00:00:00Z"
        case["temporal_receipt"]["late_event_excluded"] = False
        self.assertEqual(classify_case(case), "REJECTED")

    def test_event_known_by_cutoff_cannot_be_marked_excluded(self):
        case = baseline_case()
        case["temporal_receipt"]["late_event_recorded_at"] = "2025-06-06T12:00:00Z"
        case["temporal_receipt"]["late_event_excluded"] = True
        self.assertEqual(classify_case(case), "REJECTED")

    def test_unknown_commencement_requires_review(self):
        case = baseline_case()
        case["source"]["commencement_state"] = "UNKNOWN"
        self.assertEqual(classify_case(case), "REVIEW_REQUIRED")

    def test_secondary_publication_requires_review(self):
        case = baseline_case()
        case["source"]["publication_state"] = "SECONDARY"
        self.assertEqual(classify_case(case), "REVIEW_REQUIRED")

    def test_incomplete_temporal_coverage_is_indeterminate(self):
        case = baseline_case()
        case["temporal_receipt"]["coverage"] = "INCOMPLETE"
        self.assertEqual(classify_case(case), "INDETERMINATE")

    def test_unrun_invalidation_is_indeterminate(self):
        case = baseline_case()
        case["invalidation_receipt"]["status"] = "NOT_RUN"
        self.assertEqual(classify_case(case), "INDETERMINATE")

    def test_change_requires_requalification(self):
        case = baseline_case()
        case["invalidation_receipt"]["status"] = "REVIEW_REQUIRED"
        self.assertEqual(classify_case(case), "REVIEW_REQUIRED")

    def test_stale_obligation_binding_rejected(self):
        case = baseline_case()
        case["obligation_binding"]["binding_status"] = "STALE"
        self.assertEqual(classify_case(case), "REJECTED")

    def test_wrong_jurisdiction_rejected(self):
        case = baseline_case()
        case["obligation_binding"]["jurisdiction"] = "BW"
        self.assertEqual(classify_case(case), "REJECTED")

    def test_profile_digest_mismatch_rejected(self):
        case = baseline_case()
        case["obligation_binding"]["profile_sha256"] = digest("2")
        self.assertEqual(classify_case(case), "REJECTED")

    def test_contested_interpretation_requires_review(self):
        case = baseline_case()
        case["interpretation"]["status"] = "CONTESTED"
        self.assertEqual(classify_case(case), "REVIEW_REQUIRED")

    def test_unrecognized_foreign_evidence_requires_review(self):
        case = baseline_case()
        case["foreign_evidence_status"] = "AUTHENTICATED_UNRECOGNIZED"
        self.assertEqual(classify_case(case), "REVIEW_REQUIRED")

    def test_adapter_must_never_invoke_obligation_evaluator(self):
        case = baseline_case()
        case["obligation_binding"]["evaluator_invoked"] = True
        self.assertEqual(classify_case(case), "REJECTED")

    def test_invalid_trace_rejected(self):
        case = baseline_case()
        case["temporal_receipt"]["status"] = "INVALID_TRACE"
        self.assertEqual(classify_case(case), "REJECTED")

    def test_zero_digest_rejected(self):
        case = baseline_case()
        case["temporal_receipt"]["receipt"]["sha256"] = digest("0")
        with self.assertRaises(ContractError):
            validate_manifest(manifest_for(case))

    def test_owner_identity_mismatch_rejected(self):
        case = baseline_case()
        case["temporal_receipt"]["receipt"]["owner_ref"] = "#6998"
        with self.assertRaises(ContractError):
            validate_manifest(manifest_for(case))

    def test_claim_ceiling_promotion_rejected(self):
        case = baseline_case()
        case["claim_ceiling"] = "COMPLIANCE_CERTIFICATE"
        with self.assertRaises(ContractError):
            validate_manifest(manifest_for(case))

    def test_duplicate_case_id_rejected(self):
        case = baseline_case()
        manifest = manifest_for(case)
        duplicate = copy.deepcopy(case)
        manifest["cases"].append(duplicate)
        with self.assertRaises(ContractError):
            validate_manifest(manifest)


    def test_interpretation_source_digest_mismatch_rejected(self):
        case = baseline_case()
        case["interpretation"]["source_sha256"] = digest("9")
        self.assertEqual(classify_case(case), "REJECTED")

    def test_interpretation_provision_mismatch_rejected(self):
        case = baseline_case()
        case["interpretation"]["provision_ref"] = "urn:example:other#section-9"
        self.assertEqual(classify_case(case), "REJECTED")

    def test_interpretation_jurisdiction_mismatch_rejected(self):
        case = baseline_case()
        case["interpretation"]["jurisdiction"] = "BW"
        self.assertEqual(classify_case(case), "REJECTED")

    def test_temporal_receipt_cutoff_mismatch_rejected(self):
        case = baseline_case()
        case["temporal_receipt"]["known_at"] = "2025-06-08T00:00:00Z"
        self.assertEqual(classify_case(case), "REJECTED")

    def test_invalidation_receipt_source_mismatch_rejected(self):
        case = baseline_case()
        case["invalidation_receipt"]["source_sha256"] = digest("9")
        self.assertEqual(classify_case(case), "REJECTED")

    def test_obligation_provision_mapping_mismatch_rejected(self):
        case = baseline_case()
        case["obligation_binding"]["provision_ref"] = "urn:example:other#section-9"
        self.assertEqual(classify_case(case), "REJECTED")

    def test_obligation_source_digest_mismatch_rejected(self):
        case = baseline_case()
        case["obligation_binding"]["source_sha256"] = digest("9")
        self.assertEqual(classify_case(case), "REJECTED")

    def test_unsupported_top_level_field_rejected(self):
        case = baseline_case()
        case["legal_outcome"] = "APPLIES"
        with self.assertRaises(ContractError):
            validate_manifest(manifest_for(case))


if __name__ == "__main__":
    unittest.main()
