import json
from pathlib import Path
import jsonschema
import copy
import unittest

from tools.validate_tck import (
    ContractError, authority_result, classify_case, permission_result,
    translation_result, validate_manifest
)


def d(ch):
    return ch * 64


def baseline():
    p = {
        "decision": "ALLOWED", "source_id": "SYNTH-LEGAL-SOURCE-001",
        "content_version": "v1", "content_sha256": d("2"), "terms_version": "terms-v1", "terms_sha256": d("1"),
        "operation": "manual_discovery", "purpose": "legal_research",
        "deployment_class": "research_sandbox", "territory": "ZA",
        "grant": {
            "source_id": "SYNTH-LEGAL-SOURCE-001", "content_version": "v1", "content_sha256": d("2"),
            "terms_version": "terms-v1", "terms_sha256": d("1"),
            "permitted_operations": ["manual_discovery"],
            "permitted_purposes": ["legal_research"],
            "permitted_deployment_classes": ["research_sandbox"],
            "permitted_territories": ["ZA"],
            "valid_from": "2026-01-01T00:00:00Z", "valid_until": "2027-01-01T00:00:00Z"
        }, "terms_current": True
    }
    t = {
        "source_profile": "AKN-3.1", "source_version": "3.1", "source_sha256": d("2"),
        "target_profile": "MYC-LEGAL-ENVELOPE", "target_version": "0.1",
        "mapping_version": "map-v1", "mapping_sha256": d("3"), "target_profile_sha256": d("4"),
        "source_fields": ["provision_ref", "jurisdiction", "effective_time", "exception"],
        "preserved_fields": ["provision_ref", "jurisdiction", "effective_time", "exception"],
        "normalized_fields": [], "narrowed_fields": [], "widened_fields": [],
        "unmapped_fields": [], "dropped_fields": [], "synthesized_fields": [],
        "loss_class": "Lossless", "has_conflicts": False, "preserves_conflicts": False,
        "unknown_collapsed": False, "qualifier_dropped": False, "reservation_dropped": False,
        "timezone_dropped": False, "namespace_dropped": False, "invented_mapping": False,
        "asserted_legal_equivalence": False, "asserted_authority_equivalence": False,
        "mapping_implemented": True
    }
    a = {
        "source_authority": "OFFICIAL", "status_source_profile": "SYNTH-OFFICIAL-STATUS",
        "status_source_sha256": d("5"), "instrument_sha256": d("2"),
        "instrument_id": "SYNTH-INSTRUMENT-001", "status_instrument_id": "SYNTH-INSTRUMENT-001",
        "instrument_class": "DomesticEnactment", "jurisdiction": "ZA", "status_jurisdiction": "ZA",
        "instrument_status": "IN_FORCE", "local_enactment_status": "ENACTED",
        "verified_at": "2026-12-01T00:00:00Z", "currentness_valid_until": "2027-01-01T00:00:00Z",
        "reservations_required": False, "reservations_recorded": False,
        "territorial_extension_required": False, "territorial_extension_recorded": False,
        "matter_applicability": "NOT_ASSESSED", "claimed_in_force": False, "claimed_matter_applies": False
    }
    return {
        "case_id": "LEGAL-TCK-999", "family": "positive",
        "description": "Baseline synthetic permission, transform and status handoff.",
        "as_of": "2026-12-18T08:00:00Z", "permission": p, "translation": t, "authority": a,
        "expected": {
            "permission": "PERMITTED_FOR_DECLARED_OPERATION",
            "translation": "REPRESENTATION_ONLY", "authority": "STATUS_REVIEWED"
        }, "claim_ceiling": "LEGAL_INTEROP_TCK_ONLY"
    }


def manifest(case):
    return {
        "profile": {"id": "LEGAL-INTEROP-TCK-001", "version": "0.1", "claim_ceiling": "LEGAL_INTEROP_TCK_ONLY"},
        "fixture_notice": "SYNTHETIC_NO_REAL_LEGAL_CONTENT_OR_PERMISSION_RECEIPTS",
        "cases": [case]
    }


class LegalInteropTCKTests(unittest.TestCase):

    def test_schema_required_arrays_are_unique(self):
        def walk(value):
            if isinstance(value, dict):
                if "required" in value:
                    self.assertEqual(len(value["required"]), len(set(value["required"])))
                for child in value.values():
                    walk(child)
            elif isinstance(value, list):
                for child in value:
                    walk(child)
        root = Path(__file__).resolve().parents[1]
        schema = json.loads((root / "schemas" / "legal-interop-tck-v0.1.schema.json").read_text())
        walk(schema)

    def test_draft_2020_12_schema_accepts_committed_fixture(self):
        root = Path(__file__).resolve().parents[1]
        schema = json.loads((root / "schemas" / "legal-interop-tck-v0.1.schema.json").read_text())
        fixture = json.loads((root / "fixtures" / "legal-interop-tck-v0.1.json").read_text())
        jsonschema.Draft202012Validator.check_schema(schema)
        errors = list(jsonschema.Draft202012Validator(schema).iter_errors(fixture))
        self.assertEqual(errors, [])

    def test_baseline_keeps_three_axes_independent(self):
        c = baseline()
        self.assertEqual(classify_case(c), c["expected"])
        self.assertEqual(validate_manifest(manifest(c))["permission"]["PERMITTED_FOR_DECLARED_OPERATION"], 1)

    def test_unknown_permission_is_not_allowed(self):
        c = baseline(); c["permission"]["decision"] = "UNKNOWN"
        self.assertEqual(permission_result(c["permission"], __import__("datetime").datetime.fromisoformat("2026-12-18T08:00:00+00:00")), "INDETERMINATE")

    def test_denied_permission_stays_denied(self):
        c = baseline(); c["permission"]["decision"] = "DENIED"
        self.assertEqual(permission_result(c["permission"], __import__("datetime").datetime.fromisoformat("2026-12-18T08:00:00+00:00")), "DENIED")

    def test_operation_scope_widening_rejected(self):
        c = baseline(); c["permission"]["operation"] = "model_training"
        self.assertEqual(permission_result(c["permission"], __import__("datetime").datetime.fromisoformat("2026-12-18T08:00:00+00:00")), "REJECTED")

    def test_content_version_mismatch_rejected(self):
        c = baseline(); c["permission"]["content_version"] = "v2"
        self.assertEqual(permission_result(c["permission"], __import__("datetime").datetime.fromisoformat("2026-12-18T08:00:00+00:00")), "REJECTED")

    def test_terms_digest_mismatch_rejected(self):
        c = baseline(); c["permission"]["terms_sha256"] = d("9")
        self.assertEqual(permission_result(c["permission"], __import__("datetime").datetime.fromisoformat("2026-12-18T08:00:00+00:00")), "REJECTED")

    def test_expired_permission_rejected(self):
        c = baseline(); c["as_of"] = "2027-02-01T00:00:00Z"
        self.assertEqual(classify_case(c)["permission"], "REJECTED")

    def test_stale_terms_require_review(self):
        c = baseline(); c["permission"]["terms_current"] = False
        self.assertEqual(classify_case(c)["permission"], "REVIEW_REQUIRED")

    def test_purpose_mismatch_rejected(self):
        c = baseline(); c["permission"]["purpose"] = "model_evaluation"
        self.assertEqual(classify_case(c)["permission"], "REJECTED")

    def test_deployment_mismatch_rejected(self):
        c = baseline(); c["permission"]["deployment_class"] = "production"
        self.assertEqual(classify_case(c)["permission"], "REJECTED")

    def test_territory_mismatch_rejected(self):
        c = baseline(); c["permission"]["territory"] = "BW"
        self.assertEqual(classify_case(c)["permission"], "REJECTED")

    def test_representation_only_normalization(self):
        c = baseline(); t = c["translation"]
        t["preserved_fields"].remove("effective_time"); t["normalized_fields"].append("effective_time")
        t["loss_class"] = "RepresentationOnly"
        self.assertEqual(translation_result(t), "REPRESENTATION_ONLY")

    def test_narrowing_is_reported(self):
        c = baseline(); t = c["translation"]
        t["preserved_fields"].remove("exception"); t["narrowed_fields"].append("exception")
        t["loss_class"] = "Narrowing"
        self.assertEqual(translation_result(t), "LOSS_DISCLOSED")

    def test_partial_loss_is_reported(self):
        c = baseline(); t = c["translation"]
        t["preserved_fields"].remove("exception"); t["unmapped_fields"].append("exception")
        t["loss_class"] = "Partial"
        self.assertEqual(translation_result(t), "LOSS_DISCLOSED")

    def test_widening_requires_review(self):
        c = baseline(); t = c["translation"]
        t["preserved_fields"].remove("exception"); t["widened_fields"].append("exception")
        t["loss_class"] = "Widening"
        self.assertEqual(translation_result(t), "REVIEW_REQUIRED")

    def test_ambiguous_mapping_is_indeterminate(self):
        c = baseline(); t = c["translation"]; t["loss_class"] = "Ambiguous"; t["has_conflicts"] = True
        self.assertEqual(translation_result(t), "INDETERMINATE")

    def test_conflicts_can_be_preserved_but_not_resolved(self):
        c = baseline(); t = c["translation"]; t["loss_class"] = "ConflictPreserving"
        t["has_conflicts"] = True; t["preserves_conflicts"] = True
        self.assertEqual(translation_result(t), "CONFLICT_PRESERVED")

    def test_unknown_collapse_rejected(self):
        c = baseline(); c["translation"]["unknown_collapsed"] = True
        self.assertEqual(translation_result(c["translation"]), "REJECTED")

    def test_reservation_drop_rejected(self):
        c = baseline(); c["translation"]["reservation_dropped"] = True
        self.assertEqual(translation_result(c["translation"]), "REJECTED")

    def test_timezone_drop_rejected(self):
        c = baseline(); c["translation"]["timezone_dropped"] = True
        self.assertEqual(translation_result(c["translation"]), "REJECTED")

    def test_namespace_drop_rejected(self):
        c = baseline(); c["translation"]["namespace_dropped"] = True
        self.assertEqual(translation_result(c["translation"]), "REJECTED")

    def test_ai_invented_mapping_rejected(self):
        c = baseline(); c["translation"]["invented_mapping"] = True
        self.assertEqual(translation_result(c["translation"]), "REJECTED")

    def test_legal_equivalence_promotion_rejected(self):
        c = baseline(); c["translation"]["asserted_legal_equivalence"] = True
        self.assertEqual(translation_result(c["translation"]), "REJECTED")

    def test_authority_equivalence_promotion_rejected(self):
        c = baseline(); c["translation"]["asserted_authority_equivalence"] = True
        self.assertEqual(translation_result(c["translation"]), "REJECTED")

    def test_missing_source_field_accounting_rejected(self):
        c = baseline(); c["translation"]["preserved_fields"].remove("exception")
        self.assertEqual(translation_result(c["translation"]), "REJECTED")

    def test_double_counted_source_field_rejected(self):
        c = baseline(); c["translation"]["unmapped_fields"] = ["exception"]
        self.assertEqual(translation_result(c["translation"]), "REJECTED")

    def test_official_in_force_status_is_not_matter_applicability(self):
        c = baseline()
        self.assertEqual(authority_result(c["authority"], __import__("datetime").datetime.fromisoformat(c["as_of"].replace("Z","+00:00"))), "STATUS_REVIEWED")
        self.assertEqual(c["authority"]["matter_applicability"], "NOT_ASSESSED")

    def test_secondary_status_source_requires_review(self):
        c = baseline(); c["authority"]["source_authority"] = "SECONDARY"
        self.assertEqual(classify_case(c)["authority"], "REVIEW_REQUIRED")

    def test_unknown_status_is_indeterminate(self):
        c = baseline(); c["authority"]["instrument_status"] = "UNKNOWN"
        self.assertEqual(classify_case(c)["authority"], "INDETERMINATE")

    def test_signature_is_not_entry_into_force(self):
        c = baseline(); a = c["authority"]; a["instrument_status"] = "SIGNED_NOT_IN_FORCE"; a["claimed_in_force"] = True
        self.assertEqual(authority_result(a, __import__("datetime").datetime.fromisoformat(c["as_of"].replace("Z","+00:00"))), "REJECTED")

    def test_instrument_identity_mismatch_rejected(self):
        c = baseline(); c["authority"]["status_instrument_id"] = "OTHER"
        self.assertEqual(classify_case(c)["authority"], "REJECTED")

    def test_jurisdiction_mismatch_rejected(self):
        c = baseline(); c["authority"]["status_jurisdiction"] = "BW"
        self.assertEqual(classify_case(c)["authority"], "REJECTED")

    def test_stale_status_snapshot_requires_review(self):
        c = baseline(); c["authority"]["currentness_valid_until"] = "2026-12-01T00:00:00Z"
        self.assertEqual(classify_case(c)["authority"], "REVIEW_REQUIRED")

    def test_missing_reservations_require_review(self):
        c = baseline(); a = c["authority"]; a["reservations_required"] = True
        self.assertEqual(classify_case(c)["authority"], "REVIEW_REQUIRED")

    def test_missing_territorial_extension_requires_review(self):
        c = baseline(); a = c["authority"]; a["territorial_extension_required"] = True
        self.assertEqual(classify_case(c)["authority"], "REVIEW_REQUIRED")

    def test_future_status_receipt_is_not_historical_knowledge(self):
        c = baseline(); c["authority"]["verified_at"] = "2026-12-20T00:00:00Z"
        self.assertEqual(classify_case(c)["authority"], "INDETERMINATE")

    def test_model_law_unknown_local_enactment_is_indeterminate(self):
        c = baseline(); a = c["authority"]; a["instrument_class"] = "ModelLaw"
        a["instrument_status"] = "NOT_ENACTED"; a["local_enactment_status"] = "UNKNOWN"
        self.assertEqual(classify_case(c)["authority"], "INDETERMINATE")

    def test_matter_specific_applicability_cannot_be_asserted(self):
        c = baseline(); c["authority"]["matter_applicability"] = "APPLIES"
        self.assertEqual(classify_case(c)["authority"], "REJECTED")

    def test_non_official_party_claim_rejected(self):
        c = baseline(); a = c["authority"]; a["source_authority"] = "UNKNOWN"; a["claimed_in_force"] = True
        self.assertEqual(classify_case(c)["authority"], "REJECTED")

    def test_expired_instrument_status_can_be_reported_without_claiming_applicability(self):
        c = baseline(); c["authority"]["instrument_status"] = "EXPIRED"
        self.assertEqual(classify_case(c)["authority"], "STATUS_REVIEWED")

    def test_model_law_not_enacted_is_not_a_domestic_enactment(self):
        c = baseline(); a = c["authority"]
        a["instrument_class"] = "ModelLaw"; a["instrument_status"] = "NOT_ENACTED"
        a["local_enactment_status"] = "NOT_ENACTED"
        self.assertEqual(classify_case(c)["authority"], "STATUS_REVIEWED")

    def test_permission_and_authority_do_not_promote_each_other(self):
        c = baseline(); c["permission"]["decision"] = "DENIED"
        self.assertEqual(classify_case(c)["permission"], "DENIED")
        self.assertEqual(classify_case(c)["authority"], "STATUS_REVIEWED")

    def test_transform_fidelity_does_not_promote_authority(self):
        c = baseline(); c["authority"]["source_authority"] = "SECONDARY"
        self.assertEqual(classify_case(c)["translation"], "REPRESENTATION_ONLY")
        self.assertEqual(classify_case(c)["authority"], "REVIEW_REQUIRED")

    def test_unknown_permission_does_not_change_translation_result(self):
        c = baseline(); c["permission"]["decision"] = "UNKNOWN"
        self.assertEqual(classify_case(c)["permission"], "INDETERMINATE")
        self.assertEqual(classify_case(c)["translation"], "REPRESENTATION_ONLY")


    def test_content_digest_mismatch_rejected(self):
        c = baseline(); c["permission"]["content_sha256"] = d("9")
        self.assertEqual(classify_case(c)["permission"], "REJECTED")

    def test_permission_and_transform_must_reference_same_source_bytes(self):
        c = baseline(); c["translation"]["source_sha256"] = d("9")
        self.assertEqual(classify_case(c)["permission"], "PERMITTED_FOR_DECLARED_OPERATION")
        self.assertEqual(classify_case(c)["translation"], "REJECTED")

    def test_status_source_digest_must_be_present_and_non_placeholder(self):
        c = baseline(); c["authority"]["status_source_sha256"] = "0" * 64
        with self.assertRaises(ContractError):
            validate_manifest(manifest(c))

    def test_reversed_status_currentness_interval_rejected(self):
        c = baseline(); c["authority"]["verified_at"] = "2026-12-20T00:00:00Z"
        c["authority"]["currentness_valid_until"] = "2026-12-19T00:00:00Z"
        self.assertEqual(classify_case(c)["authority"], "REJECTED")

    def test_target_profile_digest_required(self):
        c = baseline(); c["translation"]["target_profile_sha256"] = "0" * 64
        with self.assertRaises(ContractError):
            validate_manifest(manifest(c))

    def test_zero_digest_rejected(self):
        c = baseline(); c["translation"]["mapping_sha256"] = "0" * 64
        with self.assertRaises(ContractError):
            validate_manifest(manifest(c))

    def test_claim_ceiling_promotion_rejected(self):
        c = baseline(); c["claim_ceiling"] = "COMPLIANCE_CERTIFICATE"
        with self.assertRaises(ContractError):
            validate_manifest(manifest(c))


if __name__ == "__main__":
    unittest.main()
