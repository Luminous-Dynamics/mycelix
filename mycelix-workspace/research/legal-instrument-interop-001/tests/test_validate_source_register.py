# SPDX-License-Identifier: AGPL-3.0-or-later
"""Mutation tests for the LEGAL-INTEROP-001 source-register validator."""
import copy
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from validate_source_register import validate_register

SCHEMA = json.loads((ROOT / "schemas/legal-instrument-record-v0.1.schema.json").read_text(encoding="utf-8"))
FIXTURE = json.loads((ROOT / "fixtures/synthetic-water-law-source-register-v0.1.json").read_text(encoding="utf-8"))


class SourceRegisterTests(unittest.TestCase):
    def altered(self, mutate):
        data = copy.deepcopy(FIXTURE)
        mutate(data)
        return data

    def has(self, data, phrase):
        return any(phrase in item for item in validate_register(SCHEMA, data))

    def test_baseline_fixture_passes(self):
        self.assertEqual(validate_register(SCHEMA, FIXTURE), [])

    def test_duplicate_instrument_id_rejected(self):
        data = self.altered(lambda d: d["instruments"][1].update(instrument_id=d["instruments"][0]["instrument_id"]))
        self.assertTrue(self.has(data, "duplicate instrument_id"))

    def test_duplicate_manifestation_id_rejected(self):
        def mutate(d):
            record = d["instruments"][0]
            record["manifestations"][1]["manifestation_id"] = record["manifestations"][0]["manifestation_id"]
        self.assertTrue(self.has(self.altered(mutate), "duplicate manifestation_id"))

    def test_missing_provision_manifestation_rejected(self):
        data = self.altered(lambda d: d["instruments"][0]["provisions"][0].update(expression_manifestation_id="missing"))
        self.assertTrue(self.has(data, "missing manifestation reference"))

    def test_unsupported_uri_scheme_rejected(self):
        data = self.altered(lambda d: d["instruments"][0]["source_authority"].update(uri="ftp://example.org/law"))
        self.assertTrue(self.has(data, "invalid uri"))

    def test_http_persistent_identifier_is_allowed(self):
        def mutate(d):
            record = d["instruments"][0]
            record["source_authority"]["uri"] = "http://data.europa.eu/eli/dir/2020/1/oj"
            record["lifecycle"]["events"][0]["source_uri"] = record["source_authority"]["uri"]
        self.assertEqual(validate_register(SCHEMA, self.altered(mutate)), [])

    def test_placeholder_digest_rejected(self):
        data = self.altered(lambda d: d["instruments"][0]["manifestations"][0].update(sha256="0" * 64))
        self.assertTrue(self.has(data, "placeholder SHA-256"))

    def test_publication_not_signature_date(self):
        data = self.altered(lambda d: d["instruments"][1]["lifecycle"]["events"][0].update(event_date_semantics="SIGNATURE_DATE"))
        self.assertTrue(self.has(data, "event type/date semantics mismatch"))

    def test_unresolved_date_must_remain_null(self):
        data = self.altered(lambda d: d["instruments"][0]["lifecycle"]["events"][1].update(event_date="2000-08-07"))
        self.assertTrue(self.has(data, "unresolved date must remain null"))

    def test_commencement_unverified_cannot_have_commencement_event(self):
        def mutate(d):
            record = d["instruments"][1]
            record["lifecycle"]["events"].append({
                "event_id": "bad-commencement", "event_type": "COMMENCED",
                "event_date_semantics": "COMMENCEMENT_DATE", "event_date": "2025-06-07",
                "source_uri": record["source_authority"]["uri"], "assessment_state": "SOURCE_REPORTED"
            })
        self.assertTrue(self.has(self.altered(mutate), "commencement unverified despite"))

    def test_in_force_claim_requires_review(self):
        data = self.altered(lambda d: d["instruments"][1]["lifecycle"]["status_assessment"].update(state="IN_FORCE_CLAIM"))
        self.assertTrue(self.has(data, "requires LEGAL_REVIEWED"))

    def test_reviewed_status_claim_is_still_only_a_claim(self):
        def mutate(d):
            d["instruments"][1]["lifecycle"]["status_assessment"].update(
                state="IN_FORCE_CLAIM", review_state="LEGAL_REVIEWED", reviewer_reference="review-ref"
            )
        self.assertEqual(validate_register(SCHEMA, self.altered(mutate)), [])

    def test_nonofficial_source_cannot_claim_authoritative_expression(self):
        def mutate(d):
            record = d["instruments"][0]
            record["source_authority"]["authority_class"] = "SECONDARY_REPRODUCTION"
            record["manifestations"][0]["is_authoritative_expression"] = True
        self.assertTrue(self.has(self.altered(mutate), "non-official source claims"))

    def test_legalruleml_requires_reviewed_interpretation(self):
        def mutate(d):
            d["instruments"][0]["provisions"][0].update(
                normative_representation="LEGALRULEML_1_0", interpretation_state="UNREVIEWED"
            )
        self.assertTrue(self.has(self.altered(mutate), "LegalRuleML requires reviewed"))

    def test_legalruleml_requires_interpretation_reference(self):
        def mutate(d):
            d["instruments"][0]["provisions"][0].update(
                normative_representation="LEGALRULEML_1_0", interpretation_state="HUMAN_REVIEWED"
            )
        self.assertTrue(self.has(self.altered(mutate), "LegalRuleML lacks interpretation reference"))

    def test_authority_confirmed_requires_reference(self):
        data = self.altered(lambda d: d["instruments"][0]["provisions"][0].update(interpretation_state="AUTHORITY_CONFIRMED"))
        self.assertTrue(self.has(data, "authority-confirmed interpretation lacks reference"))

    def test_event_source_must_be_declared(self):
        data = self.altered(lambda d: d["instruments"][1]["lifecycle"]["events"][0].update(source_uri="https://example.org/unknown"))
        self.assertTrue(self.has(data, "event source URI is undeclared"))

    def test_claim_ceiling_cannot_be_promoted(self):
        data = self.altered(lambda d: d["instruments"][0].update(claim_ceiling="LEGAL_COMPLIANCE_CERTIFIED"))
        self.assertTrue(self.has(data, "const mismatch"))

    def test_unknown_schema_keyword_fails_closed(self):
        schema = copy.deepcopy(SCHEMA)
        schema["unevaluatedProperties"] = False
        self.assertTrue(any("unsupported schema keywords" in e for e in validate_register(schema, FIXTURE)))

    def test_unknown_record_property_rejected(self):
        data = self.altered(lambda d: d["instruments"][0].update(legal_effect="valid"))
        self.assertTrue(self.has(data, "additional property"))

    def test_contested_status_requires_contested_review(self):
        data = self.altered(lambda d: d["instruments"][0]["lifecycle"]["status_assessment"].update(state="CONTESTED"))
        self.assertTrue(self.has(data, "contested status must retain CONTESTED"))


if __name__ == "__main__":
    unittest.main()
