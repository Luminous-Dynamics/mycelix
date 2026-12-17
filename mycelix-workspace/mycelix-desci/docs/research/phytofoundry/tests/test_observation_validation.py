import json
import tempfile
import unittest
from pathlib import Path
from jsonschema import Draft202012Validator, FormatChecker
from tools.validate_observations import validate_records

SCHEMA = Path(__file__).resolve().parents[1] / "schema" / "observation-0.8.schema.json"

def base_record():
    return {
        "record_id": "rec-001",
        "study_id": "study-001",
        "organism": {"scientific_name": "Strychnos spinosa"},
        "entity": {
            "entity_id": "tree-001", "parent_entity_id": "population-01", "entity_type": "individual_tree",
            "source_local_id": "field-tree-001", "accession_label": "ARC1", "morphotype_label": "GvRR-GRO",
            "identity_status": "verified", "identity_basis": ["unique_tree_tag_and_map"],
            "identity_evidence_refs": ["artifact:tree-map-001"]
        },
        "observation": {
            "trait": "fruit_mass", "result_status": "observed", "value": 301.0, "unit": "g",
            "measurement_basis": "whole fresh fruit mass", "method_ref": "protocol:mass-01"
        },
        "replicate": {
            "replicate_class": "biological", "replicate_group_id": "fruiting-season-1",
            "biological_parent_entity_id": "tree-001", "n_underlying_biological_units": 1
        },
        "provenance": {
            "source_uri": "https://example.org/data", "retrieval_or_collection_date": "2026-12-16",
            "source_version": "1", "source_row_or_location": "sheet:observations,row:2",
            "sha256": "a" * 64, "license_or_permission_ref": "CC-BY-4.0"
        },
        "model_readiness": "eligible_for_reviewed_analysis"
    }

class ObservationValidationTests(unittest.TestCase):
    def test_schema_accepts_well_formed_biological_record(self):
        validator = Draft202012Validator(json.loads(SCHEMA.read_text()), format_checker=FormatChecker())
        self.assertEqual(list(validator.iter_errors(base_record())), [])

    def test_verified_identity_cannot_rely_only_on_accession_label(self):
        record = base_record()
        record["entity"]["identity_basis"] = ["accession_label_only"]
        record["entity"]["identity_evidence_refs"] = []
        validator = Draft202012Validator(json.loads(SCHEMA.read_text()), format_checker=FormatChecker())
        self.assertTrue(list(validator.iter_errors(record)))

    def test_technical_replicate_requires_biological_parent(self):
        record = base_record()
        record["replicate"].update(replicate_class="technical", biological_parent_entity_id=None)
        validator = Draft202012Validator(json.loads(SCHEMA.read_text()), format_checker=FormatChecker())
        self.assertTrue(list(validator.iter_errors(record)))

    def test_model_ready_fruit_requires_verified_tree_origin(self):
        record = base_record()
        record["entity"].update(entity_type="fruit", identity_basis=["unique_sample_barcode_and_chain_of_custody"])
        validator = Draft202012Validator(json.loads(SCHEMA.read_text()), format_checker=FormatChecker())
        self.assertTrue(list(validator.iter_errors(record)))
        record["entity"].update(
            biological_origin_entity_ids=["tree-001"],
            biological_origin_link_status="verified",
            biological_origin_evidence_refs=["artifact:tree-fruit-chain-001"],
        )
        self.assertEqual(list(validator.iter_errors(record)), [])

    def test_duplicate_record_ids_rejected_in_jsonl(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "obs.jsonl"
            row = json.dumps(base_record())
            path.write_text(row + "\n" + row + "\n", encoding="utf-8")
            errors = validate_records(SCHEMA, path)
            self.assertTrue(any("duplicate record_id" in e for e in errors))

    def test_model_ready_record_requires_verified_identity(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "obs.jsonl"
            record = base_record()
            record["entity"]["identity_status"] = "provisional"
            path.write_text(json.dumps(record) + "\n", encoding="utf-8")
            errors = validate_records(SCHEMA, path)
            self.assertTrue(any("lacks verified entity identity" in e for e in errors))

if __name__ == "__main__":
    unittest.main()
