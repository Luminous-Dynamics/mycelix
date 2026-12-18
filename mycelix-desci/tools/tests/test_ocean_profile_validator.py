import copy
import json
import tempfile
import unittest
from pathlib import Path
import sys

from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from validate_ocean_manifest import validate_manifest

SCHEMA = json.loads((ROOT / "schemas/ocean-observation-manifest-v1.schema.json").read_text())
EXAMPLE = json.loads((ROOT / "examples/ocean-observation-manifest-v1.example.json").read_text())
SOURCE = ROOT / "examples/ocean-observation-source-fixture.json"


class OceanProfileTests(unittest.TestCase):
    def test_schema_is_valid_draft_2020_12(self):
        Draft202012Validator.check_schema(SCHEMA)

    def test_synthetic_example_validates_and_source_hash_matches(self):
        self.assertEqual(validate_manifest(EXAMPLE, SCHEMA, SOURCE), [])

    def test_argo_requires_source_selection(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["provenance"]["source_dataset"]["network"] = "argo"
        self.assertTrue(any("source_selection" in e for e in validate_manifest(doc, SCHEMA)))

    def test_argo_core_raw_mode_rejects_adjusted_variable(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["provenance"]["source_dataset"]["network"] = "argo"
        doc["provenance"]["source_selection"] = {
            "selector_kind": "argo_core_profile", "data_mode": "R",
            "selected_variable": "TEMP_ADJUSTED", "selected_qc_variable": "TEMP_QC"
        }
        self.assertTrue(any("mode R" in e for e in validate_manifest(doc, SCHEMA)))

    def test_argo_core_adjusted_mode_rejects_raw_variable(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["provenance"]["source_dataset"]["network"] = "argo"
        doc["provenance"]["source_selection"] = {
            "selector_kind": "argo_core_profile", "data_mode": "D",
            "selected_variable": "TEMP", "selected_qc_variable": "TEMP_ADJUSTED_QC",
            "selected_error_variable": "TEMP_ADJUSTED_ERROR"
        }
        self.assertTrue(any("mode A/D" in e for e in validate_manifest(doc, SCHEMA)))

    def test_argo_bgc_uses_parameter_mode(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["provenance"]["source_dataset"]["network"] = "argo"
        doc["provenance"]["source_selection"] = {
            "selector_kind": "argo_bgc_parameter", "parameter_data_mode": "A",
            "selected_variable": "DOXY_ADJUSTED", "selected_qc_variable": "DOXY_ADJUSTED_QC"
        }
        self.assertEqual(validate_manifest(doc, SCHEMA), [])

    def test_pressure_cannot_be_labelled_metres(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["observation"]["vertical_coordinate"]["unit"] = "m"
        self.assertTrue(validate_manifest(doc, SCHEMA))

    def test_depth_requires_explicit_datum(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["observation"]["vertical_coordinate"] = {
            "coordinate_type": "depth", "value": 50.0, "unit": "m"
        }
        self.assertTrue(validate_manifest(doc, SCHEMA))

    def test_unknown_qc_scheme_rejected(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["quality"]["source_flag"]["scheme"] = "guessed-universal-qc"
        self.assertTrue(validate_manifest(doc, SCHEMA))

    def test_unknown_uncertainty_is_not_zero(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["uncertainty"]["measurement"] = {
            "status": "quantified", "standard_uncertainty": 0.0, "unit": "degree_Celsius"
        }
        self.assertEqual(validate_manifest(doc, SCHEMA), [])
        doc["uncertainty"]["measurement"] = {
            "status": "not_reported", "standard_uncertainty": 0.0, "unit": "degree_Celsius"
        }
        self.assertTrue(validate_manifest(doc, SCHEMA))

    def test_invalid_time_interval_rejected(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["observation"]["phenomenon_time"] = {
            "start": "2026-12-18T12:00:00Z", "end": "2026-12-17T12:00:00Z"
        }
        self.assertTrue(any("must precede" in e for e in validate_manifest(doc, SCHEMA)))

    def test_source_digest_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "changed.json"
            path.write_text('{"changed":true}', encoding="utf-8")
            self.assertTrue(any("SHA-256" in e for e in validate_manifest(EXAMPLE, SCHEMA, path)))

    def test_unknown_fields_rejected(self):
        doc = copy.deepcopy(EXAMPLE)
        doc["observation"]["trust_score"] = 1.0
        self.assertTrue(validate_manifest(doc, SCHEMA))


if __name__ == "__main__":
    unittest.main()
