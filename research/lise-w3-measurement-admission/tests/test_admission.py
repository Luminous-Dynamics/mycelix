from __future__ import annotations
import json
import unittest
from pathlib import Path
from src.admission import evaluate_panel

ROOT = Path(__file__).resolve().parents[1]

class AdmissionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.results = evaluate_panel(ROOT / "fixtures" / "panel.json", ROOT / "receipts" / "test-output.json")
        cls.by_id = {x["case_id"]: x for x in cls.results}

    def test_development_oracle_matches(self):
        oracle = json.loads((ROOT / "oracle" / "development_oracle.json").read_text())
        expected = {x["case_id"]: x["structural_disposition"] for x in oracle["cases"]}
        actual = {x["case_id"]: x["structural_disposition"] for x in self.results}
        self.assertEqual(expected, actual)

    def test_no_case_is_w3_admitted(self):
        self.assertTrue(all(x["w3_admitted"] is False for x in self.results))

    def test_exactly_two_cases_ready_for_owner_review(self):
        self.assertEqual(sum(x["structural_disposition"] == "READY_FOR_OWNER_REVIEW" for x in self.results), 2)

    def test_model_output_is_blocked(self):
        row = self.by_id["W3-NEG-01"]
        self.assertEqual(row["structural_disposition"], "BLOCKED")
        self.assertIn("EVIDENCE_KIND_NOT_DIRECT_INSTRUMENT_EXPORT", row["blockers"])

    def test_raw_artifact_digest_tampering_is_blocked(self):
        self.assertIn("RAW_ARTIFACT_SHA256_MISMATCH", self.by_id["W3-NEG-03"]["blockers"])

    def test_calibration_certificate_digest_tampering_is_blocked(self):
        self.assertIn("CALIBRATION_CERTIFICATE_SHA256_MISMATCH", self.by_id["W3-NEG-20"]["blockers"])

    def test_missing_calibration_certificate_is_blocked(self):
        self.assertIn("CALIBRATION_CERTIFICATE_NOT_FOUND", self.by_id["W3-NEG-21"]["blockers"])

    def test_unknown_dependencies_remain_indeterminate(self):
        row = self.by_id["W3-IND-01"]
        self.assertEqual(row["structural_disposition"], "INDETERMINATE")
        self.assertIn("SOURCE_DEPENDENCY_INDEPENDENCE_NOT_QUALIFIED", row["uncertainties"])

    def test_known_shared_dependencies_are_blocked(self):
        self.assertIn("KNOWN_SHARED_SOURCE_DEPENDENCY", self.by_id["W3-NEG-19"]["blockers"])

    def test_missing_expected_sample_is_blocked(self):
        self.assertIn("EXPECTED_OBSERVATION_COVERAGE_MISMATCH", self.by_id["W3-NEG-05"]["blockers"])

    def test_duplicate_sample_is_blocked(self):
        self.assertIn("DUPLICATE_OBSERVATION_KEYS", self.by_id["W3-NEG-06"]["blockers"])

if __name__ == "__main__":
    unittest.main(verbosity=2)
