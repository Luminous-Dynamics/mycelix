from __future__ import annotations
import csv
import hashlib
import json
import shutil
import tempfile
import unittest
from copy import deepcopy
from pathlib import Path
from src.admission import evaluate_package, evaluate_panel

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

    def test_manifest_must_span_entire_declared_interval(self):
        panel = json.loads((ROOT / "fixtures" / "panel.json").read_text())
        package = deepcopy(next(x for x in panel["cases"] if x["case_id"] == "W3-POS-01"))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            expected_rows = list(csv.DictReader((ROOT / "fixtures" / "expected-pressure-samples.csv").open()))
            observed_rows = list(csv.DictReader((ROOT / "fixtures" / "synthetic-pressure-series.csv").open()))
            # Remove the final hourly sample from BOTH the expected manifest and
            # the actual series. Equality alone would pass without interval-span validation.
            expected_rows = expected_rows[:-1]
            observed_rows = observed_rows[:-1]
            for name, rows in [
                ("expected.csv", expected_rows),
                ("observed.csv", observed_rows),
            ]:
                with (root / name).open("w", newline="", encoding="utf-8") as handle:
                    writer = csv.DictWriter(handle, fieldnames=list(rows[0]), lineterminator="\n")
                    writer.writeheader()
                    writer.writerows(rows)
            shutil.copy(ROOT / "fixtures" / "synthetic-calibration-certificate.txt", root / "certificate.txt")
            package["coverage"].update({
                "expected_manifest_path": "expected.csv",
                "expected_manifest_sha256": hashlib.sha256((root / "expected.csv").read_bytes()).hexdigest(),
                "expected_count": len(expected_rows),
                "observed_count": len(observed_rows),
                "missing_count": 0,
            })
            package["source"].update({
                "raw_artifact_path": "observed.csv",
                "raw_artifact_sha256": hashlib.sha256((root / "observed.csv").read_bytes()).hexdigest(),
            })
            package["instruments"][0]["calibration"]["certificate_path"] = "certificate.txt"
            result = evaluate_package(package, root)
        self.assertEqual(result["structural_disposition"], "BLOCKED")
        self.assertIn("EXPECTED_COVERAGE_COUNT_DOES_NOT_SPAN_DECLARED_INTERVAL", result["blockers"])

    def test_calibration_unit_must_match_measurement_unit(self):
        panel = json.loads((ROOT / "fixtures" / "panel.json").read_text())
        package = deepcopy(next(x for x in panel["cases"] if x["case_id"] == "W3-POS-01"))
        package["instruments"][0]["calibration"]["unit"] = "bar"
        result = evaluate_package(package, ROOT)
        self.assertEqual(result["structural_disposition"], "BLOCKED")
        self.assertIn("CALIBRATION_UNIT_MISMATCH_WITH_MEASUREMENT", result["blockers"])


    def test_manifest_must_span_entire_declared_interval_boundary_regression(self):
        panel = json.loads((ROOT / "fixtures" / "panel.json").read_text())
        package = deepcopy(next(x for x in panel["cases"] if x["case_id"] == "W3-POS-01"))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with (ROOT / "fixtures" / "expected-pressure-samples.csv").open(newline="", encoding="utf-8") as handle:
                expected_rows = list(csv.DictReader(handle))[:-1]
            with (ROOT / "fixtures" / "synthetic-pressure-series.csv").open(newline="", encoding="utf-8") as handle:
                observed_rows = list(csv.DictReader(handle))[:-1]
            for name, rows in [("expected.csv", expected_rows), ("observed.csv", observed_rows)]:
                with (root / name).open("w", newline="", encoding="utf-8") as handle:
                    writer = csv.DictWriter(handle, fieldnames=list(rows[0]), lineterminator="\n")
                    writer.writeheader()
                    writer.writerows(rows)
            shutil.copy(ROOT / "fixtures" / "synthetic-calibration-certificate.txt", root / "certificate.txt")
            package["coverage"].update({
                "expected_manifest_path": "expected.csv",
                "expected_manifest_sha256": hashlib.sha256((root / "expected.csv").read_bytes()).hexdigest(),
                "expected_count": len(expected_rows),
                "observed_count": len(observed_rows),
                "missing_count": 0,
            })
            package["source"].update({
                "raw_artifact_path": "observed.csv",
                "raw_artifact_sha256": hashlib.sha256((root / "observed.csv").read_bytes()).hexdigest(),
            })
            package["instruments"][0]["calibration"]["certificate_path"] = "certificate.txt"
            result = evaluate_package(package, root)
        self.assertEqual(result["structural_disposition"], "BLOCKED")
        self.assertIn("EXPECTED_COVERAGE_COUNT_DOES_NOT_SPAN_DECLARED_INTERVAL", result["blockers"])

    def test_calibration_unit_must_match_measurement_unit_boundary_regression(self):
        panel = json.loads((ROOT / "fixtures" / "panel.json").read_text())
        package = deepcopy(next(x for x in panel["cases"] if x["case_id"] == "W3-POS-01"))
        package["instruments"][0]["calibration"]["unit"] = "bar"
        result = evaluate_package(package, ROOT)
        self.assertEqual(result["structural_disposition"], "BLOCKED")
        self.assertIn("CALIBRATION_UNIT_MISMATCH_WITH_MEASUREMENT", result["blockers"])


    def test_non_finite_calibration_uncertainty_is_blocked(self):
        panel = json.loads((ROOT / "fixtures" / "panel.json").read_text())
        package = deepcopy(next(x for x in panel["cases"] if x["case_id"] == "W3-POS-01"))
        package["instruments"][0]["calibration"]["expanded_uncertainty"] = float("nan")
        result = evaluate_package(package, ROOT)
        self.assertEqual(result["structural_disposition"], "BLOCKED")
        self.assertIn("NON_FINITE_MEASUREMENT_UNCERTAINTY", result["blockers"])

if __name__ == "__main__":
    unittest.main(verbosity=2)
