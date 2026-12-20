import csv
import tempfile
import unittest
from pathlib import Path
from tools.validate_register import validate

BASE = Path(__file__).resolve().parents[1]

class RegisterTests(unittest.TestCase):
    def test_committed_registers_pass(self):
        for name in ("DATASET_REGISTER.csv", "SOURCE_REGISTER.csv", "WORK_PACKAGES.csv"):
            with self.subTest(name=name):
                self.assertEqual(validate(BASE / "data" / name), [])

    def test_unresolved_unit_cannot_claim_confirmed_tree_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "DATASET_REGISTER.csv"
            fields = ["dataset_id","study_or_dataset","organism_or_scope","public_identifier","license_or_access","biological_unit_status","permitted_current_use","blocking_question","status"]
            row = {key: "x" for key in fields}
            row.update(dataset_id="D1", biological_unit_status="unresolved biological unit", permitted_current_use="same tree and confirmed clone")
            with path.open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=fields); writer.writeheader(); writer.writerow(row)
            self.assertTrue(any("promoted" in error for error in validate(path)))

    def test_uningested_dataset_cannot_claim_raw_model_training(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "DATASET_REGISTER.csv"
            fields = ["dataset_id","study_or_dataset","organism_or_scope","public_identifier","license_or_access","biological_unit_status","permitted_current_use","blocking_question","status"]
            row = {key: "x" for key in fields}
            row.update(dataset_id="D1", permitted_current_use="raw-data model training", status="raw XLSX not ingested")
            with path.open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=fields); writer.writeheader(); writer.writerow(row)
            self.assertTrue(any("un-ingested" in error for error in validate(path)))

    def test_duplicate_work_package_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "WORK_PACKAGES.csv"
            fields = ["wp_id","priority","work_package","deliverable","mode","dependency","exit_criteria","status"]
            row = dict(zip(fields, ["WP-1","P0","x","x","desk","x","x","open"]))
            with path.open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=fields); writer.writeheader(); writer.writerow(row); writer.writerow(row)
            self.assertTrue(any("duplicate" in error for error in validate(path)))

if __name__ == "__main__":
    unittest.main()
