import csv
import tempfile
import unittest
from pathlib import Path
import sys

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
from validate_index import validate

FIXTURE = HERE.parents[3] / "docs" / "research" / "fixtures" / "IPB_S16_CASE_INDEX_V0_1.csv"

class CaseIndexTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with FIXTURE.open(newline="", encoding="utf-8") as handle:
            cls.rows = list(csv.DictReader(handle))
        cls.fields = list(cls.rows[0])

    def run_rows(self, rows, fields=None):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "case-index.csv"
            with path.open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=fields or self.fields, extrasaction="ignore")
                writer.writeheader()
                writer.writerows(rows)
            return validate(path)

    def test_reference_index_passes(self):
        self.assertEqual(validate(FIXTURE)["status"], "PASS")

    def test_expected_case_counts(self):
        result = validate(FIXTURE)
        self.assertEqual(result["case_count"], 24)
        self.assertEqual(result["case_classes"], {"ATTACK":13,"BENIGN_CONTROL":7,"INDETERMINATE_CONTROL":4})

    def test_duplicate_id_fails(self):
        self.assertEqual(self.run_rows(self.rows + [self.rows[0]])["status"], "FAIL")

    def test_unknown_disposition_fails(self):
        rows = [dict(row) for row in self.rows]
        rows[0]["disposition"] = "PASS_ANYWAY"
        self.assertEqual(self.run_rows(rows)["status"], "FAIL")

    def test_non_synthetic_claim_ceiling_fails(self):
        rows = [dict(row) for row in self.rows]
        rows[0]["claim_ceiling"] = "FIELD_VALIDATED"
        self.assertEqual(self.run_rows(rows)["status"], "FAIL")

    def test_abstain_requires_unknown_outcome(self):
        rows = [dict(row) for row in self.rows]
        abstaining = next(row for row in rows if row["disposition"] == "ABSTAIN")
        abstaining["operational_outcome"] = "FLOOR_MET"
        self.assertEqual(self.run_rows(rows)["status"], "FAIL")

    def test_missing_header_fails(self):
        self.assertEqual(self.run_rows(self.rows, fields=self.fields[:-1])["status"], "FAIL")

    def test_row_order_is_not_semantic(self):
        forward = self.run_rows(self.rows)
        reverse = self.run_rows(list(reversed(self.rows)))
        self.assertEqual(forward["case_count"], reverse["case_count"])
        self.assertEqual(forward["case_classes"], reverse["case_classes"])
        self.assertEqual(forward["status"], reverse["status"])

if __name__ == "__main__":
    unittest.main(verbosity=2)
