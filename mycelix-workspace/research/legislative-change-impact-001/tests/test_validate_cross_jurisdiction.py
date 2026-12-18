import csv
import tempfile
import unittest
from pathlib import Path

from tools.validate_cross_jurisdiction import (
    CorpusError, HEADER, load_and_validate, validate_rows,
)

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "fixtures" / "lci-cross-jurisdiction-v0.1.csv"

class CrossJurisdictionCorpusTests(unittest.TestCase):
    def setUp(self):
        with FIXTURE.open("r", encoding="utf-8", newline="") as handle:
            self.rows = list(csv.DictReader(handle))

    def test_committed_fixture_validates(self):
        self.assertEqual(sum(load_and_validate().values()), 24)

    def test_unique_ids(self):
        rows = [dict(x) for x in self.rows]
        rows[1]["case_id"] = rows[0]["case_id"]
        with self.assertRaises(CorpusError):
            validate_rows(rows)

    def test_wrong_scope_rejected(self):
        rows = [dict(x) for x in self.rows]
        rows[0]["jurisdiction_scope"] = "ZA-NA"
        with self.assertRaises(CorpusError):
            validate_rows(rows)

    def test_wrong_disposition_rejected(self):
        rows = [dict(x) for x in self.rows]
        rows[0]["expected_disposition"] = "COMPLIANT"
        with self.assertRaises(CorpusError):
            validate_rows(rows)

    def test_empty_assertion_rejected(self):
        rows = [dict(x) for x in self.rows]
        rows[0]["critical_assertion"] = ""
        with self.assertRaises(CorpusError):
            validate_rows(rows)

    def test_empty_forbidden_promotion_rejected(self):
        rows = [dict(x) for x in self.rows]
        rows[0]["forbidden_promotion"] = " "
        with self.assertRaises(CorpusError):
            validate_rows(rows)

    def test_missing_case_rejected(self):
        with self.assertRaises(CorpusError):
            validate_rows(self.rows[:-1])

    def test_scope_distribution_mutation_rejected(self):
        rows = [dict(x) for x in self.rows]
        rows[0]["jurisdiction_scope"] = "NA"
        with self.assertRaises(CorpusError):
            validate_rows(rows)

    def test_wrong_id_prefix_rejected(self):
        rows = [dict(x) for x in self.rows]
        rows[0]["case_id"] = "CASE-001"
        with self.assertRaises(CorpusError):
            validate_rows(rows)

    def test_exact_header_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bad.csv"
            path.write_text("case_id,unexpected\n", encoding="utf-8")
            with self.assertRaises(CorpusError):
                load_and_validate(path)

if __name__ == "__main__":
    unittest.main()
