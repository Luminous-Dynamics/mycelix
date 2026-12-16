import tempfile
import unittest
from pathlib import Path
from openpyxl import Workbook
from tools.audit_workbook import audit_workbook, write_outputs

class WorkbookAuditTests(unittest.TestCase):
    def test_inventory_counts_structure_without_claiming_biological_n(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "synthetic.xlsx"
            wb = Workbook()
            ws = wb.active
            ws.title = "Targeted"
            ws.append(["Sample ID", "Compound", "Concentration", "Injection Batch"])
            ws.append(["S1", "Quercetin", 2.4, "B1"])
            ws.append(["S1", "Quercetin", "=C2*1.05", "B1"])
            hidden = wb.create_sheet("Hidden QC")
            hidden.sheet_state = "hidden"
            hidden.append(["QC Sample", "Peak Area"])
            hidden.append(["POOL_QC_01", 1234])
            wb.save(path)
            report = audit_workbook(path)
            self.assertEqual(report["worksheet_count"], 2)
            targeted = report["worksheets"][0]
            self.assertEqual(targeted["formula_cell_count"], 1)
            self.assertIn("Sample ID", targeted["candidate_header_cells"])
            self.assertEqual(report["worksheets"][1]["sheet_state"], "hidden")
            self.assertIn("not biological replicate counts", report["interpretation_boundary"])
            out = Path(tmp) / "out"
            write_outputs(report, out)
            self.assertTrue((out / "workbook_audit.json").is_file())
            self.assertTrue((out / "sheet_inventory.csv").is_file())

    def test_missing_workbook_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(FileNotFoundError):
                audit_workbook(Path(tmp) / "missing.xlsx")

if __name__ == "__main__":
    unittest.main()
