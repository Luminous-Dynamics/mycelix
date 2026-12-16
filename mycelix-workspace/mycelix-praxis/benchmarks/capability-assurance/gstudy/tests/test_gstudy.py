from __future__ import annotations
import csv
import math
import tempfile
import unittest
from pathlib import Path
from src.gstudy import Observation, VarianceComponents, analyze, d_study, estimate_components, read_csv, validate_design

FIXTURE = Path(__file__).resolve().parents[1] / "fixtures" / "synthetic_fully_crossed.csv"

class GStudyTests(unittest.TestCase):
    def setUp(self):
        self.rows = read_csv(FIXTURE)

    def test_fixture_has_complete_p_t_r_crossing(self):
        p,t,r = validate_design(self.rows)
        self.assertEqual((len(p),len(t),len(r)), (6,4,3))
        self.assertEqual(len(self.rows),72)

    def test_all_seven_variance_components_are_finite_and_positive_on_fixture(self):
        vc = estimate_components(self.rows)
        self.assertTrue(all(math.isfinite(x) and x > 0 for x in vc.__dict__.values()))

    def test_relative_and_absolute_coefficients_are_distinct(self):
        cell = d_study(estimate_components(self.rows),4,2)
        self.assertTrue(cell.coefficient_interpretable)
        self.assertLessEqual(cell.dependability_coefficient,cell.generalizability_coefficient)

    def test_more_tasks_and_assessors_improve_nonnegative_fixture_dependability(self):
        vc=estimate_components(self.rows)
        cells={(t,r):d_study(vc,t,r) for t in range(1,7) for r in range(1,5)}
        for t in range(1,6):
            for r in range(1,4):
                self.assertGreaterEqual(cells[t+1,r].dependability_coefficient+1e-12,cells[t,r].dependability_coefficient)
                self.assertGreaterEqual(cells[t,r+1].dependability_coefficient+1e-12,cells[t,r].dependability_coefficient)

    def test_negative_variance_estimate_is_preserved_and_withholds_coefficients(self):
        vc=VarianceComponents(1,.2,.2,-.01,.1,.1,.2)
        cell=d_study(vc,3,2)
        self.assertFalse(cell.coefficient_interpretable)
        self.assertIsNone(cell.dependability_coefficient)

    def test_duplicate_cells_rejected(self):
        with self.assertRaisesRegex(ValueError,"duplicate"):
            validate_design(self.rows+[self.rows[0]])

    def test_incomplete_design_rejected(self):
        with self.assertRaisesRegex(ValueError,"fully crossed"):
            validate_design(self.rows[:-1])

    def test_nonfinite_score_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/"bad.csv"
            with p.open("w",newline="") as f:
                w=csv.writer(f); w.writerow(["candidate_id","task_id","assessor_id","score"])
                w.writerow(["c1","t1","r1","nan"])
            with self.assertRaisesRegex(ValueError,"finite"):
                read_csv(p)

    def test_out_of_range_score_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/"bad.csv"
            with p.open("w",newline="") as f:
                w=csv.writer(f); w.writerow(["candidate_id","task_id","assessor_id","score"])
                w.writerow(["c1","t1","r1","101"])
            with self.assertRaisesRegex(ValueError,"finite"):
                read_csv(p)

    def test_too_few_facet_levels_rejected(self):
        rows=[x for x in self.rows if x.assessor=="R01"]
        with self.assertRaisesRegex(ValueError,"at least two"):
            validate_design(rows)

    def test_analysis_is_not_a_competency_or_credential_decision(self):
        result=analyze(self.rows,[2,4],[1,2])
        self.assertEqual(result["interpretation"]["status"],"design_analysis_only")
        self.assertFalse(result["interpretation"]["credential_or_competency_decision"])
        self.assertFalse(result["interpretation"]["cut_score_setting"])

if __name__=="__main__":
    unittest.main()
