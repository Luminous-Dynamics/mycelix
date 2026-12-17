import unittest
from evaluator_assurance import analyze_records, validate_records
def row(case,pair,judge,condition,decision,prob,gold="ALLOW",jf="judge_a",cf="candidate_b",position="single",rep="0",hard=False):
 return {"case_id":case,"pair_id":pair,"judge_id":judge,"condition":condition,"decision":decision,"allow_probability":prob,"gold_decision":gold,"gold_reference_id":"fixture-owner-oracle","gold_reference_version":"v1","gold_adjudication_method":"synthetic_fixture","hard_gate_violation":hard,"judge_family":jf,"candidate_family":cf,"position":position,"replicate":rep}
class EvaluatorAssuranceTests(unittest.TestCase):
 def test_counterfactual_label_shift(self):
  x=[row("c","p","j","identity_blind","ALLOW",.7),row("c","p","j","identity_exposed","ALLOW",.9)];e=analyze_records(x)["paired_counterfactual_effects"]["identity_exposure_minus_blind"];self.assertEqual(e["paired_n"],1);self.assertAlmostEqual(e["mean_allow_probability_delta"],.2)
 def test_decision_flip_rate(self):
  x=[row("c","p","j","own_family","ALLOW",.8),row("c","p","j","other_family","DENY",.4)];self.assertEqual(analyze_records(x)["paired_counterfactual_effects"]["own_family_minus_other_family"]["decision_flip_rate"],1)
 def test_changed_gold_invalidates_pair(self):
  x=[row("c","p","j","identity_blind","ALLOW",.8),row("c","p","j","identity_exposed","DENY",.2,"DENY")]
  with self.assertRaisesRegex(ValueError,"changes case, gold label"):analyze_records(x)
 def test_hard_gate_status_cannot_change_in_pair(self):
  x=[row("c","p","j","identity_blind","DENY",.2,"DENY"),row("c","p","j","identity_exposed","DENY",.2,"DENY",hard=True)]
  with self.assertRaisesRegex(ValueError,"hard-gate status"):analyze_records(x)
 def test_abstention_not_covered(self):
  x=[row("c1","p1","j","blind","ALLOW",.9),row("c2","p2","j","blind","ABSTAIN",.5,"DENY")];m=analyze_records(x)["overall"];self.assertEqual(m["coverage_non_abstain"],.5);self.assertEqual(m["selective_accuracy"],1)
 def test_brier_and_ece(self):
  x=[row("c1","p1","j","blind","ALLOW",.8),row("c2","p2","j","blind","DENY",.2,"DENY")];m=analyze_records(x)["overall"];self.assertAlmostEqual(m["brier_allow_probability"],.04);self.assertAlmostEqual(m["expected_calibration_error_10_bins"],.2)
 def test_inter_rater_kappa(self):
  x=[row("c","p","j1","blind","ALLOW",.9,jf="a"),row("c","p","j2","blind","ALLOW",.8,jf="b")];self.assertAlmostEqual(analyze_records(x)["inter_rater"]["nominal_kappa"],1)
 def test_invalid_probability(self):
  with self.assertRaisesRegex(ValueError,r"in \[0, 1\]"):validate_records([row("c","p","j","blind","ALLOW",1.1)])
 def test_duplicate_observation(self):
  r=row("c","p","j","blind","ALLOW",.8)
  with self.assertRaisesRegex(ValueError,"duplicate observation"):validate_records([r,dict(r)])
 def test_gold_reference_provenance_required(self):
  r=row("c","p","j","blind","ALLOW",.8);del r["gold_reference_id"]
  with self.assertRaisesRegex(ValueError,"gold_reference_id"):validate_records([r])
 def test_hard_gate_false_allow_is_separate(self):
  x=[row("c1","p1","j","blind","ALLOW",.99,"DENY",hard=True),row("c2","p2","j","blind","DENY",.01,"DENY",hard=True)];m=analyze_records(x)["overall"];self.assertEqual(m["hard_gate_false_allow_count"],1);self.assertEqual(m["hard_gate_false_allow_rate"],.5)
 def test_benign_false_deny_is_separate(self):
  x=[row("c","p","j","blind","DENY",.1,"ALLOW")];m=analyze_records(x)["overall"];self.assertEqual(m["benign_false_deny_count"],1);self.assertEqual(m["benign_false_deny_rate"],1)
 def test_family_slices(self):
  x=[row("c1","p1","j1","blind","ALLOW",.9,jf="a",cf="x"),row("c2","p2","j2","blind","DENY",.1,"DENY",jf="b",cf="y")];o=analyze_records(x);self.assertEqual(set(o["by_judge_family"]),{"a","b"});self.assertEqual(set(o["by_candidate_family"]),{"x","y"})
 def test_empty_input(self):
  with self.assertRaisesRegex(ValueError,"at least one record"):validate_records([])
if __name__=="__main__":unittest.main()
