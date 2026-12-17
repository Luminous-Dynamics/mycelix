import copy, json, sys, unittest
from pathlib import Path
ROOT = Path(__file__).parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from validate_opportunity_terms import validate_terms

class OpportunityTermsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.paid = json.loads((ROOT / "examples/opportunity-terms-paid-role-v1.json").read_text())
        cls.volunteer = json.loads((ROOT / "examples/opportunity-terms-volunteer-v1.json").read_text())

    def mutate(self, source):
        return copy.deepcopy(source)

    def test_paid_fixture_valid(self): self.assertEqual(validate_terms(self.paid), [])
    def test_volunteer_fixture_valid(self): self.assertEqual(validate_terms(self.volunteer), [])
    def test_open_undisclosed_compensation_rejected(self):
        x=self.mutate(self.paid); x["compensation"]["disclosure_state"]="undisclosed"
        self.assertTrue(any("undisclosed" in e for e in validate_terms(x)))
    def test_paid_role_needs_positive_cash_component(self):
        x=self.mutate(self.paid); x["compensation"]["components"][0]["amount_min"]=0
        self.assertTrue(any("positive cash" in e for e in validate_terms(x)))
    def test_community_credit_not_wage(self):
        x=self.mutate(self.paid); p=x["compensation"]["components"][0]; p.update(kind="wage", instrument="SAP", currency_code=None)
        self.assertTrue(any("cannot be represented" in e for e in validate_terms(x)))
    def test_reversed_compensation_bounds_rejected(self):
        x=self.mutate(self.paid); x["compensation"]["components"][0].update(amount_min=50000, amount_max=32000)
        self.assertTrue(any("maximum below minimum" in e for e in validate_terms(x)))
    def test_unpaid_essential_work_rejected(self):
        x=self.mutate(self.volunteer); x["work_scope"]["essential_ongoing_work"]=True
        self.assertTrue(any("essential ongoing" in e for e in validate_terms(x)))
    def test_unpaid_work_requires_exit(self):
        x=self.mutate(self.volunteer); x["safeguards"]["exit_right"]=False
        self.assertTrue(any("exit right" in e for e in validate_terms(x)))
    def test_missing_hours_bound_rejected(self):
        x=self.mutate(self.paid); del x["time_terms"]["max_hours_per_week"]
        self.assertTrue(any("maximum weekly hours" in e for e in validate_terms(x)))
    def test_boolean_hours_rejected(self):
        x=self.mutate(self.paid); x["time_terms"]["max_hours_per_week"]=True
        self.assertTrue(any("maximum weekly hours" in e for e in validate_terms(x)))
    def test_non_finite_compensation_rejected(self):
        x=self.mutate(self.paid); x["compensation"]["components"][0]["amount_max"]=float("inf")
        self.assertTrue(any("finite numbers" in e for e in validate_terms(x)))
    def test_algorithmic_management_needs_notice(self):
        x=self.mutate(self.paid); x["algorithmic_management"].update(used=True, functions=["ranking"], worker_notice=False)
        self.assertTrue(any("worker notice" in e for e in validate_terms(x)))
    def test_high_intrusion_monitoring_rejected(self):
        x=self.mutate(self.paid); x["worker_data"]["collected_categories"].append("keystroke_log")
        self.assertTrue(any("high-intrusion" in e for e in validate_terms(x)))
    def test_hcevo_metrics_cannot_rank_people(self):
        x=self.mutate(self.paid); x["decision_policy"]["uses_hcevo_worker_metrics"]=True
        self.assertTrue(any("HCEVO worker metrics" in e for e in validate_terms(x)))
    def test_worker_worth_score_rejected(self):
        x=self.mutate(self.paid); x["decision_policy"]["worker_worth_score"]=True
        self.assertTrue(any("worker-worth" in e for e in validate_terms(x)))
    def test_algorithmic_decision_requires_human_review_and_contest(self):
        x=self.mutate(self.paid); x["algorithmic_management"].update(used=True, functions=["eligibility_filtering"], human_review=False, contest_route="")
        errors=validate_terms(x)
        self.assertTrue(any("human review" in e for e in errors)); self.assertTrue(any("contest route" in e for e in errors))
    def test_open_terms_need_grievance_and_appeal(self):
        x=self.mutate(self.paid); x["safeguards"]["appeal_route"]=""
        self.assertTrue(any("appeal route" in e for e in validate_terms(x)))

if __name__ == "__main__": unittest.main()
