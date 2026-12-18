import copy,json,unittest
from pathlib import Path
import jsonschema
from tools.validate_scenarios import ScenarioError,disposition,validate
class LegalImpactScenarioTests(unittest.TestCase):
 def setUp(self):
  root=Path(__file__).resolve().parents[1]
  self.manifest=json.loads((root/"fixtures"/"legal-impact-scenarios-v0.1.json").read_text())
  self.schema=json.loads((root/"schemas"/"legal-impact-scenarios-v0.1.schema.json").read_text())
 def test_schema_is_valid_draft_2020_12(self): jsonschema.Draft202012Validator.check_schema(self.schema)
 def test_fixture_matches_schema(self): self.assertEqual(list(jsonschema.Draft202012Validator(self.schema).iter_errors(self.manifest)),[])
 def test_twenty_scenarios_validate(self): self.assertEqual(validate(self.manifest),{"SCENARIO_ADMISSIBLE":5,"REVIEW_REQUIRED":4,"INDETERMINATE":3,"REJECTED":8})
 def test_unreviewed_interpretation_requires_review(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["legal_basis"]["interpretation_status"]="UNREVIEWED";self.assertEqual(disposition(s),"REVIEW_REQUIRED")
 def test_stale_obligation_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["obligation_binding"]["binding_status"]="STALE";self.assertEqual(disposition(s),"REJECTED")
 def test_unknown_obligation_is_indeterminate(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["obligation_binding"]["binding_status"]="UNKNOWN";self.assertEqual(disposition(s),"INDETERMINATE")
 def test_wrong_jurisdiction_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["obligation_binding"]["jurisdiction"]="BW";self.assertEqual(disposition(s),"REJECTED")
 def test_model_out_of_scope_is_indeterminate(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["domain_model"]["calibration_status"]="OUT_OF_SCOPE";self.assertEqual(disposition(s),"INDETERMINATE")
 def test_incomplete_evidence_is_indeterminate(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["evidence"]["coverage"]="INCOMPLETE";self.assertEqual(disposition(s),"INDETERMINATE")
 def test_floor_breach_remains_visible_and_noncompensatory(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["constraints"]["minimum_service_floor"]="BREACHED";self.assertEqual(disposition(s),"SCENARIO_ADMISSIBLE");self.assertEqual(s["constraints"]["minimum_service_floor"],"BREACHED")
 def test_hindsight_leakage_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["evidence"]["late_event_recorded_at"]="2025-06-08T00:00:00Z";s["evidence"]["late_event_included"]=True;self.assertEqual(disposition(s),"REJECTED")

 def test_event_known_by_cutoff_cannot_be_omitted(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["evidence"]["late_event_recorded_at"]="2025-06-07T00:00:00Z";s["evidence"]["late_event_included"]=False;self.assertEqual(disposition(s),"REJECTED")
 def test_later_recorded_event_must_be_excluded_from_old_frontier(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["evidence"]["late_event_recorded_at"]="2025-06-08T00:00:00Z";s["evidence"]["late_event_included"]=False;self.assertEqual(disposition(s),"SCENARIO_ADMISSIBLE")
 def test_provider_self_report_requires_review(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["evidence"]["observation_status"]="PROVIDER_SELF_REPORT";self.assertEqual(disposition(s),"REVIEW_REQUIRED")
 def test_causal_overclaim_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["causal_claim"]["class"]="CAUSAL";self.assertEqual(disposition(s),"REJECTED")
 def test_hypothetical_scenario_cannot_claim_law_applies(self):
  s=copy.deepcopy(self.manifest["scenarios"][1]);s["legal_basis"]["applicability_disposition"]="APPLIES";self.assertEqual(disposition(s),"REJECTED")
 def test_population_mismatch_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["forecast"]["population_ref"]="urn:mycelix:synthetic-population:other";self.assertEqual(disposition(s),"REJECTED")
 def test_nonapplicable_current_obligation_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["legal_basis"]["applicability_disposition"]="DOES_NOT_APPLY";self.assertEqual(disposition(s),"REJECTED")
 def test_inverted_forecast_interval_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["forecast"]["candidate"]={"p10":0.9,"p50":0.8,"p90":0.7};self.assertEqual(disposition(s),"REJECTED")
 def test_causal_claim_requires_independent_evidence(self):
  s=copy.deepcopy(self.manifest["scenarios"][16]);self.assertEqual(disposition(s),"SCENARIO_ADMISSIBLE")
 def test_missing_independent_receipt_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][15]);s["evidence"]["observation_receipt_sha256"]=None;self.assertEqual(disposition(s),"REJECTED")

 def test_normative_model_claim_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["causal_claim"]["class"]="NORMATIVE";self.assertEqual(disposition(s),"REJECTED")
 def test_operational_authority_claim_is_rejected(self):
  s=copy.deepcopy(self.manifest["scenarios"][0]);s["causal_claim"]["class"]="OPERATIONAL";self.assertEqual(disposition(s),"REJECTED")
 def test_claim_ceiling_promotion_is_rejected(self):
  m=copy.deepcopy(self.manifest);m["scenarios"][0]["claim_ceiling"]="COMPLIANCE_CERTIFICATE"
  with self.assertRaises(ScenarioError):validate(m)
if __name__=="__main__":unittest.main()
