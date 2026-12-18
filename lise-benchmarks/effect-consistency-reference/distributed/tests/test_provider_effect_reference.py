from __future__ import annotations
import json,sys,unittest
from jsonschema import Draft202012Validator, FormatChecker
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from provider_effect_reference import evaluate
with (ROOT/"fixtures"/"provider_contract_histories.v1.json").open(encoding="utf-8") as f: CORPUS=json.load(f)
with (ROOT/"fixtures"/"provider_contract_oracle.v1.json").open(encoding="utf-8") as f: ORACLE=json.load(f)
class ProviderContractTests(unittest.TestCase):
    def test_provider_capability_profiles_validate_against_schema(self):
        schema=json.loads((ROOT/"provider-capability-declaration.schema.v1.json").read_text(encoding="utf-8"))
        Draft202012Validator.check_schema(schema)
        validator=Draft202012Validator(schema,format_checker=FormatChecker())
        for filename in ("provider-profile-adyen-docs.v1.json","provider-profile-circle-agent-spend-lab.v1.json"):
            profile=json.loads((ROOT/filename).read_text(encoding="utf-8"))
            errors=sorted(validator.iter_errors(profile),key=lambda e:list(map(str,e.absolute_path)))
            self.assertEqual(errors,[],f"{filename}: "+"; ".join(e.message for e in errors))

    def test_provider_capability_schema_rejects_unknown_claim_fields(self):
        schema=json.loads((ROOT/"provider-capability-declaration.schema.v1.json").read_text(encoding="utf-8"))
        validator=Draft202012Validator(schema,format_checker=FormatChecker())
        profile=json.loads((ROOT/"provider-profile-adyen-docs.v1.json").read_text(encoding="utf-8"))
        profile["capabilities"]["idempotency"]["exactly_once"]={"status":"TESTED","value":True}
        errors=list(validator.iter_errors(profile))
        self.assertTrue(any("exactly_once" in e.message for e in errors))

    def test_provider_capability_schema_rejects_invented_evidence_status(self):
        schema=json.loads((ROOT/"provider-capability-declaration.schema.v1.json").read_text(encoding="utf-8"))
        validator=Draft202012Validator(schema,format_checker=FormatChecker())
        profile=json.loads((ROOT/"provider-profile-adyen-docs.v1.json").read_text(encoding="utf-8"))
        profile["capabilities"]["fencing"]["provider_generation_enforcement"]["status"]="INFERRED"
        errors=list(validator.iter_errors(profile))
        self.assertTrue(any("INFERRED" in e.message for e in errors))

    def test_thirteen_frozen_provider_cases(self):
        self.assertEqual(CORPUS["count"],13)
        self.assertEqual(len(CORPUS["histories"]),13)
    def test_independent_provider_outcome_oracle(self):
        expected={x["history_id"]:x for x in ORACLE["results"]}
        actual={h["id"]:evaluate(h) for h in CORPUS["histories"]}
        self.assertEqual(actual,expected)
    def test_adayen_region_scope_blocks_cross_region_replay(self):
        r=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P02")))
        self.assertEqual(r["state"],"HOLD")
    def test_only_explicit_transient_true_authorizes_same_key_retry(self):
        good=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P04")))
        bad=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P05")))
        self.assertEqual(good["action"],"RETRY_SAME_KEY_AFTER_BACKOFF")
        self.assertEqual(bad["action"],"HOLD_AND_RECONCILE")
    def test_703_retry_never_removes_idempotency_key(self):
        r=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P06")))
        self.assertTrue(r["mutation_admitted"])
        self.assertFalse(r["unkeyed_fallback"])
    def test_budget_reservation_not_provider_idempotency(self):
        r=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P08")))
        self.assertEqual(r["state"],"HOLD")
    def test_uncertain_circle_payment_keeps_reservation(self):
        r=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P09")))
        self.assertEqual(r["state"],"INDETERMINATE_RESERVED")
    def test_provider_report_is_not_independent_observation(self):
        r=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P10")))
        self.assertEqual(r["state"],"PROVIDER_REPORTED_ONLY")
        self.assertFalse(r["independent_effect_claim"])
    def test_partial_effect_is_not_promoted_to_success(self):
        r=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P11")))
        self.assertEqual(r["state"],"PARTIAL")
    def test_high_impact_unkeyed_fallback_is_never_allowed(self):
        r=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P12")))
        self.assertFalse(r["unkeyed_fallback"])
        self.assertFalse(r["mutation_admitted"])
    def test_stable_logical_operation_survives_provider_key_expiry(self):
        r=evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P13")))
        self.assertEqual(r["action"],"RECONCILE_USING_STABLE_LOGICAL_OPERATION_ID")
if __name__=="__main__":unittest.main(verbosity=2)
