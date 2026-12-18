from __future__ import annotations
import hashlib,json,sys,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from authzen_pep_reference import evaluate
with (ROOT/"fixtures"/"authzen_histories.v1.json").open(encoding="utf-8") as f: CORPUS=json.load(f)
with (ROOT/"fixtures"/"authzen_oracle.v1.json").open(encoding="utf-8") as f: ORACLE=json.load(f)
class AuthZENEffectBoundaryTests(unittest.TestCase):
    def test_pinned_authzen_fixture_digest(self):
        digest=hashlib.sha256((ROOT/"fixtures"/"authzen_histories.v1.json").read_bytes()).hexdigest()
        self.assertEqual(digest,ORACLE["histories_sha256"])
    def test_nine_frozen_cases(self):
        self.assertEqual(CORPUS["count"],9);self.assertEqual(len(CORPUS["histories"]),9)
    def test_independent_oracle(self):
        expected={r["history_id"]:r for r in ORACLE["results"]}
        actual={}
        for h in CORPUS["histories"]:
            r=evaluate(h)
            actual[h["id"]]={"history_id":r["history_id"],"state":r["state"],"violations":r["violations"],"mutation_authorized":r["mutation_authorized"],"independent_effect_claim":r["independent_effect_claim"]}
        self.assertEqual(actual,expected)
    def test_allow_is_not_independent_effect_proof(self):
        r=evaluate(next(h for h in CORPUS["histories"] if h["id"].startswith("H093")))
        self.assertEqual(r["state"],"PROVIDER_REPORTED_ONLY")
        self.assertFalse(r["independent_effect_claim"])
    def test_requestable_denial_still_denies(self):
        r=evaluate(next(h for h in CORPUS["histories"] if h["id"].startswith("H094")))
        self.assertEqual(r["state"],"DENIED")
    def test_request_id_is_distinct_correlation_binding(self):
        r=evaluate(next(h for h in CORPUS["histories"] if h["id"].startswith("H095")))
        self.assertEqual(r["state"],"HOLD")
    def test_exact_operation_digest_is_rechecked(self):
        r=evaluate(next(h for h in CORPUS["histories"] if h["id"].startswith("H096")))
        self.assertIn("E_EXACT_OPERATION_BINDING_MISMATCH",r["violations"])
    def test_owner_authority_generation_is_rechecked_after_allow(self):
        r=evaluate(next(h for h in CORPUS["histories"] if h["id"].startswith("H097")))
        self.assertEqual(r["state"],"DENIED")
    def test_unknown_mandatory_obligation_holds(self):
        r=evaluate(next(h for h in CORPUS["histories"] if h["id"].startswith("H098")))
        self.assertEqual(r["state"],"HOLD")
    def test_pdp_transport_error_is_indeterminate_not_deny(self):
        r=evaluate(next(h for h in CORPUS["histories"] if h["id"].startswith("H099")))
        self.assertEqual(r["state"],"HOLD")
    def test_provider_fence_and_unknown_outcome_override_pdp_allow(self):
        for prefix,code in [("H100","E_PROVIDER_FENCE_NOT_CURRENT"),("H101","E_UNKNOWN_PROVIDER_OUTCOME_NO_RETRY")]:
            r=evaluate(next(h for h in CORPUS["histories"] if h["id"].startswith(prefix)))
            self.assertEqual(r["state"],"HOLD");self.assertIn(code,r["violations"])
if __name__=="__main__":unittest.main(verbosity=2)
