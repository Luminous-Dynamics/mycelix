from __future__ import annotations
import copy, hashlib, json, sys, unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from cross_host_reference import Model, check_history
with (ROOT / "fixtures/histories.v1.json").open(encoding="utf-8") as f: CORPUS=json.load(f)
with (ROOT / "fixtures/oracle.v1.json").open(encoding="utf-8") as f: ORACLE=json.load(f)

class CrossHostQualificationTests(unittest.TestCase):
    def test_fixture_and_oracle_sha256(self):
        manifest={}
        for line in (ROOT/"SHA256SUMS").read_text().splitlines():
            digest,name=line.split(); manifest[name]=digest
        for name in ("fixtures/histories.v1.json","fixtures/oracle.v1.json"):
            self.assertEqual(hashlib.sha256((ROOT/name).read_bytes()).hexdigest(),manifest[name])
        self.assertEqual(ORACLE["histories_sha256"],manifest["fixtures/histories.v1.json"])
    def test_thirteen_frozen_histories(self):
        self.assertEqual(CORPUS["count"],13); self.assertEqual(len(CORPUS["histories"]),13)
        self.assertEqual(len({h["id"] for h in CORPUS["histories"]}),13)
    def test_independent_oracle_matches_reference(self):
        expected={r["history_id"]:r for r in ORACLE["results"]}
        actual={h["id"]:check_history(h) for h in CORPUS["histories"]}
        self.assertEqual(actual,expected)
    def test_quorum_one_shot_and_outbox_idempotency(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H080")))
        self.assertEqual(r["effect_count"],1); self.assertEqual(r["results"][-1],"ALREADY_APPLIED")
    def test_minority_cannot_reserve_but_can_reconcile(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H081")))
        self.assertEqual(r["results"][1],"NO_QUORUM"); self.assertEqual(r["results"][2],"READ_ONLY_AVAILABLE")
    def test_stale_epoch_is_rejected_at_provider(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H082")))
        self.assertEqual(r["results"][-1],"FENCED_STALE_GENERATION")
        self.assertEqual(r["effect_count"],0)
        self.assertEqual(r["effects"],[])
    def test_minority_cannot_commit_new_leader_epoch(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H083")))
        self.assertEqual(r["results"][1:3],["NO_QUORUM","NO_QUORUM"])
    def test_snapshot_restored_replica_is_stale(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H084")))
        self.assertEqual(r["results"][1],"STALE_REPLICA")
    def test_lost_provider_activation_ack_requires_readonly_reconcile(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H085")))
        self.assertEqual(r["results"][3:6],["ACTIVATION_ACK_PENDING","GENERATION_ACK_RECONCILED","RESERVED"])
        self.assertEqual(r["results"][-1],"APPLIED")
        self.assertEqual(r["effect_count"],1)
        self.assertEqual(r["effects"][0]["generation"],2)
        self.assertEqual(r["effects"][0]["provider_generation"],2)

    def test_exact_outbox_retry_after_fence_is_read_only(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H086")))
        self.assertEqual(r["results"][-1],"ALREADY_APPLIED"); self.assertEqual(r["effect_count"],1)
    def test_changed_operation_fingerprint_conflicts(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H087")))
        self.assertEqual(r["results"][-1],"IDEMPOTENCY_CONFLICT")
    def test_local_wal_split_brain_is_counterexample(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H088")))
        self.assertIn("E_SPLIT_BRAIN_LOCAL_RESERVATION",r["violations"]); self.assertEqual(r["effect_count"],0)
    def test_committed_reservation_can_finish_while_new_mutations_paused(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H089")))
        self.assertEqual(r["results"][-2:],[ "MUTATIONS_PAUSED","APPLIED"]); self.assertEqual(r["effect_count"],1)
    def test_readonly_reconciliation_does_not_mutate(self):
        m=Model(); before=copy.deepcopy(m.__dict__)
        self.assertEqual(m.apply({"kind":"read_only_reconcile"}),"READ_ONLY_AVAILABLE"); self.assertEqual(m.__dict__,before)
    def test_provider_register_rollback_holds_mutation(self):
        r=check_history(next(h for h in CORPUS["histories"] if h["id"].startswith("H092")))
        self.assertIn("E_PROVIDER_FENCE_REGISTER_ROLLBACK",r["violations"])
        self.assertEqual(r["results"][-1],"PROVIDER_FENCE_UNAVAILABLE"); self.assertEqual(r["effect_count"],0)

if __name__=="__main__": unittest.main(verbosity=2)
