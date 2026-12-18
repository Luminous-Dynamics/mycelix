from __future__ import annotations
import copy
import itertools
import unittest
from adapter import evaluate, _pair_relations

PROFILE="sha256:"+"a"*64
CALIBRATION="sha256:"+"b"*64

def event(event_id, call_id, host, seq, mono, wall, uncertainty=1, kind="INVOKE", parents=()):
    return {"event_id":event_id,"event_kind":kind,"call_id":call_id,"operation_id":"op-shared",
            "fingerprint":"fp-shared","host_id":host,"boot_id":"boot-"+host,
            "local_sequence":seq,"monotonic_time_ns":mono,"utc_time_ns":wall,
            "utc_uncertainty_ns":uncertainty,"clock_profile_digest":PROFILE,
            "causal_parent_ids":list(parents)}

def history(times, host_ids=None, causal=None):
    host_ids=host_ids or [f"host-{i}" for i in range(len(times))]
    causal=causal or {}
    events=[]; calls=[]; reservations=[]
    for i,(iv,iu,rv,ru) in enumerate(times):
        cid=f"c{i}"; host=host_ids[i]
        inv=f"{cid}.invoke"; resp=f"{cid}.response"
        events.extend([event(inv,cid,host,10,100,iv,iu,"INVOKE",causal.get(inv,())),
                       event(resp,cid,host,11,200,rv,ru,"RESPONSE",causal.get(resp,()))])
        calls.append({"call_id":cid,"checker_call_index":i,"operation_id":"op-shared",
                      "fingerprint":"fp-shared","invoke_event_id":inv,"response_event_id":resp})
        reservations.append({"call_id":f"r{i}","capability":"cap-1","complete":rv+ru,
            "coordination_available":True,"durable":True,"epoch":7,"fencing_token":1,
            "fingerprint":"fp-shared","invoke":iv-iu,"op_id":"op-shared",
            "replica":f"r{i}","result":"granted" if i==0 else "existing","term":1})
    return {"schema":"LISE-CROSS-HOST-CLOCK-INTERVAL-HISTORY-1",
        "clock_policy":{"profile_id":"fixture-ptp-v1","profile_digest":PROFILE,
            "calibration_evidence_ref":"fixture-only://calibration","calibration_evidence_digest":CALIBRATION,
            "appraisal_status":"VERIFIED","source":"PTP","max_event_uncertainty_ns":100},
        "events":events,"calls":calls,
        "checker_history":{"schema":"lise-effect-history-v1","id":"test",
            "initial":{"now":120,"owner_epoch":7,"term":1,"leader":"r0","connected":["r0","r1"],
                "alive":["r0","r1"],"revoked":[],"capabilities":{"cap-1":{"epoch":7,"not_before":100,"expires_at":200}},
                "approved_operations":[{"op_id":"op-shared","capability":"cap-1","fingerprint":"fp-shared","expected_outcome":"applied"}],"durable_seq":0},
            "concurrent_reservations":reservations,
            "events":[{"kind":"reserve","decision":"grant","durable":True,"epoch":7,"fencing_token":1,
                "fingerprint":"fp-shared","op_id":"op-shared","replica":"r0","sequence":1,"term":1,"capability":"cap-1"},
                {"kind":"reserve","decision":"existing","durable":True,"epoch":7,"fencing_token":1,
                "fingerprint":"fp-shared","op_id":"op-shared","replica":"r1","sequence":1,"term":1,"capability":"cap-1"}],
            "expected_violations":[]}}

def fake_checker(h):
    calls=sorted(h["concurrent_reservations"],key=lambda x:x["invoke"])
    return [] if calls and calls[0]["result"]=="granted" and all(x["result"]=="existing" for x in calls[1:]) else ["E_NOT_LINEARIZABLE"]

class ClockIntervalTests(unittest.TestCase):
    def test_robust_real_time_order(self):
        r=evaluate(history([(100,1,110,1),(130,1,140,1)]),fake_checker)
        self.assertEqual(r["decision"],"ROBUST_PASS_WITHIN_CLOCK_INTERVALS")

    def test_definite_reverse_order_fails(self):
        r=evaluate(history([(130,1,140,1),(100,1,110,1)]),fake_checker)
        self.assertEqual(r["decision"],"DEFINITE_NON_LINEARIZABLE")

    def test_ambiguous_cross_host_order_does_not_pass(self):
        r=evaluate(history([(110,20,150,30),(120,30,150,30)]),fake_checker)
        self.assertEqual(r["decision"],"CLOCK_ORDER_UNCERTAIN")

    def test_same_host_uses_local_monotonic_not_wall_clock(self):
        h=history([(100,50,160,50),(120,50,180,50)],["one","one"])
        by_id={x["event_id"]:x for x in h["events"]}
        for eid,seq,mono in (("c0.invoke",10,100),("c1.invoke",11,110),("c0.response",12,140),("c1.response",13,150)):
            by_id[eid]["local_sequence"]=seq; by_id[eid]["monotonic_time_ns"]=mono
        r=evaluate(h,fake_checker)
        self.assertEqual(r["pair_relations"][0]["possible_relations"],["OVERLAP"])

    def test_cross_host_monotonic_is_not_compared(self):
        h=history([(100,1,110,1),(130,1,140,1)])
        h["events"][2]["monotonic_time_ns"]=1; h["events"][3]["monotonic_time_ns"]=2
        self.assertEqual(evaluate(h,fake_checker)["decision"],"ROBUST_PASS_WITHIN_CLOCK_INTERVALS")

    def test_strict_boundary_equality_is_overlap(self):
        h=history([(100,0,110,0),(110,0,120,0)])
        self.assertEqual(evaluate(h,fake_checker)["pair_relations"][0]["possible_relations"],["OVERLAP"])

    def test_unknown_calibration_defers(self):
        h=history([(100,1,110,1),(130,1,140,1)]); h["clock_policy"]["appraisal_status"]="UNKNOWN"
        self.assertEqual(evaluate(h,fake_checker)["decision"],"DEFER")

    def test_operation_fingerprint_is_bound_to_event(self):
        h=history([(100,1,110,1),(130,1,140,1)]); h["events"][0]["fingerprint"]="substituted"
        self.assertEqual(evaluate(h,fake_checker)["reason"],"CALL_EVENT_BINDING_MISMATCH")

    def test_unknown_parent_defers(self):
        h=history([(100,1,110,1),(130,1,140,1)]); h["events"][0]["causal_parent_ids"]=["missing"]
        self.assertEqual(evaluate(h,fake_checker)["decision"],"DEFER")

    def test_event_cycle_denies(self):
        h=history([(100,10,150,10),(120,10,170,10)],causal={"c0.invoke":["c0.response"]})
        self.assertEqual(evaluate(h,fake_checker)["reason"],"EVENT_CAUSAL_GRAPH_CYCLE")

    def test_clock_uncertainty_bound_defers(self):
        h=history([(100,500,160,500),(120,500,180,500)])
        self.assertEqual(evaluate(h,fake_checker)["decision"],"DEFER")

    def test_call_bound_defers(self):
        h=history([(100+i*2,100,150+i*2,100) for i in range(6)])
        self.assertEqual(evaluate(h,fake_checker)["decision"],"DEFER")

    def test_exhaustive_small_integer_interval_oracle(self):
        intervals=[(c-u,c+u) for c in range(4) for u in range(2)]
        valid=[(i,r) for i in intervals for r in intervals if i[0]<r[1]]
        checked=0
        for ai,ar in valid:
            a={"call_id":"a","host_id":"ha","boot_id":"ba","invoke_event_id":"ai","response_event_id":"ar",
               "invoke_lower":ai[0],"invoke_upper":ai[1],"response_lower":ar[0],"response_upper":ar[1],
               "invoke_local_sequence":1,"response_local_sequence":2}
            for bi,br in valid:
                b={"call_id":"b","host_id":"hb","boot_id":"bb","invoke_event_id":"bi","response_event_id":"br",
                   "invoke_lower":bi[0],"invoke_upper":bi[1],"response_lower":br[0],"response_upper":br[1],
                   "invoke_local_sequence":1,"response_local_sequence":2}
                actual=set(_pair_relations(a,b,{x:set() for x in ("ai","ar","bi","br")}))
                expected=set()
                for x in range(ai[0],ai[1]+1):
                    for y in range(ar[0],ar[1]+1):
                        if x>=y: continue
                        for z in range(bi[0],bi[1]+1):
                            for w in range(br[0],br[1]+1):
                                if z>=w: continue
                                expected.add("A_BEFORE_B" if y<z else "B_BEFORE_A" if w<x else "OVERLAP")
                self.assertEqual(actual,expected)
                checked+=1
        self.assertEqual(checked,1521)

if __name__=="__main__":
    unittest.main()
