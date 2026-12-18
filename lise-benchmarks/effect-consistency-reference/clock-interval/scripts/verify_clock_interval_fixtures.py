#!/usr/bin/env python3
"""Build three frozen LISE histories and evaluate them with pinned #6971 checker."""
from __future__ import annotations
import argparse
import importlib.util
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from adapter import evaluate

def event(event_id,call_id,host,seq,mono,wall,uncertainty,kind):
    return {"event_id":event_id,"event_kind":kind,"call_id":call_id,
        "operation_id":"op-clock-interval","fingerprint":"fp-clock-interval",
        "host_id":host,"boot_id":"boot-"+host,"local_sequence":seq,
        "monotonic_time_ns":mono,"utc_time_ns":wall,"utc_uncertainty_ns":uncertainty,
        "clock_profile_digest":"sha256:"+"a"*64,"causal_parent_ids":[]}

def make_history(name,times,expected):
    events=[]; calls=[]; reservations=[]; abstract_events=[]
    for index,(invoke,invoke_unc,response,response_unc) in enumerate(times):
        call_id=f"call-{index+1}"; host=f"host-{index+1}"; replica=f"r{index+1}"
        invoke_id=f"{call_id}.invoke"; response_id=f"{call_id}.response"
        events.extend([event(invoke_id,call_id,host,10,100,invoke,invoke_unc,"INVOKE"),
                       event(response_id,call_id,host,11,200,response,response_unc,"RESPONSE")])
        calls.append({"call_id":call_id,"checker_call_index":index,"operation_id":"op-clock-interval",
                      "fingerprint":"fp-clock-interval","invoke_event_id":invoke_id,
                      "response_event_id":response_id})
        reservations.append({"call_id":replica,"capability":"cap-clock-interval",
            "complete":response+response_unc,"coordination_available":True,"durable":True,
            "epoch":7,"fencing_token":1,"fingerprint":"fp-clock-interval",
            "invoke":invoke-invoke_unc,"op_id":"op-clock-interval","replica":replica,
            "result":"granted" if index==0 else "existing","term":1})
        abstract_events.append({"kind":"reserve","decision":"grant" if index==0 else "existing",
            "durable":True,"epoch":7,"fencing_token":1,"fingerprint":"fp-clock-interval",
            "op_id":"op-clock-interval","replica":replica,"sequence":index+1,"term":1,
            "capability":"cap-clock-interval"})
    abstract_events.extend([
        {"kind":"dispatch","decision":"allow","epoch":7,"fencing_token":1,
         "fingerprint":"fp-clock-interval","op_id":"op-clock-interval","replica":"r1",
         "term":1,"capability":"cap-clock-interval"},
        {"kind":"delivery","fingerprint":"fp-clock-interval",
         "idempotency_key":"cap-clock-interval|op-clock-interval|fp-clock-interval",
         "op_id":"op-clock-interval","capability":"cap-clock-interval"},
        {"kind":"provider_observation","op_id":"op-clock-interval","status":"unknown"},
        {"kind":"reconcile","effect_observed":True,"independent":True,
         "op_id":"op-clock-interval","status":"applied"},
    ])
    checker_history={
        "schema":"lise-effect-history-v1","id":"H-clock-"+name,
        "runtime_mapping":{
            "replica_labels":"synthetic host labels mapped to r1/r2 only for abstract checker input; no consensus implemented",
            "term_and_fencing_token":"constant fixture value 1; not a measured provider-enforced fencing token",
            "dispatch_event":"synthetic abstract dispatch; not a production enforcement observation",
            "provider_reconciliation":"synthetic abstract event; not an external settlement observation"
        },
        "initial":{"now":120,"owner_epoch":7,"term":1,"leader":"r1",
            "connected":["r1","r2"],"alive":["r1","r2"],"revoked":[],
            "capabilities":{"cap-clock-interval":{"epoch":7,"not_before":100,"expires_at":200}},
            "approved_operations":[{"op_id":"op-clock-interval","capability":"cap-clock-interval",
                "fingerprint":"fp-clock-interval","expected_outcome":"applied"}],
            "durable_seq":0},
        "concurrent_reservations":reservations,"events":abstract_events,
        "expected_violations":[]
    }
    return {"schema":"LISE-CROSS-HOST-CLOCK-INTERVAL-HISTORY-1","fixture_id":name,
        "expected_decision":expected,
        "clock_policy":{"profile_id":"fixture-ptp-interval-v1",
            "profile_digest":"sha256:"+"a"*64,
            "calibration_evidence_ref":"fixture-only://clock-calibration",
            "calibration_evidence_digest":"sha256:"+"b"*64,
            "appraisal_status":"VERIFIED","source":"PTP","max_event_uncertainty_ns":100},
        "events":events,"calls":calls,"checker_history":checker_history,
        "claim_ceiling":["synthetic intervals and synthetic calibration claims only",
            "no physical host, clock service, provider, or external effect is measured"]}

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--checker",required=True,type=Path)
    parser.add_argument("--report",type=Path,default=ROOT/"reports"/"independent-checker-results.json")
    args=parser.parse_args()
    spec=importlib.util.spec_from_file_location("lise_6971_pinned_checker",args.checker)
    if spec is None or spec.loader is None: raise SystemExit("could not load pinned checker")
    module=importlib.util.module_from_spec(spec); sys.modules[spec.name]=module; spec.loader.exec_module(module)
    fixtures=[
        ("robust-grant-before-existing",[(100,1,110,1),(130,1,140,1)],"ROBUST_PASS_WITHIN_CLOCK_INTERVALS"),
        ("uncertain-cross-host-order",[(110,20,150,30),(120,30,150,30)],"CLOCK_ORDER_UNCERTAIN"),
        ("nonlinearizable-existing-before-grant",[(130,1,140,1),(100,1,110,1)],"DEFINITE_NON_LINEARIZABLE"),
    ]
    rows=[]
    for name,times,expected in fixtures:
        result=evaluate(make_history(name,times,expected),module.check_history)
        row={"fixture":name,"expected":expected,**result}; rows.append(row)
        print(f"{name}: {result['decision']} (expected {expected})")
        if result["decision"]!=expected: raise SystemExit(f"fixture mismatch: {name}: {result}")
    args.report.parent.mkdir(parents=True,exist_ok=True)
    args.report.write_text(json.dumps({"schema":"LISE-CLOCK-INTERVAL-CHECK-RESULTS-1","fixtures":rows},indent=2)+"\n")
    print(f"PASS: {len(rows)} frozen clock histories checked with pinned #6971 oracle")
if __name__=="__main__": main()
