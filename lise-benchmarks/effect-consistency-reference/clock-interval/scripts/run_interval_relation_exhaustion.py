#!/usr/bin/env python3
"""Exhaustively compare two-call interval relations with timestamp assignments."""
from itertools import product
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from adapter import _pair_relations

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
        if actual != expected:
            raise SystemExit(f"mismatch: {ai=} {ar=} {bi=} {br=} {actual=} {expected=}")
        checked+=1
report={"combinations_checked":checked,"mismatches":0,"oracle":"exhaustive integer-nanosecond timestamp assignments"}
out=ROOT/"reports"/"interval-relation-exhaustion.json"
out.parent.mkdir(parents=True,exist_ok=True)
out.write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps(report,indent=2))
