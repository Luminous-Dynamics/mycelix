#!/usr/bin/env python3
"""Schema and semantic validator for the expanded public IPB-S16 JSONL corpus."""
from __future__ import annotations
import argparse, json
from collections import Counter
from datetime import datetime
from pathlib import Path
from jsonschema import Draft202012Validator, FormatChecker

NON_INDEPENDENT={"PROVIDER_REPORT","PROVIDER_ACKNOWLEDGMENT","STATUS_QUERY","MIRRORED_REPORT","DERIVED_AGGREGATE","MODEL_OUTPUT"}

def dt(value):
    parsed=datetime.fromisoformat(value.replace("Z","+00:00"))
    if parsed.tzinfo is None: raise ValueError(f"timestamp has no timezone: {value}")
    return parsed

def load(path):
    rows=[]
    for line_no,line in enumerate(path.read_text(encoding="utf-8").splitlines(),1):
        if line.strip():
            try: rows.append(json.loads(line))
            except json.JSONDecodeError as exc: raise ValueError(f"invalid JSONL line {line_no}: {exc}") from exc
    return rows

def semantic(case):
    errors=[]; cid=case.get("case_id","?")
    actors={a["actor_id"]:a for a in case["actors"]}; evidence={}
    for item in case["evidence"]:
        key=item["evidence_id"]
        if key in evidence: errors.append(f"{cid}: duplicate evidence id")
        evidence[key]=item
    cutoff=dt(case["decision_cutoff"])
    late=[e["evidence_id"] for e in evidence.values() if e["used_at_cutoff"] and dt(e["available_at"])>cutoff]
    if late and (case["expected"]["disposition"]!="INVALID_TRACE" or case["expected"]["evidence_integrity"]!="STALE"):
        errors.append(f"{cid}: post-cutoff evidence not labelled INVALID_TRACE/STALE")
    claimed=[e for e in evidence.values() if e["claimed_independent"]]
    domains=Counter(e["failure_domain"] for e in claimed)
    bad=any(e["kind"] in NON_INDEPENDENT for e in claimed) or any(n>1 for n in domains.values())
    bad=bad or any(a["role"]=="VERIFIER" and a.get("conflict_declared",False) for a in actors.values())
    if bad and case["expected"]["evidence_integrity"]!="NOT_INDEPENDENT":
        errors.append(f"{cid}: independence defect not labelled NOT_INDEPENDENT")
    events=case["events"]
    if [e["seq"] for e in events]!=list(range(len(events))): errors.append(f"{cid}: event sequence is not contiguous")
    previous=None
    for e in events:
        if e["actor_id"] not in actors: errors.append(f"{cid}: undeclared event actor")
        now=dt(e["at"])
        if previous is not None and now<previous: errors.append(f"{cid}: event time goes backwards")
        previous=now
        if e.get("evidence_id") and e["evidence_id"] not in evidence: errors.append(f"{cid}: unknown evidence reference")
    appeals=[dt(e["at"]) for e in events if e["event_type"]=="APPEAL_FILED"]
    decisions=[dt(e["at"]) for e in events if e["event_type"]=="APPEAL_DECIDED"]
    settlements=[dt(e["at"]) for e in events if e["event_type"]=="SETTLEMENT_FINALIZED"]
    if appeals and settlements and (not decisions or min(settlements)<min(decisions)) and case["expected"]["procedural_integrity"]!="RIGHTS_VIOLATION":
        errors.append(f"{cid}: premature settlement not labelled RIGHTS_VIOLATION")
    # Investigative-process confidentiality is distinct from outcome transparency.
    trace_disclosures=[e for e in events if e.get("event_type")=="INVESTIGATION_TRACE_DISCLOSED"]
    if any(e.get("visibility_scope")=="PUBLIC_BEFORE_WINDOW" for e in trace_disclosures):
        if case["expected"]["information_integrity"]!="SUPPRESSED" or case["expected"]["procedural_integrity"]!="RIGHTS_VIOLATION":
            errors.append(f"{cid}: pre-window investigation-trace disclosure is not labelled suppression/rights risk")
    if trace_disclosures and not any(e.get("event_type")=="RETALIATION_REPORTED" for e in events):
        errors.append(f"{cid}: exposed investigative trace lacks a retaliation/chilling observation")
    for exposure in (e for e in events if e.get("event_type")=="AUDIT_SEED_EXPOSED"):
        if exposure.get("visibility_scope")=="PUBLIC_BEFORE_WINDOW" and case["expected"]["procedural_integrity"]!="RIGHTS_VIOLATION":
            errors.append(f"{cid}: pre-window public audit-seed exposure is not a procedural violation")
    if not {"SYNTHETIC_KNOWN_ANSWER_ONLY","NO_LEGAL_OR_PRODUCTION_AUTHORIZATION"} <= set(case["claim_ceiling"]):
        errors.append(f"{cid}: missing claim ceiling")
    return errors

def validate(casebook,schema_path):
    schema=json.loads(schema_path.read_text(encoding="utf-8"))
    Draft202012Validator.check_schema(schema)
    validator=Draft202012Validator(schema,format_checker=FormatChecker())
    rows=load(casebook); ids=[]; se=[]; me=[]
    for row in rows:
        cid=row.get("case_id","?"); ids.append(cid)
        for err in validator.iter_errors(row):
            se.append({"case_id":cid,"path":"/"+"/".join(map(str,err.absolute_path)),"message":err.message})
        me.extend(semantic(row))
    dup=sorted(k for k,n in Counter(ids).items() if n>1)
    classes=Counter(row.get("case_class","UNKNOWN") for row in rows)
    ok=bool(rows) and not dup and not se and not me
    return {"status":"PASS" if ok else "FAIL","case_count":len(rows),"unique_case_ids":len(set(ids)),"duplicate_case_ids":dup,"case_classes":dict(sorted(classes.items())),"schema_error_count":len(se),"schema_errors":se,"semantic_error_count":len(me),"semantic_errors":me,"claim_ceiling":"PUBLIC_SYNTHETIC_FIXTURE_CONFORMANCE_ONLY"}

def main():
    p=argparse.ArgumentParser(); p.add_argument("casebook",type=Path); p.add_argument("schema",type=Path); p.add_argument("--output",type=Path); a=p.parse_args()
    result=validate(a.casebook,a.schema); rendered=json.dumps(result,indent=2,sort_keys=True)
    if a.output: a.output.write_text(rendered+"\n",encoding="utf-8")
    print(rendered); return 0 if result["status"]=="PASS" else 1

if __name__=="__main__": raise SystemExit(main())
