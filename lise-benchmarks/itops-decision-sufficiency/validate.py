#!/usr/bin/env python3
"""Test-only exact finite-state oracle for ITOPS decision-sufficiency fixtures."""
from __future__ import annotations
import json,math,pathlib,sys
from typing import Any
ROOT=pathlib.Path(__file__).resolve().parent
SCHEMA_PATH=ROOT/"schema-v0.1.json"; DEFAULT_CASES=ROOT/"cases-v0.1.json"; EPS=1e-9
def fail(m:str)->None: raise SystemExit(f"FAIL: {m}")
def close(a:float,b:float)->bool: return math.isclose(a,b,rel_tol=0.0,abs_tol=EPS)
def entropy(ps:list[float])->float: return -sum(p*math.log2(p) for p in ps if p>0.0)
def robust_choice(actions:list[dict[str,Any]],support:list[str])->tuple[float,list[str]]:
    scored=[(max(float(a["loss_by_world"][w]) for w in support),a["id"]) for a in actions]
    best=min(x[0] for x in scored); return best,sorted(aid for score,aid in scored if close(score,best))
def admission(p:dict[str,Any],b:dict[str,int])->str:
    if not p["authorized"]: return "DENIED"
    if not p["current"]: return "STALE"
    if not p["scope_complete"]: return "INCOMPLETE_SCOPE"
    if p["source_relationship"]=="shared_failure_domain": return "DEPENDENT_SOURCE"
    if p["source_relationship"]=="unknown": return "INDEPENDENCE_UNRESOLVED"
    if any(p["cost"][k]>b[k] for k in b): return "OVER_BUDGET"
    return "ADMITTED"
def eval_probe(c:dict[str,Any],p:dict[str,Any],base:float)->dict[str,Any]:
    status=admission(p,c["budget"]); support=c["initial_support"]; prior=c["prior_by_world"]
    for w in c["worlds"]:
        if not close(sum(float(o["probability_by_world"][w]) for o in p["outcomes"]),1.0): fail(f"{c['id']}/{p['id']}: outcome probabilities do not sum to one for {w}")
    py=[]; branches=[]
    for o in p["outcomes"]:
        dist=o["probability_by_world"]; po=sum(float(prior[w])*float(dist[w]) for w in support); py.append(po)
        worlds=sorted(w for w in support if float(dist[w])>0.0)
        if po>EPS and not worlds: fail(f"{c['id']}/{p['id']}: empty positive-probability branch")
        if po>EPS:
            loss,acts=robust_choice(c["actions"],worlds)
            branches.append({"outcome_id":o["id"],"support":worlds,"worst_case_loss":loss,"optimal_actions":acts})
    hy=entropy(py); hyw=sum(float(prior[w])*entropy([float(o["probability_by_world"][w]) for o in p["outcomes"]]) for w in support)
    mi=max(0.0,hy-hyw)
    if status!="ADMITTED":
        return {"admission":status,"decision_value":None,"worst_case_loss_after":None,"outcome_entropy_bits":hy,"mutual_information_bits":mi,"branches":branches}
    if not branches: fail(f"{c['id']}/{p['id']}: admitted probe has no possible outcome")
    after=max(float(x["worst_case_loss"]) for x in branches)
    return {"admission":status,"decision_value":max(0.0,base-after),"worst_case_loss_after":after,"outcome_entropy_bits":hy,"mutual_information_bits":mi,"branches":branches}
def validate(path:pathlib.Path)->list[dict[str,Any]]:
    try: d=json.loads(path.read_text(encoding="utf-8"))
    except (OSError,json.JSONDecodeError) as e: fail(f"cannot load corpus: {e}")
    try: import jsonschema
    except ImportError: fail("jsonschema missing; install requirements.txt")
    s=json.loads(SCHEMA_PATH.read_text(encoding="utf-8")); jsonschema.Draft202012Validator.check_schema(s)
    errors=sorted(jsonschema.Draft202012Validator(s).iter_errors(d),key=lambda e:list(e.path))
    if errors: fail(f"schema violation at {list(errors[0].path)}: {errors[0].message}")
    cases=d["cases"]; ids=[c["id"] for c in cases]
    if len(ids)!=len(set(ids)) or len(cases)!=9: fail("case IDs must be unique and exactly nine frozen cases must be present")
    required={
    "retry-collapse-decision-sensitive":"decision_sensitive",
    "mechanism-identification-with-invariant-action":"decision_invariant",
    "one-bit-world-independent-nuisance":"entropy_without_decision_value",
    "shared-failure-domain-is-not-independent":"correlated_evidence",
    "delayed-observation-not-available-at-frontier":"stale_evidence",
    "high-value-probe-without-authority":"unauthorized_probe",
    "incomplete-scope-cannot-support-negative-claim":"incomplete_scope",
    "decision-separating-probe-exceeds-budget":"over_budget_probe",
    "no-admissible-probe-preserve-unknown":"unresolved_frontier"}
    if {c["id"]:c["class"] for c in cases}!=required: fail("frozen case IDs/classes changed")
    reports=[]
    for c in cases:
        worlds=c["worlds"]; support=c["initial_support"]; prior=c["prior_by_world"]
        if len(worlds)!=len(set(worlds)) or set(prior)!=set(worlds) or set(support)-set(worlds): fail(f"{c['id']}: invalid world/support map")
        if any(float(prior[w])<=0 for w in support) or not close(sum(float(prior[w]) for w in support),1): fail(f"{c['id']}: prior mass on support must be 1 and positive")
        aids=[a["id"] for a in c["actions"]]
        if len(aids)!=len(set(aids)): fail(f"{c['id']}: duplicate action ID")
        for a in c["actions"]:
            if set(a["loss_by_world"])!=set(worlds): fail(f"{c['id']}/{a['id']}: loss map must cover worlds exactly")
        base,base_actions=robust_choice(c["actions"],support); results={}
        for p in c["probes"]:
            if p["id"] in results: fail(f"{c['id']}: duplicate probe ID")
            if set(p["cost"])!=set(c["budget"]): fail(f"{c['id']}/{p['id']}: cost and budget dimensions differ")
            oids=[o["id"] for o in p["outcomes"]]
            if len(oids)!=len(set(oids)): fail(f"{c['id']}/{p['id']}: duplicate outcome IDs")
            for o in p["outcomes"]:
                if set(o["probability_by_world"])!=set(worlds): fail(f"{c['id']}/{p['id']}: probabilities must cover all worlds")
            results[p["id"]]=eval_probe(c,p,base)
        positive=[(pid,r["decision_value"]) for pid,r in results.items() if r["admission"]=="ADMITTED" and r["decision_value"] is not None and r["decision_value"]>EPS]
        selected=None
        if positive:
            if len(positive)!=1: fail(f"{c['id']}: v0.1 requires exactly one positive-value probe")
            selected=positive[0][0]; mode="ACQUIRE"; action=None; value=float(positive[0][1])
        else:
            value=0.0 if results and all(r["admission"]=="ADMITTED" for r in results.values()) else None
            if len(base_actions)==1 and base_actions[0]=="escalate_without_mutation": mode="ESCALATE"; action="escalate_without_mutation"
            elif len(base_actions)==1: mode="STOP"; action=base_actions[0]
            else: fail(f"{c['id']}: minimax tie requires explicit escalation action")
        e=c["expected"]
        if (e["mode"],e["probe_id"],e["action_id"])!=(mode,selected,action): fail(f"{c['id']}: policy mismatch")
        if not close(float(e["baseline_worst_case_loss"]),base): fail(f"{c['id']}: baseline loss mismatch")
        if value is None:
            if e["decision_value"] is not None: fail(f"{c['id']}: inadmissible evidence received value credit")
        elif e["decision_value"] is None or not close(float(e["decision_value"]),value): fail(f"{c['id']}: decision value mismatch")
        kind=c["class"]
        if kind=="decision_sensitive":
            r=results[selected] if selected else None
            if r is None or not close(r["mutual_information_bits"],1) or not close(r["decision_value"],2): fail("decision-sensitive control must have MI=1, DV=2")
        elif kind=="decision_invariant":
            r=next(iter(results.values()))
            if r["admission"]!="ADMITTED" or not close(r["mutual_information_bits"],1) or not close(r["decision_value"],0) or len(base_actions)!=1: fail("invariant-action probe must have MI=1 and DV=0")
        elif kind=="entropy_without_decision_value":
            r=next(iter(results.values()))
            if r["admission"]!="ADMITTED" or not close(r["outcome_entropy_bits"],1) or not close(r["mutual_information_bits"],0) or not close(r["decision_value"],0): fail("nuisance must have H(Y)=1, I(W;Y)=0 and DV=0")
        elif results:
            need={"correlated_evidence":"DEPENDENT_SOURCE","stale_evidence":"STALE","unauthorized_probe":"DENIED","incomplete_scope":"INCOMPLETE_SCOPE","over_budget_probe":"OVER_BUDGET"}.get(kind)
            if need and next(iter(results.values()))["admission"]!=need: fail(f"{c['id']}: expected {need}")
        elif kind!="unresolved_frontier": fail(f"{c['id']}: expected adversarial probe")
        reports.append({"case":c["id"],"base":base,"base_actions":base_actions,"probe_results":results,"policy":{"mode":mode,"probe_id":selected,"action_id":action}})
    return reports
def main()->int:
    reports=validate(pathlib.Path(sys.argv[1]) if len(sys.argv)>1 else DEFAULT_CASES)
    print(f"PASS: Draft 2020-12 schema and {len(reports)} exact decision-sufficiency cases")
    for r in reports:
        p=r["policy"]; detail=", ".join(f"{pid}={x['admission']}/DV:{x['decision_value']}" for pid,x in r["probe_results"].items()) or "no probes"
        print(f"CASE\t{r['case']}\t{p['mode']}\t{p['probe_id'] or p['action_id']}\t{detail}")
    return 0
if __name__=="__main__": raise SystemExit(main())
