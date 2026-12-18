#!/usr/bin/env python3
"""Fail-closed synthetic legal-change scenario composition validator."""
from __future__ import annotations
import json,re,sys
from datetime import datetime
from pathlib import Path
from typing import Any
ROOT=Path(__file__).resolve().parents[1]
FIXTURE=ROOT/"fixtures"/"legal-impact-scenarios-v0.1.json"
HEX=re.compile(r"^[0-9a-f]{64}$")
class ScenarioError(ValueError): pass
def exact(v:Any,keys:set[str],name:str)->dict[str,Any]:
 if not isinstance(v,dict): raise ScenarioError(f"{name}: object required")
 if v.keys()!=keys: raise ScenarioError(f"{name}: missing={sorted(keys-v.keys())} extra={sorted(v.keys()-keys)}")
 return v
def digest(v:Any,name:str)->None:
 if not isinstance(v,str) or not HEX.fullmatch(v) or v=="0"*64: raise ScenarioError(f"{name}: non-placeholder SHA-256 required")
def instant(v:Any,name:str)->datetime:
 if not isinstance(v,str): raise ScenarioError(f"{name}: timestamp required")
 try: d=datetime.fromisoformat(v.replace("Z","+00:00"))
 except ValueError as e: raise ScenarioError(f"{name}: invalid timestamp") from e
 if d.tzinfo is None: raise ScenarioError(f"{name}: timezone offset required")
 return d
def disposition(s:dict[str,Any])->str:
 q=s["query"]; known=instant(q["known_at"],"known_at")
 legal=s["legal_basis"]; ob=s["obligation_binding"]; model=s["domain_model"]; ev=s["evidence"]; forecast=s["forecast"]; causal=s["causal_claim"]
 if legal["jurisdiction"]!=ob["jurisdiction"]: return "REJECTED"
 if ob["binding_status"] in {"STALE","MISMATCHED","MISSING"}: return "REJECTED"
 if ob["binding_status"]=="UNKNOWN": return "INDETERMINATE"
 if model["scope_ref"]!=ob["scope_ref"] or forecast["population_ref"]!=ob["scope_ref"]: return "REJECTED"
 for name in ("baseline","candidate"):
  band=forecast[name]
  if not (band["p10"]<=band["p50"]<=band["p90"]): return "REJECTED"
 late=ev["late_event_recorded_at"]
 if late is not None:
  recorded=instant(late,"late_event_recorded_at")
  if recorded>known and ev["late_event_included"]: return "REJECTED"
  if recorded<=known and not ev["late_event_included"]: return "REJECTED"
 if ev["observation_status"]=="INDEPENDENT":
  if not ev["independent_observation"] or ev["observation_receipt_sha256"] is None: return "REJECTED"
 elif ev["independent_observation"] or ev["observation_receipt_sha256"] is not None: return "REJECTED"
 if causal["class"] in {"NORMATIVE","OPERATIONAL"}: return "REJECTED"
 if causal["class"]=="CAUSAL":
  if not (causal["estimand_ref"] and causal["identification_strategy_ref"] and causal["pretrend_check"]=="PASS" and causal["independent_outcome"] and ev["independent_observation"] and ev["observation_status"]=="INDEPENDENT"): return "REJECTED"
 if s["scenario_mode"]=="CURRENT_OBLIGATION":
  if legal["applicability_disposition"]=="DOES_NOT_APPLY": return "REJECTED"
  if legal["applicability_disposition"] in {"CONFLICT","INDETERMINATE","UNSUPPORTED"}: return "INDETERMINATE"
  if legal["applicability_disposition"]!="APPLIES" or legal["source_status"]!="OFFICIAL": return "REVIEW_REQUIRED"
 else:
  if legal["applicability_disposition"]!="NOT_CLAIMED": return "REJECTED"
 if legal["interpretation_status"] in {"UNREVIEWED","CONTESTED","SUPERSEDED"}: return "REVIEW_REQUIRED"
 if model["calibration_status"]=="OUT_OF_SCOPE" or ev["frontier_status"]!="COMPLETE" or ev["coverage"]!="COMPLETE": return "INDETERMINATE"
 if model["calibration_status"] in {"NOT_RUN","REVIEW_REQUIRED"}: return "REVIEW_REQUIRED"
 if ev["observation_status"]=="PROVIDER_SELF_REPORT": return "REVIEW_REQUIRED"
 return "SCENARIO_ADMISSIBLE"
def validate(m:Any)->dict[str,int]:
 exact(m,{"profile","notice","scenarios"},"manifest")
 if m["profile"]!={"id":"LEGAL-IMPACT-EVAL-001","version":"0.1","claim_ceiling":"SCENARIO_COMPOSITION_ONLY"}: raise ScenarioError("unsupported profile")
 if m["notice"]!="SYNTHETIC_SCENARIOS_NO_REAL_LEGAL_OR_OPERATIONAL_OUTCOMES": raise ScenarioError("synthetic-only notice required")
 if not isinstance(m["scenarios"],list) or len(m["scenarios"])<12: raise ScenarioError("at least 12 scenarios required")
 ids=set(); counts={k:0 for k in ("SCENARIO_ADMISSIBLE","REVIEW_REQUIRED","INDETERMINATE","REJECTED")}
 for s in m["scenarios"]:
  exact(s,{"scenario_id","family","description","scenario_mode","query","legal_basis","obligation_binding","domain_model","evidence","forecast","constraints","causal_claim","expected_disposition","claim_ceiling"},"scenario")
  if not isinstance(s["scenario_id"],str) or not re.fullmatch(r"LEGAL-IMPACT-[0-9]{3}",s["scenario_id"]) or s["scenario_id"] in ids: raise ScenarioError("invalid/duplicate scenario ID")
  ids.add(s["scenario_id"])
  if s["claim_ceiling"]!="SCENARIO_COMPOSITION_ONLY": raise ScenarioError("claim ceiling promotion")
  exact(s["query"],{"valid_at","known_at","evaluation_as_of"},"query")
  for k in ("valid_at","known_at","evaluation_as_of"): instant(s["query"][k],k)
  exact(s["legal_basis"],{"instrument_ref","provision_ref","jurisdiction","source_sha256","interpretation_status","applicability_disposition","source_status"},"legal_basis")
  exact(s["obligation_binding"],{"owner_ref","obligation_id","jurisdiction","profile_version","profile_sha256","binding_status","unit","denominator","scope_ref"},"obligation_binding")
  exact(s["domain_model"],{"owner_ref","model_id","build_sha256","scope_ref","calibration_status","population_scope","model_revision"},"domain_model")
  exact(s["evidence"],{"frontier_status","coverage","late_event_recorded_at","late_event_included","observation_status","observation_receipt_sha256","independent_observation"},"evidence")
  exact(s["forecast"],{"metric","unit","baseline","candidate","population_ref","horizon_days"},"forecast")
  exact(s["constraints"],{"rights_review","safety_floor","minimum_service_floor","worst_decile_change"},"constraints")
  exact(s["causal_claim"],{"class","estimand_ref","identification_strategy_ref","pretrend_check","independent_outcome"},"causal_claim")
  for label,value in (("source digest",s["legal_basis"]["source_sha256"]),("obligation digest",s["obligation_binding"]["profile_sha256"]),("model digest",s["domain_model"]["build_sha256"])): digest(value,label)
  if s["evidence"]["observation_receipt_sha256"] is not None: digest(s["evidence"]["observation_receipt_sha256"],"observation receipt")
  for n in ("baseline","candidate"):
   band=exact(s["forecast"][n],{"p10","p50","p90"},"forecast interval")
   if any(type(x) not in (int,float) for x in band.values()): raise ScenarioError("forecast quantiles must be numeric")
  actual=disposition(s)
  if actual!=s["expected_disposition"]: raise ScenarioError(f"{s['scenario_id']}: expected {s['expected_disposition']}, actual {actual}")
  counts[actual]+=1
 return counts
def main()->int:
 try:
  m=json.loads(FIXTURE.read_text(encoding="utf-8")); counts=validate(m)
 except (OSError,json.JSONDecodeError,ScenarioError) as e:
  print(f"LEGAL_IMPACT_EVAL_FAIL: {e}",file=sys.stderr); return 1
 print("LEGAL_IMPACT_EVAL_PASS scenarios="+str(len(m["scenarios"]))+" "+" ".join(f"{k}={v}" for k,v in counts.items()))
 print("NONCLAIMS: legal applicability, compliance, causality, engineering safety and real-world service improvement")
 return 0
if __name__=="__main__": raise SystemExit(main())
