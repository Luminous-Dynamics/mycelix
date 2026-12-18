#!/usr/bin/env python3
"""Adversarial test-only mutations for the decision-value oracle."""
from __future__ import annotations
import copy,json,pathlib,subprocess,sys,tempfile
ROOT=pathlib.Path(__file__).resolve().parent; VALIDATOR=ROOT/"validate.py"; CORPUS=ROOT/"cases-v0.1.json"
def fns():
 def unknown(d): d["unmodeled_claim"]=True
 def remove(d): d["cases"].pop()
 def prior(d): d["cases"][0]["prior_by_world"]["retry_feedback_loop"]=0.2
 def loss(d): del d["cases"][0]["actions"][0]["loss_by_world"]["cpu_quota_saturation"]
 def probability(d): d["cases"][0]["probes"][0]["outcomes"][0]["probability_by_world"]["retry_feedback_loop"]=0.5
 def value(d): d["cases"][0]["expected"]["decision_value"]=1
 def shared(d): d["cases"][3]["probes"][0]["source_relationship"]="independent"
 def stale(d): d["cases"][4]["probes"][0]["current"]=True
 def authority(d): d["cases"][5]["probes"][0]["authorized"]=True
 def scope(d): d["cases"][6]["probes"][0]["scope_complete"]=True
 def budget(d): d["cases"][7]["budget"]={"time_units":1,"compute_units":1,"api_calls":1}
 def entropy(d):
  p=d["cases"][2]["probes"][0]
  p["outcomes"][0]["probability_by_world"]={"upstream_packet_loss":1.0,"downstream_queueing":0.0}
  p["outcomes"][1]["probability_by_world"]={"upstream_packet_loss":0.0,"downstream_queueing":1.0}
 def klass(d): d["cases"][1]["class"]="decision_sensitive"
 def probe(d):
  p=copy.deepcopy(d["cases"][0]["probes"][0]); p["id"]="unjustified_probe"; d["cases"][8]["probes"].append(p)
 def guess(d):
  e=d["cases"][8]["expected"]; e["mode"]="ACQUIRE"; e["probe_id"]="fabricated_probe"; e["action_id"]=None
 return [("unknown-property",unknown),("case-removal",remove),("prior-mass-corruption",prior),("incomplete-action-loss-table",loss),
 ("probability-does-not-sum-to-one",probability),("fabricated-decision-value",value),("shared-source-as-independent",shared),
 ("stale-evidence-as-current",stale),("authority-laundering",authority),("incomplete-scope-as-complete",scope),
 ("over-budget-probe-admitted",budget),("entropy-control-made-informative",entropy),("case-class-substitution",klass),
 ("unresolved-case-adds-probe",probe),("unsupported-confident-action",guess)]
def main()->int:
 base=json.loads(CORPUS.read_text(encoding="utf-8"))
 with tempfile.TemporaryDirectory(prefix="itops-evidence-mutations-") as td:
  path=pathlib.Path(td)/"mutated.json"
  for name,mutate in fns():
   candidate=copy.deepcopy(base); mutate(candidate); path.write_text(json.dumps(candidate),encoding="utf-8")
   r=subprocess.run([sys.executable,str(VALIDATOR),str(path)],capture_output=True,text=True)
   if r.returncode==0: print(f"FAIL: mutation unexpectedly accepted: {name}"); return 1
   print(f"REJECTED\t{name}")
 print("PASS: all 15/15 adversarial mutations rejected"); return 0
if __name__=="__main__": raise SystemExit(main())
