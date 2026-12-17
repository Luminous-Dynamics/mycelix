#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Small reference oracle for owner-local partial-order trace replay.

Synthetic benchmark code only. It does not authenticate owner records,
authorize actions, establish legal status, validate Holochain DHT state,
or prove external effects.
"""
from __future__ import annotations
import heapq, json
from collections import defaultdict
from datetime import datetime
from pathlib import Path

ROOT=Path(__file__).resolve().parent

def graph(trace):
    events=trace.get("events",[])
    by_id={}
    errors=[]
    for e in events:
        i=e.get("id")
        if not i or i in by_id: errors.append(f"invalid_or_duplicate_event_id:{i}")
        else: by_id[i]=e
    streams=trace.get("owner_streams",{})
    seqs=defaultdict(list)
    for e in events:
        owner=e.get("owner_stream"); seq=e.get("owner_seq")
        if owner not in streams: errors.append(f"unknown_owner_stream:{owner}")
        elif not isinstance(seq,int) or seq<1: errors.append(f"invalid_owner_sequence:{e.get('id')}")
        else: seqs[owner].append((seq,e["id"]))
    edges={i:set() for i in by_id}
    for e in events:
        i=e.get("id")
        if i not in edges: continue
        for p in e.get("predecessors",[]):
            if p not in by_id: errors.append(f"missing_predecessor:{p}->{i}")
            else: edges[p].add(i)
    for owner,items in seqs.items():
        items.sort()
        values=[n for n,_ in items]
        if len(values)!=len(set(values)): errors.append(f"duplicate_owner_sequence:{owner}")
        if values!=list(range(1,len(values)+1)): errors.append(f"owner_sequence_gap:{owner}")
        for (_,a),(_,b) in zip(items,items[1:]): edges[a].add(b)
    indegree={i:0 for i in by_id}
    for src,targets in edges.items():
        for target in targets: indegree[target]+=1
    ready=[i for i,n in indegree.items() if n==0]
    heapq.heapify(ready); order=[]
    while ready:
        i=heapq.heappop(ready); order.append(i)
        for target in sorted(edges[i]):
            indegree[target]-=1
            if indegree[target]==0: heapq.heappush(ready,target)
    if len(order)!=len(by_id): errors.append("causal_cycle")
    return by_id,edges,order,sorted(set(errors))

def validate(trace):
    errors=[]
    if trace.get("fixture_class")!="synthetic_reference_only": errors.append("fixture_not_synthetic")
    for k in ("contains_real_people","contains_real_locations","contains_real_measurements","live_external_effects","field_deployment_authorized"):
        if trace.get("scenario",{}).get(k) is not False: errors.append(f"scenario_flag_not_false:{k}")
    by_id,edges,order,graph_errors=graph(trace); errors.extend(graph_errors)
    object_ids={o.get("id") for o in trace.get("objects",[])}
    for e in trace.get("events",[]):
        if not set(e.get("objects",[])).issubset(object_ids): errors.append(f"unknown_object:{e.get('id')}")
        for field in ("valid_at","recorded_at"):
            try: datetime.fromisoformat(e[field].replace("Z","+00:00"))
            except (KeyError,TypeError,ValueError): errors.append(f"invalid_{field}:{e.get('id')}")
        p=e.get("payload",{})
        if e.get("kind")=="consultation_recorded" and p.get("consent")!="not_inferred": errors.append("consultation_promoted_to_consent")
        if e.get("kind")=="provider_acknowledgement" and p.get("independence_claim") in {"independent","qualified_independent"}: errors.append("provider_ack_claims_independence")
        if e.get("kind")=="sample_measurement_recorded":
            try: datetime.fromisoformat(p["sample_time"].replace("Z","+00:00"))
            except (KeyError,TypeError,ValueError): errors.append(f"invalid_sample_time:{e.get(chr(105)+chr(100))}")
    for name,frontier in trace.get("frontiers",{}).items():
        included={i for i,e in by_id.items() if e.get("owner_seq",0)<=frontier.get(e.get("owner_stream"),0)}
        for src,targets in edges.items():
            for dst in targets:
                if dst in included and src not in included: errors.append(f"non_closed_frontier:{name}:{src}->{dst}")
    return sorted(set(errors))

def topo(trace):
    by_id,edges,order,errors=graph(trace)
    if errors: raise ValueError(";".join(errors))
    return order

def replay(trace,frontier=None):
    errs=validate(trace)
    if errs: return {"disposition":"invalid_trace","errors":errs}
    by_id,edges,order,_=graph(trace)
    if frontier is None: frontier={s:max((e["owner_seq"] for e in trace["events"] if e["owner_stream"]==s),default=0) for s in trace["owner_streams"]}
    included=[e for e in trace["events"] if e["owner_seq"]<=frontier.get(e["owner_stream"],0)]
    ids={e["id"] for e in included}
    for src,targets in edges.items():
        for dst in targets:
            if dst in ids and src not in ids: return {"disposition":"invalid_cut","missing_predecessor":src,"dependent":dst}
    kinds=defaultdict(list)
    for e in included: kinds[e["kind"]].append(e)
    approvals=kinds["party_approval_recorded"]
    grants={e["payload"].get("mandate_ref") for e in kinds["mandate_granted"]}
    agreement="no_activation_record"
    for e in kinds["agreement_activated"]:
        p=e["payload"]; required=set(p.get("required_parties",[])); digest=p.get("terms_digest")
        ok={a["payload"].get("party") for a in approvals if a["payload"].get("terms_digest")==digest and a["payload"].get("mandate_ref") in grants}
        agreement="activation_event_and_exact_terms_approvals_structurally_present" if required and required.issubset(ok) else "not_all_exact_terms_approvals_supported"
    recognition=[{"from":e["payload"].get("from"),"to":e["payload"].get("to"),"scope":e["payload"].get("scope")} for e in kinds["local_recognition_profile_adopted"]]
    consultation=bool(kinds["consultation_recorded"]); dissent=bool(kinds["collective_dissent_recorded"])
    participation=("consulted_collective_dissent_unresolved_consent_not_established" if consultation and dissent else "consulted_consent_not_established" if consultation else "not_observed")
    provider=kinds["provider_acknowledgement"]; observers=kinds["observer_report"]
    independence="not_assessed"
    if provider: independence="provider_acknowledgement_not_independent_observation"
    if provider and observers:
        overlap=set(provider[0]["payload"].get("dependency_domains",[])) & set(observers[0]["payload"].get("dependency_domains",[]))
        if overlap: independence="known_shared_dependency_not_independent"
    revocations=kinds["mandate_revoked"]; attempts=kinds["operation_attempted"]
    mandate="no_revocation_in_view"
    if revocations:
        mandate="revocation_known_current_applicability_must_be_reassessed"
        effective=revocations[0]["payload"].get("effective_at",revocations[0]["valid_at"])
        if attempts and effective<=attempts[0]["valid_at"]: mandate="late_recorded_revocation_effective_before_attempt_owner_policy_review_required"
    effect_state="not_attempted"
    if attempts:
        reported={e["payload"].get("outcome","unknown") for e in attempts}
        effect_state=next(iter(reported)) if len(reported)==1 else "contested_or_multiple_attempt_outcomes"
        if provider: effect_state="provider_reported_only_or_unknown_effect"
    samples=kinds["sample_measurement_recorded"]
    latest=max(samples,key=lambda e:e["payload"].get("sample_time","")) if samples else None
    newest_seq=max(samples,key=lambda e:e["owner_seq"]) if samples else None
    outcome=("descriptive_partial_coverage_causality_not_established" if kinds["outcome_observation_recorded"] else "not_observed")
    remedy=("order_recorded_completion_not_established" if kinds["remedy_order_recorded"] and not kinds["remedy_completion_observed"] else "no_remedy_record")
    return {"disposition":"synthetic_replay_only","included_event_count":len(included),"included_event_ids":sorted(ids),
      "agreement_state":agreement,"recognition_edges":recognition,"participation_state":participation,
      "independence_state":independence,"effect_state":effect_state,"mandate_currentness_state":mandate,
      "sample_newest_by_sample_time":latest["payload"].get("sample_ref") if latest else None,
      "sample_newest_by_owner_sequence":newest_seq["payload"].get("sample_ref") if newest_seq else None,
      "outcome_state":outcome,"remedy_state":remedy,
      "claim_ceiling":"synthetic_partial_order_replay_not_authorization_or_truth"}

def load_fixture():
    return json.loads((ROOT/"EXTREL_COMPOSITION_TRACE_001.json").read_text())

if __name__=="__main__":
    t=load_fixture(); errors=validate(t)
    if errors: raise SystemExit("FAIL: "+";".join(errors))
    old=t["frontiers"]["as_known_before_late_revocation"]
    print("PASS partial-order reference trace")
    print(f"events={len(t['events'])} owner_streams={len(t['owner_streams'])}")
    print("AS_KNOWN",json.dumps(replay(t,old),sort_keys=True))
    print("CURRENT",json.dumps(replay(t),sort_keys=True))
    print("LIMIT: synthetic reference replay only; no owner authorization, legal status, physical truth or field effects")
