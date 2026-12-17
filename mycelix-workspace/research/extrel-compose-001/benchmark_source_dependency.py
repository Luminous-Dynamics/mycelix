#!/usr/bin/env python3
"""Reproducible structural dependency-graph microbenchmark (not SOTA)."""
from __future__ import annotations
import json, platform, statistics, sys, time, tracemalloc
from pathlib import Path
from source_dependency_assurance import AXIS_RELATIONS, assess_graph, validate_graph

ROOT=Path(__file__).parent

def fixture(n:int)->dict:
    nodes=[{"id":"left","kind":"evidence_artifact"},{"id":"right","kind":"evidence_artifact"}]
    edges=[]
    for i in range(n):
        dep=f"dep:{i:06d}"
        nodes.append({"id":dep,"kind":"dependency"})
        for artifact in ("left","right"):
            edges.append({"from":artifact,"to":dep,"axis":"observation_lineage","relation":"derived_from"})
    coverage={}
    for axis in AXIS_RELATIONS:
        coverage[axis]={"state":"incomplete"}
    return {"profile_id":"EXTREL-SOURCE-DEPENDENCY-SCALE-001","schema_version":"0.2.0",
            "fixture_class":"synthetic_reference_only","nodes":nodes,"edges":edges,
            "coverage":coverage,"comparisons":[{"id":"c1","left":"left","right":"right"}]}

def sample(doc:dict,repeats:int=5)->dict:
    val=[]; run=[]; mem=[]
    for _ in range(repeats):
        start=time.perf_counter_ns(); validate_graph(doc); val.append((time.perf_counter_ns()-start)/1e6)
        tracemalloc.start(); start=time.perf_counter_ns(); assess_graph(doc); run.append((time.perf_counter_ns()-start)/1e6)
        _,peak=tracemalloc.get_traced_memory();tracemalloc.stop();mem.append(peak)
    return {"validation_median_ms":round(statistics.median(val),3),
            "assessment_median_ms":round(statistics.median(run),3),
            "peak_traced_allocation_median_bytes":int(statistics.median(mem)),"repeats":repeats}

def main()->int:
    sizes=(100,1000,10000)
    report={"benchmark_id":"EXTREL-SOURCE-DEPENDENCY-SCALE-001",
            "classification":"synthetic_structural_microbenchmark_not_vendor_or_SOTA_comparison",
            "python":platform.python_version(),"platform":platform.platform(),
            "timing_method":"perf_counter_ns; five-run medians",
            "memory_method":"tracemalloc peak during assess_graph; five-run median",
            "results":[],"excluded":["network","storage","signature_validation","DHT_validation","human_review","dependency_discovery","statistical_inference"]}
    for n in sizes:
        doc=fixture(n); row={"shared_dependency_nodes":n,"events_or_artifacts":2,
                            "dependency_edges":2*n,"graph_nodes":len(doc["nodes"]),**sample(doc)}
        report["results"].append(row)
    (ROOT/"SOURCE_DEPENDENCY_SCALE_RESULTS_001.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(report,indent=2))
    return 0
if __name__=="__main__":
    raise SystemExit(main())
