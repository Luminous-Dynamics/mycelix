#!/usr/bin/env python3
"""Deterministic local microbenchmark for regional-offer composition/ranking.

This measures only the Python reference validator and Pareto filter. It is not
an ION/SABR/CGR/IRF, transport, radio, provider, or end-to-end delivery test.
"""
from __future__ import annotations

import argparse
import copy
import json
import platform
import random
import statistics
import time
from pathlib import Path

from regional_federation import (
    compose_route, digest, dominates, load_json, offer_scope, pareto_frontier, without_key,
)

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "fixtures" / "route_request.synthetic.json"


def reseal_offer(offer: dict) -> None:
    offer["plan"]["commitment_digest"] = digest(without_key(offer["plan"], "commitment_digest"))
    authority = offer["bridge_authority"]
    if authority is not None:
        scope = {
            "offer_id": offer["offer_id"],
            "bridge_operator_id": authority["bridge_operator_id"],
            "source_region": offer["source_region"],
            "destination_region": offer["destination_region"],
            "membership_epoch": authority["membership_epoch"],
            "authorization_id": authority["authorization_id"],
            "valid_until_unix_s": authority["valid_until_unix_s"],
        }
        authority["evidence"]["scope_digest"] = digest(scope)
        authority["evidence"]["payload_digest"] = digest({"scope": scope, "decision": "authorized"})
    offer["evidence"]["scope_digest"] = digest(offer_scope(offer))
    offer["evidence"]["payload_digest"] = digest({"scope": offer_scope(offer), "offer": offer["offer_id"]})
    offer["offer_digest"] = digest(without_key(offer, "offer_digest"))


def make_candidates(base: dict, count: int, seed: int) -> list[dict]:
    rng = random.Random(seed)
    result = []
    for index in range(count):
        request = copy.deepcopy(base)
        suffix = f"-{index:04d}"
        boundary_a = f"passage-a{suffix}"
        boundary_b = f"passage-b{suffix}"
        boundary_edges = [
            (f"ingress-a{suffix}", boundary_a),
            (boundary_a, boundary_b),
            (boundary_b, f"destination-b{suffix}"),
        ]
        for hop, offer in enumerate(request["offers"]):
            new_id = offer["offer_id"] + suffix
            offer["offer_id"] = new_id
            offer["service"]["service_id"] += suffix
            offer["source_boundary"], offer["destination_boundary"] = boundary_edges[hop]
            offer["resource"]["resource_id"] += suffix
            offer["plan"]["revision"] += index
            offer["plan"]["implementation_revision"] = f"bench-revision-{index:04d}"
            offer["evidence"]["evidence_id"] += suffix
            offer["evidence"]["signature_ref"] += suffix
            offer["cost"]["amount_minor_units"] = rng.randint(100, 1200)
            offer["cost"]["energy_mwh"] = rng.randint(20, 400)
            offer["cost"]["metadata_exposure_rank"] = rng.randint(0, 3)
            offer["cost"]["relay_burden_units"] = rng.randint(0, 12)
            offer["service"]["fixed_transit_ns"] += rng.randint(0, 700_000_000)
            offer["service"]["transit_uncertainty_ns"] += rng.randint(0, 800_000_000)
            if offer["bridge_authority"] is not None:
                auth = offer["bridge_authority"]
                auth["authorization_id"] += suffix
                auth["membership_epoch"] += index
                auth["evidence"]["evidence_id"] += suffix
                auth["evidence"]["signature_ref"] += suffix
            reseal_offer(offer)
        request["request_id"] += suffix
        request["transaction_id"] += suffix
        request["offer_ids"] = [offer["offer_id"] for offer in request["offers"]]
        request["offer_plan_digests"] = {
            offer["offer_id"]: offer["plan"]["commitment_digest"] for offer in request["offers"]
        }
        result.append(request)
    return result


def percentile(values: list[int], q: float) -> int:
    if not values:
        return 0
    ordered = sorted(values)
    index = max(0, min(len(ordered) - 1, int((q * len(ordered) + 0.999999999))))
    return ordered[index]


def exhaustive_pareto_frontier(candidates: list[dict]) -> list[dict]:
    """Reference all-pairs definition retained as a benchmark/correctness oracle."""
    eligible = [c for c in candidates if c.get("status") == "ELIGIBLE_FOR_OWNER_BOOKING"]
    return sorted(
        [candidate for candidate in eligible
         if not any(other is not candidate and dominates(other["metrics"], candidate["metrics"])
                    for other in eligible)],
        key=lambda c: c["route_id"],
    )


def run_sweep(counts: list[int], repeats: int, seed: int) -> dict:
    base = load_json(FIXTURE)
    cold_start_ns = time.perf_counter_ns()
    compose_route(base)
    cold_start_ns = time.perf_counter_ns() - cold_start_ns
    results = []
    for count in counts:
        candidates = make_candidates(base, count, seed)
        compose_latencies: list[int] = []
        route_candidates = []
        for _ in range(repeats):
            route_candidates = []
            for request in candidates:
                started = time.perf_counter_ns()
                route_candidates.append(compose_route(request))
                compose_latencies.append(time.perf_counter_ns() - started)

        ranking_repeats = 30
        skyline_latencies: list[int] = []
        exhaustive_latencies: list[int] = []
        skyline_ids: list[str] = []
        exhaustive_ids: list[str] = []
        for repetition in range(ranking_repeats):
            if repetition % 2 == 0:
                started = time.perf_counter_ns()
                skyline = pareto_frontier(route_candidates)
                skyline_latencies.append(time.perf_counter_ns() - started)
                started = time.perf_counter_ns()
                exhaustive = exhaustive_pareto_frontier(route_candidates)
                exhaustive_latencies.append(time.perf_counter_ns() - started)
            else:
                started = time.perf_counter_ns()
                exhaustive = exhaustive_pareto_frontier(route_candidates)
                exhaustive_latencies.append(time.perf_counter_ns() - started)
                started = time.perf_counter_ns()
                skyline = pareto_frontier(route_candidates)
                skyline_latencies.append(time.perf_counter_ns() - started)
            skyline_ids = [item["route_id"] for item in skyline]
            exhaustive_ids = [item["route_id"] for item in exhaustive]
            if skyline_ids != exhaustive_ids:
                raise RuntimeError(f"Pareto frontier mismatch at {count} candidates")

        skyline_p50 = int(statistics.median(skyline_latencies))
        exhaustive_p50 = int(statistics.median(exhaustive_latencies))
        skyline_p95 = percentile(skyline_latencies, 0.95)
        exhaustive_p95 = percentile(exhaustive_latencies, 0.95)
        results.append({
            "candidate_count": count,
            "offer_count": count * 3,
            "compose_repeats": repeats,
            "ranking_repeats_per_algorithm": ranking_repeats,
            "compose_latency_ns": {
                "p50": int(statistics.median(compose_latencies)),
                "p95": percentile(compose_latencies, 0.95),
                "p99": percentile(compose_latencies, 0.99),
                "mean": int(statistics.mean(compose_latencies)),
            },
            "pareto_rank_latency_ns": {
                "optimized_pareto_dispatch": {
                    "p50": skyline_p50,
                    "p95": skyline_p95,
                    "p99": percentile(skyline_latencies, 0.99),
                },
                "exhaustive_all_pairs": {
                    "p50": exhaustive_p50,
                    "p95": percentile(exhaustive_latencies, 0.95),
                    "p99": percentile(exhaustive_latencies, 0.99),
                },
                "speedup_p50": round(exhaustive_p50 / skyline_p50, 3) if skyline_p50 else None,
                "speedup_p95": round(exhaustive_p95 / skyline_p95, 3) if skyline_p95 else None,
                "exact_frontier_equivalence": True,
            },
            "frontier_size": len(skyline_ids),
            "route_candidate_count": len(route_candidates),
        })
    return {
        "benchmark": "LCF_REGIONAL_DTN_COMPOSITION_MICROBENCH_V0.1",
        "classification": "LOCAL_SYNTHETIC_REFERENCE_MICROBENCHMARK_NOT_NETWORK_BENCHMARK",
        "python": platform.python_version(),
        "platform": platform.platform(),
        "processor": platform.processor() or "unspecified",
        "seed": seed,
        "cold_start_first_composition_ns": cold_start_ns,
        "results": results,
        "limitations": [
            "No ION/SABR/CGR/IRF implementation is executed or compared.",
            "No owner booking, routing daemon, network interface, RF/optical link or receiver is involved.",
            "Synthetic offers are generated in memory; no physical provider distribution is represented.",
            "Values are specific to this host, Python build and environment; they are not an SLO or SOTA result.",
            "The incremental skyline reduces comparisons when many candidates are dominated, but worst-case complexity remains quadratic when most candidates are non-dominated.",
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--counts", default="3,10,64,256,1024")
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--seed", type=int, default=20261220)
    parser.add_argument("--output", type=Path, default=ROOT / "reports" / "benchmark-comparison-v0.1.json")
    args = parser.parse_args()
    counts = [int(x) for x in args.counts.split(",") if x.strip()]
    if not counts or any(x < 1 for x in counts) or args.repeats < 1:
        parser.error("counts and repeats must be positive")
    result = run_sweep(counts, args.repeats, args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
