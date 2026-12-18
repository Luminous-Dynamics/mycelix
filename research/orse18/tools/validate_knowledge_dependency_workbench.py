#!/usr/bin/env python3
"""Validate the synthetic ORSE-18 Knowledge workbench contract.

This validates fixture/schema alignment and the claim-policy metamorphic setup.
It does not execute the Rust evaluator, verify signatures, or establish truth.
"""
from __future__ import annotations

import json
from pathlib import Path

from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parents[1]


def load(relative: str):
    return json.loads((ROOT / relative).read_text(encoding="utf-8"))


def validate_schema(schema_relative: str, fixture_relative: str) -> dict:
    schema = load(schema_relative)
    fixture = load(fixture_relative)
    Draft202012Validator.check_schema(schema)
    Draft202012Validator(schema).validate(fixture)
    return fixture


def require(condition: bool, message: str) -> None:
    if not condition:
        raise SystemExit(f"FAIL: {message}")


def main() -> int:
    graph = validate_schema(
        "schemas/typed-dependency-graph.v0.1.schema.json",
        "fixtures/shared-availability-gateway.v0.1.json",
    )
    static_policy = validate_schema(
        "schemas/typed-dependency-policy.v0.1.schema.json",
        "fixtures/policies/static-measurement.v0.1.json",
    )
    availability_policy = validate_schema(
        "schemas/typed-dependency-policy.v0.1.schema.json",
        "fixtures/policies/availability-resilience.v0.1.json",
    )
    base_profile = validate_schema(
        "schemas/evidence-independence-profile.v1.schema.json",
        "fixtures/shared-availability-gateway.oirb-profile.v0.1.json",
    )
    expected = load("fixtures/shared-availability-gateway.expected.v0.1.json")

    require(graph["claim_digest"] == base_profile["claim_digest"], "OIRB profile claim digest differs from graph claim")
    require(graph["verifier_profile_ref"] == base_profile["verifier_profile_ref"], "OIRB verifier profile differs from graph verifier")
    require(graph["graph_ref"] == expected["graph_ref"], "expected fixture graph reference mismatch")
    require(graph["evaluated_at"] == expected["evaluated_at"], "expected fixture evaluation instant mismatch")
    require(base_profile["minimum_supporting_origins"] == expected["oirb_minimum_supporting_origins"], "OIRB threshold differs from expected fixture")
    require(base_profile["canonical_supporting_origin_ids"] == expected["supporting_origin_ids"], "OIRB origin set differs from expected fixture")
    require(base_profile["possible_supporting_origins_upper_bound"] == expected["authenticated_support_upper_bound"], "OIRB authenticated upper bound mismatch")

    expected_policies = {
        "static-measurement.v0.1.json": static_policy,
        "availability-resilience.v0.1.json": availability_policy,
    }
    require(len(expected["cases"]) == 2, "expected fixture must define exactly two claim profiles")
    for case in expected["cases"]:
        policy = expected_policies.get(case["policy_file"])
        require(policy is not None, f"unknown policy file in expected fixture: {case['policy_file']}")
        require(policy["claim_profile_id"] == case["policy_ref"], f"claim profile reference mismatch for {case['policy_file']}")
        require(policy["required_failure_modes"] == case["required_failure_modes"], f"required failure modes mismatch for {case['policy_file']}")
        require(policy["evaluation_time"] == graph["evaluated_at"], f"policy evaluation time differs from graph for {case['policy_file']}")
        require(policy["minimum_independent_origins"] == base_profile["minimum_supporting_origins"], f"policy threshold differs from base OIRB profile for {case['policy_file']}")

    static_modes = set(static_policy["required_failure_modes"])
    availability_modes = set(availability_policy["required_failure_modes"])
    require(static_modes == {"measurement_value"}, "static measurement profile must only require measurement_value")
    require(availability_modes == {"measurement_value", "availability"}, "availability profile must additionally require availability")

    gateway_edges = [
        edge for edge in graph["edges"]
        if edge["relation"] == "transported_by" and "availability" in edge["failure_modes"]
    ]
    require(len(gateway_edges) == 2, "both origins must traverse the shared gateway for availability")
    contextual_edges = [
        edge for edge in graph["edges"]
        if edge["relation"] == "independently_replicated_under"
    ]
    require(len(contextual_edges) == 2, "both contextual replication edges must be retained")
    require(all(not edge["failure_modes"] for edge in contextual_edges), "context-only replication edges must not imply a failure dependency")

    origin_ids = {origin["canonical_origin_id"] for origin in graph["origins"]}
    require(origin_ids == set(expected["supporting_origin_ids"]), "graph origins differ from the expected OIRB supporting set")

    outcomes = {case["policy_file"]: case["expected_decision"] for case in expected["cases"]}
    bounds = {case["policy_file"]: case["expected_independent_origin_count_lower_bound"] for case in expected["cases"]}
    require(outcomes["static-measurement.v0.1.json"] == "sufficient" and bounds["static-measurement.v0.1.json"] == 2,
            "static measurement expected outcome must retain both origins")
    require(outcomes["availability-resilience.v0.1.json"] == "insufficient" and bounds["availability-resilience.v0.1.json"] == 1,
            "availability profile expected outcome must expose the shared gateway conflict")

    print("ORSE-18 Knowledge workbench fixture/schema validation: PASS")
    print(f"Graph: {graph['graph_ref']} · {len(graph['nodes'])} nodes · {len(graph['edges'])} edges")
    print(f"OIRB: {len(base_profile['canonical_supporting_origin_ids'])} synthetic supporting origins · threshold {base_profile['minimum_supporting_origins']}")
    print("Static measurement expected: sufficient · independent-origin lower bound 2")
    print("Availability resilience expected: insufficient · independent-origin lower bound 1")
    print("Context-only independently_replicated_under edges: retained, not counted as failure dependencies")
    print("BOUNDARY: fixture/schema contract only; Rust evaluator and cryptographic verification are not executed here.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
