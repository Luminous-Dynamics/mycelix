#!/usr/bin/env python3
"""Synthetic source-dependency assurance oracle for EXTREL research.

The oracle identifies declared dependency overlap between evidence artifacts.
It never establishes statistical independence, truth, authority, or legal status.
"""
from __future__ import annotations

import json
from collections import defaultdict
from datetime import datetime
from pathlib import Path
from typing import Any

AXIS_RELATIONS: dict[str, frozenset[str]] = {
    "observation_lineage": frozenset({
        "derived_from", "copied_from", "uses_raw_observation", "same_raw_dataset",
    }),
    "measurement_process": frozenset({
        "same_instrument", "same_calibration", "same_operator", "same_sampling_method",
    }),
    "chain_of_custody": frozenset({
        "shared_chain_of_custody", "same_collector", "shared_transfer_route",
    }),
    "analysis_process": frozenset({
        "same_model_run", "same_code", "same_analyst", "reused_interpretation",
    }),
    "governance_influence": frozenset({
        "same_controller", "shared_funder", "same_appointing_authority", "shared_reporting_line",
    }),
}
COVERAGE_STATES = frozenset({"complete", "incomplete", "unknown", "disputed"})


class GraphValidationError(ValueError):
    """Raised when the dependency graph is malformed or internally inconsistent."""


def _nonempty(value: Any, field: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise GraphValidationError(f"{field} must be a non-empty string")
    return value.strip()


def _parse_datetime(value: Any, field: str) -> None:
    if not isinstance(value, str):
        raise GraphValidationError(f"{field} must be an ISO-8601 datetime")
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
        if parsed.utcoffset() is None:
            raise ValueError("timezone offset required")
    except ValueError as exc:
        raise GraphValidationError(f"{field} must be an ISO-8601 datetime") from exc


def _axis_cycle_exists(adjacency: dict[str, set[str]]) -> bool:
    """Detect cycles iteratively so long provenance chains cannot exhaust recursion."""
    visited: set[str] = set()
    active: set[str] = set()

    for root in adjacency:
        if root in visited:
            continue
        active.add(root)
        stack: list[tuple[str, Any]] = [(root, iter(adjacency.get(root, set())))]
        while stack:
            node, dependencies = stack[-1]
            try:
                dependency = next(dependencies)
            except StopIteration:
                stack.pop()
                active.remove(node)
                visited.add(node)
                continue
            if dependency in active:
                return True
            if dependency not in visited:
                active.add(dependency)
                stack.append((dependency, iter(adjacency.get(dependency, set()))))
    return False


def validate_graph(doc: dict[str, Any]) -> None:
    if not isinstance(doc, dict):
        raise GraphValidationError("document must be an object")
    _nonempty(doc.get("profile_id"), "profile_id")
    if doc.get("schema_version") != "0.1.0":
        raise GraphValidationError("schema_version must be 0.1.0")
    if doc.get("fixture_class") != "synthetic_reference_only":
        raise GraphValidationError("fixture_class must be synthetic_reference_only")

    nodes = doc.get("nodes")
    edges = doc.get("edges")
    comparisons = doc.get("comparisons")
    coverage = doc.get("coverage")
    unresolved = doc.get("unresolved_dependencies", [])
    if not isinstance(nodes, list) or not nodes:
        raise GraphValidationError("nodes must be a non-empty array")
    if not isinstance(edges, list):
        raise GraphValidationError("edges must be an array")
    if not isinstance(comparisons, list) or not comparisons:
        raise GraphValidationError("comparisons must be a non-empty array")
    if not isinstance(coverage, dict):
        raise GraphValidationError("coverage must be an object")
    if not isinstance(unresolved, list):
        raise GraphValidationError("unresolved_dependencies must be an array")

    node_ids: set[str] = set()
    for index, node in enumerate(nodes):
        if not isinstance(node, dict):
            raise GraphValidationError(f"nodes[{index}] must be an object")
        node_id = _nonempty(node.get("id"), f"nodes[{index}].id")
        _nonempty(node.get("kind"), f"nodes[{index}].kind")
        if node_id in node_ids:
            raise GraphValidationError(f"duplicate node id: {node_id}")
        node_ids.add(node_id)

    edge_keys: set[tuple[str, str, str, str]] = set()
    adjacency_by_axis: dict[str, dict[str, set[str]]] = {
        axis: defaultdict(set) for axis in AXIS_RELATIONS
    }
    for index, edge in enumerate(edges):
        if not isinstance(edge, dict):
            raise GraphValidationError(f"edges[{index}] must be an object")
        src = _nonempty(edge.get("from"), f"edges[{index}].from")
        dst = _nonempty(edge.get("to"), f"edges[{index}].to")
        axis = _nonempty(edge.get("axis"), f"edges[{index}].axis")
        relation = _nonempty(edge.get("relation"), f"edges[{index}].relation")
        if src not in node_ids or dst not in node_ids:
            raise GraphValidationError(f"edge references unknown node: {src}->{dst}")
        if src == dst:
            raise GraphValidationError(f"self dependency is not allowed: {src}")
        if axis not in AXIS_RELATIONS:
            raise GraphValidationError(f"unknown dependency axis: {axis}")
        if relation not in AXIS_RELATIONS[axis]:
            raise GraphValidationError(f"relation {relation} is not allowed on axis {axis}")
        key = (src, dst, axis, relation)
        if key in edge_keys:
            raise GraphValidationError(f"duplicate dependency edge: {key}")
        edge_keys.add(key)
        adjacency_by_axis[axis][src].add(dst)
    for axis, adjacency in adjacency_by_axis.items():
        if _axis_cycle_exists(adjacency):
            raise GraphValidationError(f"dependency cycle on axis: {axis}")

    if set(coverage) != set(AXIS_RELATIONS):
        raise GraphValidationError("coverage must declare every dependency axis exactly once")
    unresolved_by_axis: dict[str, list[str]] = {axis: [] for axis in AXIS_RELATIONS}
    for index, item in enumerate(unresolved):
        if not isinstance(item, dict):
            raise GraphValidationError(f"unresolved_dependencies[{index}] must be an object")
        axis = _nonempty(item.get("axis"), f"unresolved_dependencies[{index}].axis")
        reference = _nonempty(item.get("reference"), f"unresolved_dependencies[{index}].reference")
        if axis not in AXIS_RELATIONS:
            raise GraphValidationError(f"unknown unresolved dependency axis: {axis}")
        unresolved_by_axis[axis].append(reference)

    for axis in AXIS_RELATIONS:
        record = coverage[axis]
        if not isinstance(record, dict):
            raise GraphValidationError(f"coverage.{axis} must be an object")
        state = record.get("state")
        if not isinstance(state, str) or state not in COVERAGE_STATES:
            raise GraphValidationError(f"coverage.{axis}.state must be one of {sorted(COVERAGE_STATES)}")
        if state == "complete":
            _nonempty(record.get("review_ref"), f"coverage.{axis}.review_ref")
            _nonempty(record.get("reviewer_ref"), f"coverage.{axis}.reviewer_ref")
            _parse_datetime(record.get("checked_at"), f"coverage.{axis}.checked_at")
            if unresolved_by_axis[axis]:
                raise GraphValidationError(
                    f"coverage.{axis} cannot be complete while unresolved references exist"
                )

    comparison_ids: set[str] = set()
    for index, comparison in enumerate(comparisons):
        if not isinstance(comparison, dict):
            raise GraphValidationError(f"comparisons[{index}] must be an object")
        cid = _nonempty(comparison.get("id"), f"comparisons[{index}].id")
        left = _nonempty(comparison.get("left"), f"comparisons[{index}].left")
        right = _nonempty(comparison.get("right"), f"comparisons[{index}].right")
        if cid in comparison_ids:
            raise GraphValidationError(f"duplicate comparison id: {cid}")
        comparison_ids.add(cid)
        if left not in node_ids or right not in node_ids:
            raise GraphValidationError(f"comparison {cid} references unknown node")
        if left == right:
            raise GraphValidationError(f"comparison {cid} must compare two distinct nodes")


def _dependency_closure(start: str, adjacency: dict[str, set[str]]) -> set[str]:
    reached: set[str] = set()
    stack = list(adjacency.get(start, set()))
    while stack:
        node = stack.pop()
        if node in reached:
            continue
        reached.add(node)
        stack.extend(adjacency.get(node, set()) - reached)
    return reached


def assess_graph(doc: dict[str, Any]) -> dict[str, Any]:
    """Assess declared shared dependencies while preserving open-world uncertainty."""
    validate_graph(doc)
    edges_by_axis: dict[str, dict[str, set[str]]] = {
        axis: defaultdict(set) for axis in AXIS_RELATIONS
    }
    for edge in doc["edges"]:
        edges_by_axis[edge["axis"]][edge["from"]].add(edge["to"])

    unresolved_by_axis: dict[str, list[str]] = {axis: [] for axis in AXIS_RELATIONS}
    for item in doc.get("unresolved_dependencies", []):
        unresolved_by_axis[item["axis"]].append(item["reference"])

    evaluations: list[dict[str, Any]] = []
    closure_cache: dict[tuple[str, str], set[str]] = {}

    def cached_closure(axis: str, source: str) -> set[str]:
        key = (axis, source)
        if key not in closure_cache:
            closure_cache[key] = _dependency_closure(source, edges_by_axis[axis])
        return closure_cache[key]

    for comparison in sorted(doc["comparisons"], key=lambda item: item["id"]):
        left, right = comparison["left"], comparison["right"]
        axis_results: dict[str, dict[str, Any]] = {}
        shared_axes: list[str] = []
        unknown_axes: list[str] = []
        for axis in AXIS_RELATIONS:
            left_deps = cached_closure(axis, left)
            right_deps = cached_closure(axis, right)
            shared = sorted(left_deps & right_deps)
            inventory = doc["coverage"][axis]
            if shared:
                state = "declared_shared_dependency"
                shared_axes.append(axis)
            elif inventory["state"] == "complete" and not unresolved_by_axis[axis]:
                state = "no_declared_shared_dependency_in_reviewed_scope"
            else:
                state = "unknown_or_incomplete"
                unknown_axes.append(axis)
            axis_results[axis] = {
                "state": state,
                "shared_dependency_nodes": shared,
                "coverage_state": inventory["state"],
                "unresolved_references": sorted(unresolved_by_axis[axis]),
                "review_ref": inventory.get("review_ref"),
            }

        if shared_axes and unknown_axes:
            overall = "shared_dependencies_detected_other_axes_unknown"
        elif shared_axes:
            overall = "shared_dependency_detected"
        elif not unknown_axes:
            overall = "no_declared_shared_dependency_in_reviewed_scope"
        else:
            overall = "unknown_or_incomplete"
        evaluations.append({
            "comparison_id": comparison["id"],
            "left": left,
            "right": right,
            "overall": overall,
            "shared_dependency_axes": shared_axes,
            "unknown_axes": unknown_axes,
            "axes": axis_results,
            "independence_conclusion": "not_established_by_this_profile",
        })

    return {
        "profile_id": doc["profile_id"],
        "schema_version": doc["schema_version"],
        "claim_ceiling": "declared_dependency_overlap_only_not_independence_truth_or_authority",
        "comparisons": evaluations,
    }


def load_fixture(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as handle:
        value = json.load(handle)
    if not isinstance(value, dict):
        raise GraphValidationError("fixture root must be an object")
    return value


def main() -> int:
    fixture = Path(__file__).with_name("SOURCE_DEPENDENCY_FIXTURE_001.json")
    result = assess_graph(load_fixture(fixture))
    print(json.dumps(result, indent=2, sort_keys=True))
    print("LIMIT: declared dependency overlap only; no statistical independence or truth claim")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
