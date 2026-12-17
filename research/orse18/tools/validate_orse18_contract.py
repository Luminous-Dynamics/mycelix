#!/usr/bin/env python3
"""Independent small-graph oracle and schema conformance for ORSE-18 v0.1.

This is a fixture oracle, not the production verifier. It does not authenticate
signatures, referenced bytes, issuers, or real-world lineage attestations.
"""
from __future__ import annotations

import copy
import json
import sys
from pathlib import Path
from typing import Any

from jsonschema import Draft202012Validator, ValidationError

ROOT = Path(__file__).resolve().parents[3]
ORSE = ROOT / "research" / "orse18"
GRAPH_SCHEMA_PATH = ORSE / "schemas" / "typed-dependency-graph.v0.1.schema.json"
POLICY_SCHEMA_PATH = ORSE / "schemas" / "typed-dependency-policy.v0.1.schema.json"
GRAPH_PATH = ORSE / "fixtures" / "shared-availability-gateway.v0.1.json"
EXPECTED_PATH = ORSE / "fixtures" / "shared-availability-gateway.expected.v0.1.json"
POLICY_PATHS = {
    "static-measurement": ORSE / "fixtures" / "policies" / "static-measurement.v0.1.json",
    "availability-resilience": ORSE / "fixtures" / "policies" / "availability-resilience.v0.1.json",
}


class ContractError(ValueError):
    pass


def load_json(path: Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ContractError(f"cannot load {path.relative_to(ROOT)}: {exc}") from exc


def validator_for(path: Path) -> Draft202012Validator:
    schema = load_json(path)
    Draft202012Validator.check_schema(schema)
    return Draft202012Validator(schema)


def require_valid(validator: Draft202012Validator, value: Any, label: str) -> None:
    errors = sorted(
        validator.iter_errors(value),
        key=lambda error: list(map(str, error.absolute_path)),
    )
    if errors:
        details = "; ".join(
            f"{'/'.join(map(str, error.absolute_path)) or '<root>'}: {error.message}"
            for error in errors[:8]
        )
        raise ContractError(f"{label} should be valid: {details}")


def require_invalid(validator: Draft202012Validator, value: Any, label: str) -> None:
    try:
        validator.validate(value)
    except ValidationError:
        return
    raise ContractError(f"{label} unexpectedly passed schema validation")


def _attestation_valid_for(attestation: dict[str, Any], instant: int) -> bool:
    status = attestation.get("verification_status")
    if status == "invalid":
        raise ContractError("explicitly invalid dependency attestation")
    if status != "verified":
        return False
    if attestation.get("uncertainty") != "resolved":
        return False
    validity = attestation["validity"]
    start = validity.get("valid_from")
    end = validity.get("valid_until")
    if start is not None and end is not None and start > end:
        raise ContractError("inverted dependency validity interval")
    return (start is None or start <= instant) and (end is None or instant <= end)


MINIMUM_RELATION_MODES = {
    "measured_by": {"measurement_value"},
    "collected_by": {"measurement_value"},
    "derived_from": {"measurement_value"},
    "copied_from": {"measurement_value"},
    "shares_upstream_source": {"measurement_value"},
    "replayed_from": {"measurement_value"},
    "operated_by": {"measurement_value"},
    "calibrated_with": {"calibration"},
    "transformed_by": {"transformation"},
    "trained_on": {"transformation"},
    "powered_by": {"common_cause"},
    "clocked_by": {"timebase"},
    "transported_by": {"availability"},
    "stored_by": {"custody"},
    "authenticated_by": {"integrity"},
    "observed_under": {"common_cause"},
    "independently_replicated_under": set(),
}


def validate_graph_semantics(
    graph: dict[str, Any],
    supporting_origin_ids: set[str],
    instant: int,
) -> None:
    nodes = graph["nodes"]
    node_by_id: dict[str, dict[str, Any]] = {}
    for node in nodes:
        node_id = node["node_id"]
        if node_id in node_by_id:
            raise ContractError(f"duplicate node ID: {node_id}")
        node_by_id[node_id] = node

    edge_ids: set[str] = set()
    for edge in graph["edges"]:
        if edge["edge_id"] in edge_ids:
            raise ContractError(f"duplicate edge ID: {edge['edge_id']}")
        edge_ids.add(edge["edge_id"])
        if edge["from_node_id"] not in node_by_id or edge["to_node_id"] not in node_by_id:
            raise ContractError("dangling dependency edge")
        relation = edge["relation"]
        modes = set(edge["failure_modes"])
        minimum_modes = MINIMUM_RELATION_MODES[relation]
        if not minimum_modes.issubset(modes):
            raise ContractError(f"dependency relation {relation} omits minimum failure modes")
        if not modes and relation != "independently_replicated_under":
            raise ContractError("only independently_replicated_under may have no failure modes")
        _attestation_valid_for(edge["attestation"], instant)

    origins: dict[str, dict[str, Any]] = {}
    evidence_roots: set[str] = set()
    for record in graph["origins"]:
        origin_id = record["canonical_origin_id"]
        if origin_id in origins:
            raise ContractError(f"duplicate canonical origin: {origin_id}")
        if origin_id not in supporting_origin_ids:
            raise ContractError(f"graph origin is absent from OIRB support set: {origin_id}")
        node = node_by_id.get(record["evidence_node_id"])
        if not node or node["kind"] != "evidence_origin":
            raise ContractError(f"origin root is not an evidence_origin node: {origin_id}")
        if record["evidence_node_id"] in evidence_roots:
            raise ContractError("multiple canonical origins resolve to the same evidence root")
        evidence_roots.add(record["evidence_node_id"])
        modes: set[str] = set()
        for row in record["coverage_by_mode"]:
            if row["failure_mode"] in modes:
                raise ContractError(f"duplicate coverage row: {origin_id}/{row['failure_mode']}")
            modes.add(row["failure_mode"])
            _attestation_valid_for(row["attestation"], instant)
        origins[origin_id] = record


def _maximum_independent_set(origin_ids: list[str], conflicts: set[tuple[str, str]]) -> list[str]:
    """Exact exhaustive oracle for small frozen fixture graphs."""
    best: list[str] = []
    ordered = sorted(origin_ids)
    for mask in range(1 << len(ordered)):
        chosen = [ordered[i] for i in range(len(ordered)) if mask & (1 << i)]
        if len(chosen) <= len(best):
            continue
        selected = set(chosen)
        if all(not ({left, right} <= selected) for left, right in conflicts):
            best = chosen
    return best


def evaluate_reference(
    graph: dict[str, Any],
    policy: dict[str, Any],
    supporting_origin_ids: list[str],
    authenticated_support_upper_bound: int | None,
) -> dict[str, Any]:
    instant = policy["evaluation_time"]
    if not _attestation_valid_for(policy["policy_attestation"], instant):
        raise ContractError("claim-specific policy is not authenticated and time-valid")
    if graph["evaluated_at"] != instant:
        raise ContractError("policy and graph evaluation instants differ")
    required = set(policy["required_failure_modes"])
    origins_by_id = {record["canonical_origin_id"]: record for record in graph["origins"]}
    adjacency: dict[str, list[dict[str, Any]]] = {}
    for edge in graph["edges"]:
        adjacency.setdefault(edge["from_node_id"], []).append(edge)

    dependencies: dict[str, dict[str, set[str]]] = {}
    unresolved: set[str] = set()

    for origin_id in supporting_origin_ids:
        record = origins_by_id.get(origin_id)
        if record is None:
            unresolved.add(origin_id)
            dependencies[origin_id] = {}
            continue

        coverage_rows = {row["failure_mode"]: row for row in record["coverage_by_mode"]}
        complete: set[str] = set()
        for mode in required:
            row = coverage_rows.get(mode)
            if row and row["coverage"] == "Complete" and _attestation_valid_for(row["attestation"], instant):
                complete.add(mode)

        per_mode: dict[str, set[str]] = {mode: set() for mode in required}
        queue: list[tuple[str, frozenset[str] | None]] = [(record["evidence_node_id"], None)]
        visited: set[tuple[str, frozenset[str] | None]] = set()

        while queue:
            node_id, inherited = queue.pop()
            key = (node_id, inherited)
            if key in visited:
                continue
            visited.add(key)
            for edge in adjacency.get(node_id, []):
                edge_modes = set(edge["failure_modes"]) & required
                if not edge_modes:
                    # A shared replication protocol is recorded, but is not a
                    # dependence edge unless it declares a failure dimension.
                    continue
                path_modes = edge_modes if inherited is None else set(inherited) & edge_modes
                if not _attestation_valid_for(edge["attestation"], instant):
                    unresolved.add(origin_id)
                    continue
                if not path_modes:
                    continue
                for mode in path_modes:
                    per_mode[mode].add(edge["to_node_id"])
                queue.append((edge["to_node_id"], frozenset(path_modes)))

        if not required.issubset(complete) or origin_id in unresolved:
            unresolved.add(origin_id)
        dependencies[origin_id] = per_mode

    eligible = [origin for origin in supporting_origin_ids if origin not in unresolved]
    conflict_pairs: set[tuple[str, str]] = set()
    for i, left in enumerate(eligible):
        for right in eligible[i + 1:]:
            shared = any(
                dependencies[left].get(mode, set()) & dependencies[right].get(mode, set())
                for mode in required
            )
            if shared:
                conflict_pairs.add(tuple(sorted((left, right))))

    selected = _maximum_independent_set(eligible, conflict_pairs)
    lower = len(selected)
    all_resolved = not unresolved and len(eligible) == len(supporting_origin_ids)
    if (
        all_resolved
        and authenticated_support_upper_bound == len(supporting_origin_ids)
    ):
        upper: int | None = lower
    else:
        # The exact graph optimum applies only to enumerated origins. Preserve
        # a wider authenticated OIRB cap when unseen supporting origins remain possible.
        upper = authenticated_support_upper_bound

    threshold = policy["minimum_independent_origins"]
    if lower >= threshold:
        decision = "sufficient"
    elif upper is not None and upper < threshold:
        decision = "insufficient"
    else:
        decision = "indeterminate"

    return {
        "decision": decision,
        "independent_origin_count_lower_bound": lower,
        "possible_independent_origin_count_upper_bound": upper,
        "selected_origin_ids": selected,
        "unresolved_origin_ids": sorted(unresolved),
        "conflict_pairs": [list(pair) for pair in sorted(conflict_pairs)],
    }


def main() -> int:
    graph_schema = validator_for(GRAPH_SCHEMA_PATH)
    policy_schema = validator_for(POLICY_SCHEMA_PATH)
    graph = load_json(GRAPH_PATH)
    expected = load_json(EXPECTED_PATH)

    if graph["verifier_profile_ref"] != expected["oirb_verifier_profile_ref"]:
        raise ContractError("typed graph verifier does not match the OIRB verifier profile")
    require_valid(graph_schema, graph, "shared availability gateway graph")
    supporting = expected["supporting_origin_ids"]
    validate_graph_semantics(graph, set(supporting), graph["evaluated_at"])

    # Conditional schema semantics: independent replication context is allowed
    # with no failure modes; causal dependency edges are not.
    empty_replication = copy.deepcopy(graph)
    empty_replication["edges"].append({
        "edge_id": "a-replication-context-empty",
        "from_node_id": "origin-a",
        "to_node_id": "shared-protocol",
        "relation": "independently_replicated_under",
        "failure_modes": [],
        "attestation": copy.deepcopy(graph["edges"][0]["attestation"]),
    })
    require_valid(graph_schema, empty_replication, "empty-mode replication context")

    bad = copy.deepcopy(graph)
    bad["edges"][0]["failure_modes"] = []
    require_invalid(graph_schema, bad, "causal dependency edge with empty failure modes")

    bad = copy.deepcopy(graph)
    measured_edge = next(edge for edge in bad["edges"] if edge["relation"] == "measured_by")
    measured_edge["failure_modes"] = ["availability"]
    require_invalid(graph_schema, bad, "measured_by without measurement_value implication")

    bad = copy.deepcopy(graph)
    bad["edges"][0]["attestation"]["signature_ref"] = None
    require_invalid(graph_schema, bad, "verified attestation without signature reference")

    bad = copy.deepcopy(graph)
    bad["edges"][0]["from_node_id"] = "missing-node"
    try:
        validate_graph_semantics(bad, set(supporting), graph["evaluated_at"])
    except ContractError:
        pass
    else:
        raise ContractError("dangling graph edge unexpectedly passed semantic validation")

    bad = copy.deepcopy(graph)
    measured_edge = next(edge for edge in bad["edges"] if edge["relation"] == "measured_by")
    measured_edge["failure_modes"] = ["availability"]
    try:
        validate_graph_semantics(bad, set(supporting), graph["evaluated_at"])
    except ContractError:
        pass
    else:
        raise ContractError("measured_by omitted measurement_value but unexpectedly passed")

    bad = copy.deepcopy(graph)
    bad["origins"].append(copy.deepcopy(bad["origins"][0]))
    try:
        validate_graph_semantics(bad, set(supporting), graph["evaluated_at"])
    except ContractError:
        pass
    else:
        raise ContractError("duplicate origin record unexpectedly passed semantic validation")

    bad = copy.deepcopy(graph)
    bad["origins"][1]["evidence_node_id"] = bad["origins"][0]["evidence_node_id"]
    try:
        validate_graph_semantics(bad, set(supporting), graph["evaluated_at"])
    except ContractError:
        pass
    else:
        raise ContractError("duplicate evidence root unexpectedly passed semantic validation")

    reports = []
    for item in expected["cases"]:
        policy_name = item["policy_file"]
        policy = load_json(ORSE / "fixtures" / "policies" / policy_name)
        require_valid(policy_schema, policy, f"policy {policy_name}")
        if policy["minimum_independent_origins"] < expected["oirb_minimum_supporting_origins"]:
            raise ContractError(f"{policy_name}: typed threshold cannot be weaker than OIRB")
        if policy["required_failure_modes"] != item["required_failure_modes"]:
            raise ContractError(f"{policy_name}: policy modes do not match expected case")
        result = evaluate_reference(
            graph,
            policy,
            supporting,
            expected["authenticated_support_upper_bound"],
        )
        for key in (
            "decision",
            "independent_origin_count_lower_bound",
            "possible_independent_origin_count_upper_bound",
        ):
            expected_key = "expected_" + key
            if result[key] != item[expected_key]:
                raise ContractError(
                    f"{item['policy_ref']}: {key} expected {item[expected_key]!r}, got {result[key]!r}"
                )
        reports.append({"policy_ref": item["policy_ref"], **result})

    # An unverified policy cannot choose the dimensions used for evaluation.
    unverified_policy = load_json(POLICY_PATHS["static-measurement"])
    unverified_policy["policy_attestation"]["verification_status"] = "unverified"
    try:
        evaluate_reference(
            graph,
            unverified_policy,
            supporting,
            expected["authenticated_support_upper_bound"],
        )
    except ContractError:
        pass
    else:
        raise ContractError("unverified claim policy unexpectedly influenced decision")

    # An exact visible graph cannot shrink a wider authenticated OIRB cap.
    wider_upper = evaluate_reference(
        graph,
        load_json(POLICY_PATHS["availability-resilience"]),
        supporting,
        3,
    )
    if wider_upper["possible_independent_origin_count_upper_bound"] != 3:
        raise ContractError("exact visible graph incorrectly shrank wider authenticated upper bound")
    if wider_upper["decision"] != "indeterminate":
        raise ContractError("wider authenticated upper bound was incorrectly treated as insufficient")

    # An unverified required dependency must defer, not become independence.
    bad = copy.deepcopy(graph)
    bad["edges"][0]["attestation"]["verification_status"] = "unverified"
    result = evaluate_reference(
        bad,
        load_json(POLICY_PATHS["static-measurement"]),
        supporting,
        expected["authenticated_support_upper_bound"],
    )
    if result["decision"] != "indeterminate":
        raise ContractError("unverified dependency edge did not produce indeterminate")

    print("ORSE-18 schema and independent fixture oracle: PASS")
    print("Validated: graph schema, both policy schemas, positive/negative mutations.")
    for result in reports:
        print(
            f"{result['policy_ref']}: {result['decision']} "
            f"lower={result['independent_origin_count_lower_bound']} "
            f"upper={result['possible_independent_origin_count_upper_bound']}"
        )
    print("Scope: synthetic fixture semantics only; no cryptographic or physical verification.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ContractError, OSError, json.JSONDecodeError, ValidationError) as exc:
        print(f"ORSE-18 ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
