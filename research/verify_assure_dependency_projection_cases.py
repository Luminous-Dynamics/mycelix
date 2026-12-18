#!/usr/bin/env python3
"""Independent Python reference walk for ASSURE dependency projection v0.1."""
import json
import sys
from collections import defaultdict
from pathlib import Path

DIMS = (
    "evaluator_identity", "evaluator_profile_identity", "implementation_lineage",
    "specification_lineage", "expected_answer_lineage", "test_corpus_lineage",
    "source_evidence_lineage", "toolchain_distribution", "repository_control",
    "execution_provider", "runner_image", "runtime", "input_acquisition",
    "operator_control", "trust_root",
)
RELATIONS = (
    "same_artifact", "same_issuer", "same_trust_root", "same_operator",
    "same_upstream_data", "derived_from", "mirror_or_republish",
    "potentially_correlated", "dependency_unknown",
    "independence_established_for_profile", "operated_by", "controlled_by",
    "verified_by", "trusted_by",
)


def fail(error):
    return {"error": error, "disposition": None, "bindings": [],
            "selected_node_ids": [], "selected_edge_ids": []}


def active(record, header):
    def contains(interval, instant):
        until = interval["until_unix_exclusive"]
        return interval["from_unix"] <= instant and (until is None or instant < until)
    return (contains(record["valid_time"], header["as_of_valid_time_unix"])
            and contains(record["recorded_time"], header["snapshot_transaction_time_unix"]))


def project(graph):
    h = graph["header"]
    rules_list = graph["relation_policy"]["rules"]
    rules = {row["relation"]: row["disposition"] for row in rules_list}
    if len(rules) != len(rules_list) or set(rules) != set(RELATIONS):
        return fail("InvalidHeader")
    if graph["relation_policy"]["sha256"] != h["relation_policy_sha256"]:
        return fail("InvalidHeader")
    if (not graph["role_bindings"] or len(graph["role_bindings"]) > 256
            or not graph["nodes"] or len(graph["nodes"]) > 100_000
            or len(graph["edges"]) > 500_000):
        return fail("InputGraphTooLarge")
    if (h["max_depth"] <= 0 or h["max_depth"] > 4096
            or h["max_nodes_per_binding"] <= 0 or h["max_nodes_per_binding"] > 100_000
            or h["max_edges_per_binding"] <= 0 or h["max_edges_per_binding"] > 500_000
            or h["max_witnesses_per_binding"] <= 0 or h["max_witnesses_per_binding"] > 1_000_000):
        return fail("ZeroBudget" if min(h["max_depth"], h["max_nodes_per_binding"],
                                         h["max_edges_per_binding"], h["max_witnesses_per_binding"]) <= 0
                    else "InputGraphTooLarge")

    nodes = {n["node_id"]: n for n in graph["nodes"]}
    edges = {e["edge_id"]: e for e in graph["edges"]}
    bindings_map = {b["binding_id"]: b for b in graph["role_bindings"]}
    if len(nodes) != len(graph["nodes"]): return fail("DuplicateNode")
    if len(edges) != len(graph["edges"]): return fail("DuplicateEdge")
    if len(bindings_map) != len(graph["role_bindings"]): return fail("DuplicateBinding")
    if any(len(n["identities"]) > 64 for n in graph["nodes"]): return fail("InputGraphTooLarge")
    evidence_count = sum(len(x["source_evidence"]) for x in graph["role_bindings"])
    evidence_count += sum(len(x["source_evidence"]) for x in graph["nodes"])
    evidence_count += sum(len(x["source_evidence"]) for x in graph["edges"])
    if evidence_count > 500_000: return fail("TooManyEvidenceReferences")
    for edge in graph["edges"]:
        if edge["dependent_node_id"] not in nodes or edge["dependency_node_id"] not in nodes:
            return fail("DanglingEdge")

    coverage = {}
    for item in graph["coverage"]:
        key = (item["binding_id"], item["dimension"])
        if key in coverage: return fail("DuplicateCoverage")
        coverage[key] = item["disposition"]
    if len(coverage) != len(bindings_map) * len(DIMS): return fail("MissingRoleCoverage")
    for binding in graph["role_bindings"]:
        if not binding["root_node_ids"]: return fail("DanglingRoot")
        if any(root not in nodes for root in binding["root_node_ids"]): return fail("DanglingRoot")

    active_nodes = {key: value for key, value in nodes.items() if active(value, h)}
    active_edges = [e for e in graph["edges"] if active(e, h)]
    # Independent Kahn cycle check over current, policy-declared dependency edges.
    outgoing = {node_id: [] for node_id in active_nodes}
    indegree = {node_id: 0 for node_id in active_nodes}
    for edge in active_edges:
        if (rules[edge["relation"]] == "follow_as_dependency"
                and edge["currentness"] == "current"
                and active_nodes[edge["dependent_node_id"]]["currentness"] == "current"
                and active_nodes[edge["dependency_node_id"]]["currentness"] == "current"):
            a, b = edge["dependent_node_id"], edge["dependency_node_id"]
            outgoing[a].append(b)
            indegree[b] += 1
    ready = [node_id for node_id, degree in indegree.items() if degree == 0]
    visited = 0
    while ready:
        node_id = ready.pop()
        visited += 1
        for target in outgoing[node_id]:
            indegree[target] -= 1
            if indegree[target] == 0: ready.append(target)
    if visited != len(active_nodes): return fail("DependencyCycle")

    adjacency = defaultdict(list)
    for edge in active_edges: adjacency[edge["dependent_node_id"]].append(edge)
    for rows in adjacency.values(): rows.sort(key=lambda row: row["edge_id"])

    result_bindings = []
    selected_nodes, selected_edges = set(), set()
    for binding in sorted(graph["role_bindings"], key=lambda row: row["binding_id"]):
        issues, uncertain = [], set()
        reached, path_edges, corr, indep = set(), set(), set(), set()
        related, blocked_nodes, blocked_edges = set(), set(), set()
        witnesses = []
        unsupported = budget = False
        binding_active = active(binding, h) and binding["currentness"] == "current"
        if h["time_quality"] != "exact":
            issues.append("UnknownTimeQuality")
            uncertain.update(DIMS)
        if not binding_active:
            issues.append("BindingNotCurrent")
            uncertain.update(DIMS)

        if binding_active:
            for root in sorted(set(binding["root_node_ids"])):
                root_node = active_nodes.get(root)
                if root_node is None:
                    issues.append("RootOutsideSnapshot")
                    blocked_nodes.add(root)
                    uncertain.update(DIMS)
                    continue
                if root_node["currentness"] != "current":
                    issues.append("RootNotCurrent")
                    blocked_nodes.add(root)
                    uncertain.update(DIMS)
                    continue
                if not root_node["identities"]: uncertain.update(DIMS)
                stack = [{"root": root, "nodes": [root], "edges": []}]
                stop = False
                while stack:
                    path = stack.pop()
                    if len(witnesses) >= h["max_witnesses_per_binding"]:
                        issues.append("WitnessBudgetExceeded")
                        budget = True
                        uncertain.update(DIMS)
                        stop = True
                        break
                    terminal = path["nodes"][-1]
                    if terminal not in reached and len(reached) >= h["max_nodes_per_binding"]:
                        issues.append("NodeBudgetExceeded")
                        budget = True
                        uncertain.update(DIMS)
                        stop = True
                        break
                    witnesses.append({
                        "root_node_id": path["root"],
                        "terminal_node_id": terminal,
                        "ordered_node_ids": path["nodes"],
                        "ordered_edge_ids": path["edges"],
                    })
                    reached.add(terminal)
                    path_edges.update(path["edges"])
                    if not nodes[terminal]["identities"]: uncertain.update(DIMS)
                    candidates = []
                    for edge in adjacency.get(terminal, []):
                        relation = rules[edge["relation"]]
                        target_id = edge["dependency_node_id"]
                        if relation in ("correlation_only", "independence_evidence"):
                            related_target = active_nodes.get(target_id)
                            if (edge["currentness"] == "current" and related_target is not None
                                    and related_target["currentness"] == "current"):
                                (corr if relation == "correlation_only" else indep).add(edge["edge_id"])
                                related.update((edge["dependent_node_id"], target_id))
                            else:
                                blocked_edges.add(edge["edge_id"])
                                blocked_nodes.add(target_id)
                                if edge["currentness"] != "current":
                                    issues.append("EdgeNotCurrent")
                                    uncertain.update(DIMS)
                                elif related_target is None:
                                    issues.append("NodeOutsideSnapshot")
                                    uncertain.update(DIMS)
                                else:
                                    issues.append("NodeNotCurrent")
                                    uncertain.update(identity["dimension"] for identity in related_target["identities"])
                            continue
                        if relation in ("unknown", "unsupported"):
                            issues.append("UnknownRelation" if relation == "unknown" else "UnsupportedRelation")
                            blocked_edges.add(edge["edge_id"])
                            blocked_nodes.add(target_id)
                            uncertain.update(DIMS)
                            unsupported |= relation == "unsupported"
                            continue
                        if edge["currentness"] != "current":
                            issues.append("EdgeNotCurrent")
                            blocked_edges.add(edge["edge_id"])
                            blocked_nodes.add(target_id)
                            target = nodes.get(target_id)
                            uncertain.update(i["dimension"] for i in target["identities"]) if target else uncertain.update(DIMS)
                            continue
                        target = active_nodes.get(target_id)
                        if target is None:
                            issues.append("NodeOutsideSnapshot")
                            blocked_edges.add(edge["edge_id"])
                            blocked_nodes.add(target_id)
                            uncertain.update(DIMS)
                            continue
                        if target["currentness"] != "current":
                            issues.append("NodeNotCurrent")
                            blocked_edges.add(edge["edge_id"])
                            blocked_nodes.add(target_id)
                            uncertain.update(i["dimension"] for i in target["identities"])
                            continue
                        if target_id in path["nodes"]: return fail("DependencyCycle")
                        if len(path["edges"]) >= h["max_depth"]:
                            issues.append("DepthBudgetExceeded")
                            budget = True
                            uncertain.update(DIMS)
                            continue
                        if edge["edge_id"] not in path_edges and len(path_edges) + len(candidates) >= h["max_edges_per_binding"]:
                            issues.append("EdgeBudgetExceeded")
                            budget = True
                            uncertain.update(DIMS)
                            continue
                        candidates.append({
                            "root": path["root"],
                            "nodes": path["nodes"] + [target_id],
                            "edges": path["edges"] + [edge["edge_id"]],
                        })
                    for candidate in reversed(candidates): stack.append(candidate)
                    if budget:
                        stop = True
                        break
                if stop: break

        inventories = []
        for dimension in DIMS:
            identities = defaultdict(set)
            for node_id in reached:
                for identity in nodes[node_id]["identities"]:
                    if identity["dimension"] == dimension:
                        identities[identity["identity_sha256"]].add(node_id)
            hashes = sorted(identities)
            completeness = coverage[(binding["binding_id"], dimension)]["kind"]
            if dimension in uncertain:
                completeness = "partial_known_with_unknown_remainder" if hashes else "unknown"
            if completeness == "complete" and not hashes: return fail("InvalidCoverage")
            if completeness == "partial_known_with_unknown_remainder" and not hashes: return fail("InvalidCoverage")
            if completeness == "unknown" and hashes: return fail("InvalidCoverage")
            if completeness == "not_applicable" and hashes: return fail("NotApplicableHasIdentity")
            inventories.append({"dimension": dimension, "identity_sha256s": hashes, "completeness": completeness})
        if any(x["completeness"] in ("partial_known_with_unknown_remainder", "unknown") for x in inventories):
            issues.append("IncompleteDeclaredCoverage")

        disposition = ("unsupported" if unsupported else
                       "budget_exceeded" if budget else
                       "incomplete" if issues else "complete")
        selected_nodes.update(reached | related | blocked_nodes)
        selected_edges.update(path_edges | corr | indep | blocked_edges)
        result_bindings.append({
            "binding_id": binding["binding_id"], "disposition": disposition,
            "closure_node_ids": sorted(reached), "closure_edge_ids": sorted(path_edges),
            "correlation_edge_ids": sorted(corr), "independence_evidence_edge_ids": sorted(indep),
            "blocked_node_ids": sorted(blocked_nodes), "blocked_edge_ids": sorted(blocked_edges),
            "witnesses": witnesses, "inventories": inventories,
        })

    orphaned = sorted(set(active_nodes) - selected_nodes)
    if orphaned and all(row["disposition"] == "complete" for row in result_bindings):
        return fail("OrphanNode")
    statuses = [row["disposition"] for row in result_bindings]
    overall = ("unsupported" if "unsupported" in statuses else
               "budget_exceeded" if "budget_exceeded" in statuses else
               "incomplete" if "incomplete" in statuses or orphaned else "complete")
    return {
        "error": None, "disposition": overall, "bindings": result_bindings,
        "selected_node_ids": sorted(selected_nodes), "selected_edge_ids": sorted(selected_edges),
    }


def main():
    fixture = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
    seen = set()
    counts = {}
    for case in fixture["cases"]:
        cid = case["case_id"]
        if cid in seen: raise SystemExit(f"FAIL duplicate case: {cid}")
        seen.add(cid)
        actual, expected = project(case["input"]), case["expected"]
        if actual != expected:
            raise SystemExit(f"FAIL {cid}\nactual={json.dumps(actual, sort_keys=True)}\nexpected={json.dumps(expected, sort_keys=True)}")
        key = actual["error"] or actual["disposition"]
        counts[key] = counts.get(key, 0) + 1
    print(f"PASS independent dependency-projection oracle: {len(seen)} cases {counts}")


if __name__ == "__main__":
    main()
