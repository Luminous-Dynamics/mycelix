#!/usr/bin/env python3
"""Independent reference for conservative ASSURE dependency invalidation.

Generates deterministic previous/next DAG pairs. The planner uses the union
of both snapshots to identify potentially affected terminal path families and
upstream claim roots. A separate explicit path enumerator computes the exact
affected terminals on either snapshot. The planner may over-invalidate, but it
must never miss a terminal/claim that the exact old/new path sets identify.

This is a standard-library algorithmic model, not execution of the Rust crate,
a cache implementation, or a performance benchmark.
"""

from __future__ import annotations

from collections import defaultdict, deque
import json
import random
from typing import Iterable

CASE_COUNT = 10_000
SEED = 0xA55A_2026_1218

Edge = tuple[str, str, str]  # edge_id, dependent, dependency


def adjacency(edges: Iterable[Edge]) -> dict[str, set[str]]:
    result: dict[str, set[str]] = defaultdict(set)
    for edge_id, dependent, dependency in edges:
        result[dependent].add(dependency)
    return result


def reverse_adjacency(edges: Iterable[Edge]) -> dict[str, set[str]]:
    result: dict[str, set[str]] = defaultdict(set)
    for edge_id, dependent, dependency in edges:
        result[dependency].add(dependent)
    return result


def reachable(start: str, graph: dict[str, set[str]]) -> set[str]:
    reached: set[str] = set()
    pending = deque([start])
    while pending:
        current = pending.popleft()
        if current in reached:
            continue
        reached.add(current)
        pending.extend(sorted(graph.get(current, ())))
    return reached


def explicit_paths(root: str, graph: dict[str, set[str]]) -> dict[str, list[tuple[str, ...]]]:
    output: dict[str, list[tuple[str, ...]]] = defaultdict(list)

    def walk(current: str, path: tuple[str, ...]) -> None:
        output[current].append(path)
        for dependency in sorted(graph.get(current, ())):
            walk(dependency, path + (dependency,))

    walk(root, (root,))
    return output


def explicit_edge_paths(root: str, edges: list[Edge]) -> dict[str, list[tuple[tuple[str, ...], tuple[str, ...]]]]:
    outgoing: dict[str, list[tuple[str, str]]] = defaultdict(list)
    for edge_id, dependent, dependency in edges:
        outgoing[dependent].append((edge_id, dependency))
    for values in outgoing.values():
        values.sort()

    output: dict[str, list[tuple[tuple[str, ...], tuple[str, ...]]]] = defaultdict(list)

    def walk(current: str, nodes: tuple[str, ...], edge_ids: tuple[str, ...]) -> None:
        output[current].append((nodes, edge_ids))
        for edge_id, dependency in outgoing.get(current, ()):
            walk(dependency, nodes + (dependency,), edge_ids + (edge_id,))

    walk(root, (root,), ())
    return output


def make_plan(
    root: str,
    previous_edges: list[Edge],
    next_edges: list[Edge],
    changed_nodes: set[str],
    changed_edge_ids: set[str],
) -> tuple[set[str], bool]:
    union_edges = previous_edges + next_edges
    forward = adjacency(union_edges)
    reverse = reverse_adjacency(union_edges)
    root_reachable = reachable(root, forward)

    previous_terminals = set(explicit_edge_paths(root, previous_edges))
    next_terminals = set(explicit_edge_paths(root, next_edges))
    terminal_universe = previous_terminals | next_terminals
    planned_terminals: set[str] = set()

    for changed_node in changed_nodes:
        if changed_node in root_reachable:
            planned_terminals.update(reachable(changed_node, forward) & terminal_universe)

    changed_endpoint_seeds: set[str] = set()
    for edge_id in changed_edge_ids:
        for candidate in union_edges:
            if candidate[0] == edge_id:
                dependent = candidate[1]
                if dependent in root_reachable:
                    planned_terminals.update(
                        reachable(candidate[2], forward) & terminal_universe
                    )
                    # The changed edge can affect a root claim only when
                    # that root can reach the edge's dependent endpoint.
                    # Its dependency endpoint alone is not a path predicate.
                    changed_endpoint_seeds.add(dependent)

    # A role-root claim is impacted when the changed node or the changed
    # edge's dependent endpoint has the root in its reverse consumer cone.
    claim_seeds = set(changed_nodes) | changed_endpoint_seeds
    planned_claim_impacted = any(
        root in reachable(seed, reverse) for seed in claim_seeds
    )

    return planned_terminals, planned_claim_impacted


def exact_affected(
    root: str,
    previous_edges: list[Edge],
    next_edges: list[Edge],
    changed_nodes: set[str],
    changed_edge_ids: set[str],
) -> tuple[set[str], bool]:
    affected_terminals: set[str] = set()
    claim_impacted = False

    for edges in (previous_edges, next_edges):
        node_graph = adjacency(edges)
        edge_paths = explicit_edge_paths(root, edges)
        for terminal, paths in edge_paths.items():
            if any(
                any(node in changed_nodes for node in nodes)
                or any(edge_id in changed_edge_ids for edge_id in path_edges)
                for nodes, path_edges in paths
            ):
                affected_terminals.add(terminal)

        for changed_node in changed_nodes:
            if changed_node in reachable(root, node_graph):
                claim_impacted = True

        for edge_id, dependent, dependency in edges:
            if edge_id in changed_edge_ids and dependent in reachable(root, node_graph):
                claim_impacted = True

    return affected_terminals, claim_impacted


def generate_dag(rng: random.Random, case_index: int) -> tuple[list[str], list[Edge]]:
    node_count = 3 + rng.randrange(6)
    nodes = [f"n{index:02d}" for index in range(node_count)]
    edges: list[Edge] = []
    for source in range(node_count):
        for target in range(source + 1, node_count):
            if rng.randrange(100) < 31:
                edges.append((f"c{case_index:05}-e{source:02}-{target:02}", nodes[source], nodes[target]))
    return nodes, edges


def mutate_one_edge(rng: random.Random, nodes: list[str], edges: list[Edge], case_index: int) -> tuple[list[Edge], set[str]]:
    updated = list(edges)
    if not updated:
        edge_id = f"insert-{case_index:05}"
        updated.append((edge_id, nodes[0], nodes[-1]))
        return updated, {edge_id}

    choice = rng.randrange(3)
    index = rng.randrange(len(updated))
    edge_id, dependent, dependency = updated[index]
    if choice == 0:
        updated.pop(index)
    elif choice == 1:
        source_index = nodes.index(dependent)
        alternatives = nodes[source_index + 1:]
        target = rng.choice(alternatives)
        updated[index] = (edge_id, dependent, target)
    else:
        updated[index] = (edge_id, dependent, dependency)
        # Edge version changes while the endpoint identity remains stable.
        # Version is intentionally not part of the endpoint tuple in this
        # algorithmic impact model; the edge ID still marks the changed edge.
    return updated, {edge_id}


def verify() -> dict[str, int | str]:
    rng = random.Random(SEED)
    terminal_cases = 0
    exact_terminal_impacts = 0
    planned_terminal_impacts = 0
    false_positive_terminals = 0
    exact_claim_cases = 0
    planned_claim_cases = 0
    false_positive_claims = 0
    edge_update_cases = 0
    node_update_cases = 0

    for case_index in range(CASE_COUNT):
        nodes, previous_edges = generate_dag(rng, case_index)
        next_edges = list(previous_edges)
        changed_nodes: set[str] = set()
        changed_edge_ids: set[str] = set()

        if rng.randrange(2) == 0:
            changed_nodes = {rng.choice(nodes)}
            node_update_cases += 1
        else:
            next_edges, changed_edge_ids = mutate_one_edge(rng, nodes, previous_edges, case_index)
            edge_update_cases += 1

        planned, planned_claim = make_plan(
            nodes[0], previous_edges, next_edges, changed_nodes, changed_edge_ids
        )
        exact, exact_claim = exact_affected(
            nodes[0], previous_edges, next_edges, changed_nodes, changed_edge_ids
        )

        missing = exact - planned
        if missing:
            raise AssertionError(
                f"case {case_index}: false-negative terminal invalidation: {sorted(missing)}"
            )
        if exact_claim and not planned_claim:
            raise AssertionError(f"case {case_index}: missed impacted role-root claim")

        terminal_cases += len(set(explicit_edge_paths(nodes[0], previous_edges)) |
                              set(explicit_edge_paths(nodes[0], next_edges)))
        exact_terminal_impacts += len(exact)
        planned_terminal_impacts += len(planned)
        false_positive_terminals += len(planned - exact)
        exact_claim_cases += int(exact_claim)
        planned_claim_cases += int(planned_claim)
        false_positive_claims += int(planned_claim and not exact_claim)

        # Input-order invariance: reverse the source edge arrays and require
        # the plan to be identical.
        permuted_planned, permuted_claim = make_plan(
            nodes[0], list(reversed(previous_edges)), list(reversed(next_edges)),
            changed_nodes, changed_edge_ids
        )
        if planned != permuted_planned or planned_claim != permuted_claim:
            raise AssertionError(f"case {case_index}: plan depends on input order")

    return {
        "status": "PASS",
        "seed_hex": f"0x{SEED:016x}",
        "dag_pairs": CASE_COUNT,
        "node_update_cases": node_update_cases,
        "edge_update_cases": edge_update_cases,
        "terminal_universes": terminal_cases,
        "exact_affected_terminal_instances": exact_terminal_impacts,
        "planned_affected_terminal_instances": planned_terminal_impacts,
        "false_positive_terminal_instances": false_positive_terminals,
        "exact_claim_impacted_cases": exact_claim_cases,
        "planned_claim_impacted_cases": planned_claim_cases,
        "false_positive_claim_cases": false_positive_claims,
        "false_negative_terminal_instances": 0,
        "false_negative_claim_cases": 0,
        "input_order_invariance_cases": CASE_COUNT,
    }


if __name__ == "__main__":
    print(json.dumps(verify(), sort_keys=True))
