#!/usr/bin/env python3
"""Independent 10,000-DAG oracle for ASSURE witness-circuit path semantics.

This standard-library verifier compares a compact Root/Extend/Choice expression
model with explicit DFS on the same frozen deterministic DAG corpus. It is
independent of the Rust implementation and is a semantic model check, not a
Rust compile/test or a production benchmark.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass
import json
from typing import DefaultDict, Iterable

CASE_COUNT = 10_000
SEED = 0x9E3779B97F4A7C15
MAX_EXPANSION = 128


@dataclass(frozen=True, order=True)
class Edge:
    edge_id: str
    edge_version: str
    dependent: str
    dependency: str


@dataclass(frozen=True)
class Path:
    nodes: tuple[str, ...]
    edges: tuple[str, ...]
    versions: tuple[str, ...]


class XorShift64:
    """Small fixed PRNG so the corpus is independent of Python RNG versions."""

    def __init__(self, seed: int) -> None:
        if seed == 0:
            raise ValueError("xorshift seed must be non-zero")
        self.state = seed & ((1 << 64) - 1)

    def next(self) -> int:
        value = self.state
        value ^= (value << 13) & ((1 << 64) - 1)
        value ^= value >> 7
        value ^= (value << 17) & ((1 << 64) - 1)
        self.state = value & ((1 << 64) - 1)
        return self.state


class Circuit:
    def __init__(self, nodes: list[str], edges: list[Edge], root: str) -> None:
        self.expressions: list[tuple] = []
        self.interned: dict[tuple, int] = {}
        self.terminals: dict[str, int] = {}
        outgoing: DefaultDict[str, list[Edge]] = defaultdict(list)
        incoming: DefaultDict[str, list[int]] = defaultdict(list)

        for edge in edges:
            outgoing[edge.dependent].append(edge)
        for edge_list in outgoing.values():
            edge_list.sort(key=lambda item: item.edge_id)

        def intern(expression: tuple) -> int:
            known = self.interned.get(expression)
            if known is not None:
                return known
            expression_id = len(self.expressions)
            self.expressions.append(expression)
            self.interned[expression] = expression_id
            return expression_id

        for node_id in nodes:
            if node_id == root:
                expression_id = intern(("root", root))
            elif node_id not in incoming:
                continue
            else:
                candidates = sorted(set(incoming.pop(node_id)))
                if len(candidates) == 1:
                    expression_id = candidates[0]
                elif len(candidates) > 1:
                    expression_id = intern(("choice", tuple(candidates)))
                else:
                    continue

            self.terminals[node_id] = expression_id
            for edge in outgoing.get(node_id, []):
                extended = intern((
                    "extend",
                    expression_id,
                    edge.edge_id,
                    edge.edge_version,
                    edge.dependency,
                ))
                incoming[edge.dependency].append(extended)

    def expand(self, terminal: str, limit: int = MAX_EXPANSION) -> tuple[list[Path], bool]:
        expression_id = self.terminals.get(terminal)
        if expression_id is None:
            return [], False
        if limit <= 0:
            raise ValueError("expansion limit must be positive")

        def visit(current: int) -> list[Path]:
            expression = self.expressions[current]
            kind = expression[0]
            if kind == "root":
                return [Path((expression[1],), (), ())]
            if kind == "extend":
                _, parent, edge_id, edge_version, target = expression
                return [
                    Path(
                        path.nodes + (target,),
                        path.edges + (edge_id,),
                        path.versions + (edge_version,),
                    )
                    for path in visit(parent)
                ]
            if kind == "choice":
                output: list[Path] = []
                for child in expression[1]:
                    output.extend(visit(child))
                return output
            raise AssertionError(f"unknown expression: {expression!r}")

        all_paths = visit(expression_id)
        return all_paths[:limit], len(all_paths) > limit

    def path_count(self, terminal: str) -> int | None:
        expression_id = self.terminals.get(terminal)
        if expression_id is None:
            return None
        memo: dict[int, int] = {}

        def count(current: int) -> int:
            if current in memo:
                return memo[current]
            expression = self.expressions[current]
            if expression[0] == "root":
                value = 1
            elif expression[0] == "extend":
                value = count(expression[1])
            elif expression[0] == "choice":
                value = sum(count(child) for child in expression[1])
            else:
                raise AssertionError(f"unknown expression: {expression!r}")
            memo[current] = value
            return value

        return count(expression_id)


def explicit_dfs(
    root: str,
    target: str,
    adjacency: dict[str, list[Edge]],
) -> set[Path]:
    output: set[Path] = set()

    def walk(
        current: str,
        node_path: list[str],
        edge_path: list[str],
        version_path: list[str],
    ) -> None:
        if current == target:
            output.add(Path(tuple(node_path), tuple(edge_path), tuple(version_path)))
            return

        for edge in adjacency.get(current, []):
            node_path.append(edge.dependency)
            edge_path.append(edge.edge_id)
            version_path.append(edge.edge_version)
            walk(edge.dependency, node_path, edge_path, version_path)
            node_path.pop()
            edge_path.pop()
            version_path.pop()

    walk(root, [root], [], [])
    return output


def generate_case(case_index: int, rng: XorShift64) -> tuple[list[str], list[Edge]]:
    node_count = 3 + (rng.next() % 6)
    nodes = [f"n{index:02d}" for index in range(node_count)]
    edges: list[Edge] = []
    for source in range(node_count):
        for target in range(source + 1, node_count):
            if rng.next() % 100 < 32:
                edges.append(Edge(
                    edge_id=f"c{case_index:05}-e{source:02}-{target:02}",
                    edge_version="1",
                    dependent=nodes[source],
                    dependency=nodes[target],
                ))
    return nodes, edges


def verify() -> dict[str, int | str]:
    rng = XorShift64(SEED)
    terminal_comparisons = 0
    explicit_paths_compared = 0
    max_paths_per_terminal = 0
    total_expression_nodes = 0
    total_edges = 0

    for case_index in range(CASE_COUNT):
        nodes, edges = generate_case(case_index, rng)
        root = nodes[0]
        adjacency: DefaultDict[str, list[Edge]] = defaultdict(list)
        for edge in edges:
            adjacency[edge.dependent].append(edge)
        for outgoing in adjacency.values():
            outgoing.sort(key=lambda item: item.edge_id)

        circuit = Circuit(nodes, edges, root)
        reversed_circuit = Circuit(nodes, list(reversed(edges)), root)
        if circuit.expressions != reversed_circuit.expressions:
            raise AssertionError(f"case {case_index}: expression order depends on input edge order")

        total_expression_nodes += len(circuit.expressions)
        total_edges += len(edges)

        for target in nodes:
            expected = explicit_dfs(root, target, adjacency)
            actual_paths, truncated = circuit.expand(target)
            actual = set(actual_paths)
            if expected != actual:
                raise AssertionError(
                    f"case {case_index}, target {target}: "
                    f"witness set mismatch; expected={expected!r}, actual={actual!r}"
                )
            if truncated:
                raise AssertionError(
                    f"case {case_index}, target {target}: unexpected truncation"
                )
            if circuit.path_count(target) != (len(expected) if expected else None):
                raise AssertionError(
                    f"case {case_index}, target {target}: path-count mismatch"
                )

            terminal_comparisons += 1
            explicit_paths_compared += len(expected)
            max_paths_per_terminal = max(max_paths_per_terminal, len(expected))

    return {
        "status": "PASS",
        "oracle": "independent explicit DFS vs compressed Root/Extend/Choice model",
        "seed_hex": f"0x{SEED:016x}",
        "dag_cases": CASE_COUNT,
        "terminal_comparisons": terminal_comparisons,
        "explicit_paths_compared": explicit_paths_compared,
        "max_paths_per_terminal": max_paths_per_terminal,
        "total_edges": total_edges,
        "total_expression_nodes": total_expression_nodes,
        "input_order_invariance_cases": CASE_COUNT,
    }


if __name__ == "__main__":
    print(json.dumps(verify(), sort_keys=True))
