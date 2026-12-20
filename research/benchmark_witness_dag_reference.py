#!/usr/bin/env python3
"""Independent benchmark model for the compressed Root/Extend/Choice DAG."""
from __future__ import annotations

import json
from collections import defaultdict


def layered_graph(layers: int):
    nodes = ["root"]
    edges = []
    parent = "root"
    for index in range(layers):
        left, right, merge = f"l{index}", f"r{index}", f"m{index}"
        nodes.extend((left, right, merge))
        edges.extend((
            (f"a{index}", "1", parent, left),
            (f"b{index}", "1", parent, right),
            (f"c{index}", "1", left, merge),
            (f"d{index}", "1", right, merge),
        ))
        parent = merge
    return nodes, edges, parent


def build_circuit(nodes, edges):
    outgoing = defaultdict(list)
    for edge in edges:
        outgoing[edge[2]].append(edge)
    for children in outgoing.values():
        children.sort(key=lambda item: item[0])

    expressions = []
    intern = {}
    terminal = {}
    incoming = defaultdict(list)

    def add(expression):
        if expression in intern:
            return intern[expression]
        expression_id = len(expressions)
        expressions.append(expression)
        intern[expression] = expression_id
        return expression_id

    for node in nodes:
        if node == "root":
            expression_id = add(("root", "binding-1", node, "snapshot", "policy", 100, 100))
        else:
            candidates = sorted(set(incoming.pop(node, [])))
            if not candidates:
                continue
            expression_id = candidates[0] if len(candidates) == 1 else add(("choice", tuple(candidates)))
        terminal[node] = expression_id
        for edge_id, version, _dependent, target in outgoing.get(node, []):
            extended = add(("extend", expression_id, edge_id, version, target))
            incoming[target].append(extended)

    return expressions, terminal


def represented_count(expressions, expression_id, memo=None):
    if memo is None:
        memo = {}
    if expression_id in memo:
        return memo[expression_id]
    expression = expressions[expression_id]
    if expression[0] == "root":
        count = 1
    elif expression[0] == "extend":
        count = represented_count(expressions, expression[1], memo)
    else:
        count = sum(represented_count(expressions, child, memo) for child in expression[1])
    memo[expression_id] = count
    return count


def expand(expressions, expression_id, limit):
    output = []

    def visit(current):
        if len(output) >= limit:
            return True
        node = expressions[current]
        if node[0] == "root":
            output.append({
                "root": node[2],
                "nodes": [node[2]],
                "edges": [],
                "versions": [],
            })
            return False
        if node[0] == "extend":
            start = len(output)
            truncated = visit(node[1])
            for path in output[start:]:
                path["edges"].append(node[2])
                path["versions"].append(node[3])
                path["nodes"].append(node[4])
            return truncated
        for index, child in enumerate(node[1]):
            if len(output) >= limit:
                return True
            truncated = visit(child)
            if truncated:
                return True
            if len(output) >= limit and index + 1 < len(node[1]):
                return True
        return False

    truncated = visit(expression_id)
    return output, truncated


def exhaustive_paths(nodes, edges, root):
    adjacency = defaultdict(list)
    for edge in edges:
        adjacency[edge[2]].append(edge)
    for children in adjacency.values():
        children.sort(key=lambda item: item[0])
    output = []

    def walk(node, path_nodes, path_edges):
        children = adjacency.get(node, [])
        if not children:
            output.append((tuple(path_nodes), tuple(path_edges)))
            return
        for edge_id, _version, _source, target in children:
            walk(target, path_nodes + [target], path_edges + [edge_id])

    walk(root, [root], [])
    return sorted(output)


def main():
    exhaustive_path_count = 0
    for layers in range(1, 7):
        nodes, edges, sink = layered_graph(layers)
        expressions, terminals = build_circuit(nodes, edges)
        count = represented_count(expressions, terminals[sink])
        actual, truncated = expand(expressions, terminals[sink], 1 << layers)
        actual_set = sorted((tuple(path["nodes"]), tuple(path["edges"])) for path in actual)
        expected_set = exhaustive_paths(nodes, edges, "root")
        assert not truncated
        assert count == 1 << layers
        assert actual_set == expected_set
        exhaustive_path_count += count

    nodes, edges, sink = layered_graph(40)
    expressions, terminals = build_circuit(nodes, edges)
    count_40 = represented_count(expressions, terminals[sink])
    bounded, truncated = expand(expressions, terminals[sink], 3)
    assert count_40 == 1 << 40
    assert len(bounded) == 3 and truncated

    nodes_130, edges_130, sink_130 = layered_graph(130)
    expressions_130, terminals_130 = build_circuit(nodes_130, edges_130)
    count_130 = represented_count(expressions_130, terminals_130[sink_130])
    max_u128 = (1 << 128) - 1
    assert count_130 > max_u128

    result = {
        "small_layer_exact_agreement": "pass",
        "small_layers": 6,
        "small_explicit_path_total": exhaustive_path_count,
        "large_layers": 40,
        "large_nodes": len(nodes),
        "large_edges": len(edges),
        "large_expression_nodes": len(expressions),
        "large_expression_to_graph_ratio": round(len(expressions) / (len(nodes) + len(edges)), 6),
        "represented_path_count": str(count_40),
        "bounded_witnesses_returned": len(bounded),
        "bounded_expansion_truncated": truncated,
        "overflow_panel_layers": 130,
        "overflow_detected_against_u128_max": count_130 > max_u128,
        "claim_ceiling": "independent algorithm model; not Rust execution or a hosted performance benchmark",
    }
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
