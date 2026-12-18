"""Independent Python oracle for monotone assurance fault logic."""
from __future__ import annotations
from dataclasses import dataclass
from enum import Enum
from itertools import combinations, product
import re

DIGEST = re.compile(r"^sha256:[0-9a-f]{64}$")
MAX_NODES, MAX_EDGES, MAX_ARITY, MAX_ATOMS = 20_000, 80_000, 128, 128
MAX_CUTSETS, MAX_BUDGET = 50_000, 1_000_000

class Gate(str, Enum):
    ATOM = "ATOM"
    ALL_OF = "ALL_OF"
    ANY_OF = "ANY_OF"
    AT_LEAST = "AT_LEAST"

class Currentness(str, Enum):
    CURRENT = "CURRENT"
    STALE = "STALE"
    REVOKED = "REVOKED"
    UNKNOWN = "UNKNOWN"

class Disposition(str, Enum):
    COMPLETE = "COMPLETE"
    INCOMPLETE = "INCOMPLETE"
    BUDGET_EXCEEDED = "BUDGET_EXCEEDED"

class ModelError(ValueError):
    pass

@dataclass(frozen=True, order=True)
class FaultKey:
    dimension: int
    digest: str

@dataclass(frozen=True)
class Node:
    node_id: str
    gate: Gate
    children: tuple[str, ...] = ()
    key: FaultKey | None = None
    required: int = 0
    currentness: Currentness = Currentness.CURRENT
    inventory_complete: bool = True

@dataclass(frozen=True)
class Model:
    model_id: str
    dimension_schema: str
    policy: str
    attack_model: str
    nodes: tuple[Node, ...]
    roots: tuple[str, ...]

@dataclass(frozen=True)
class Bindings:
    dimension_schema: str
    policy: str
    attack_model: str
    max_candidate_extensions: int

@dataclass(frozen=True)
class Report:
    disposition: Disposition
    minimal_cut_sets: tuple[frozenset[FaultKey], ...]
    minimum_cut_cardinality: int | None
    candidate_extensions: int

class _Budget:
    def __init__(self, max_items):
        if not isinstance(max_items, int) or isinstance(max_items, bool) or max_items < 1:
            raise ModelError("ZERO_BUDGET")
        if max_items > MAX_BUDGET:
            raise ModelError("BUDGET_TOO_LARGE")
        self.max, self.used = max_items, 0
    def tick(self):
        self.used += 1
        if self.used > self.max:
            raise ModelError("BUDGET_EXCEEDED")

def _id(value):
    return isinstance(value, str) and bool(value.strip()) and len(value.encode()) <= 512 and not any(ord(c) < 32 or ord(c) == 127 for c in value)

def _children(node):
    return () if node.gate is Gate.ATOM else node.children

def _validate(model):
    if not _id(model.model_id):
        raise ModelError("INVALID_MODEL_ID")
    if not all(isinstance(x, str) and DIGEST.fullmatch(x) for x in (model.dimension_schema, model.policy, model.attack_model)):
        raise ModelError("INVALID_BINDING_DIGEST")
    if not model.roots or len(model.roots) > 128 or any(not _id(x) for x in model.roots):
        raise ModelError("INVALID_ROOTS")
    if len(set(model.roots)) != len(model.roots):
        raise ModelError("DUPLICATE_ROOT")
    if len(model.nodes) > MAX_NODES:
        raise ModelError("NODE_LIMIT")
    nodes, edges, atoms, incomplete = {}, 0, set(), False
    for n in model.nodes:
        if not _id(n.node_id) or n.node_id in nodes:
            raise ModelError("INVALID_OR_DUPLICATE_NODE_ID")
        if not n.inventory_complete:
            incomplete = True
        if n.gate is Gate.ATOM:
            if n.key is None or n.children or n.required != 0:
                raise ModelError("INVALID_ATOM_SHAPE")
            if n.key.dimension < 0 or not DIGEST.fullmatch(n.key.digest):
                raise ModelError("INVALID_FAULT_KEY")
            if n.currentness is Currentness.STALE:
                raise ModelError("STALE_EVIDENCE")
            if n.currentness is Currentness.REVOKED:
                raise ModelError("REVOKED_EVIDENCE")
            if n.currentness is Currentness.UNKNOWN:
                incomplete = True
            atoms.add(n.key)
        else:
            if n.key is not None or n.currentness is not Currentness.CURRENT or not n.children:
                raise ModelError("INVALID_GATE_SHAPE_OR_STALE_GATE")
            if len(n.children) > MAX_ARITY:
                raise ModelError("GATE_ARITY_LIMIT")
            if any(not _id(c) for c in n.children):
                raise ModelError("INVALID_CHILD_ID")
            if len(set(n.children)) != len(n.children):
                raise ModelError("DUPLICATE_CHILD")
            if n.gate in (Gate.ALL_OF, Gate.ANY_OF) and n.required != 0:
                raise ModelError("INVALID_NON_THRESHOLD_GATE")
            if n.gate is Gate.AT_LEAST and not 1 <= n.required <= len(n.children):
                raise ModelError("INVALID_THRESHOLD")
            edges += len(n.children)
            if edges > MAX_EDGES:
                raise ModelError("EDGE_LIMIT")
        nodes[n.node_id] = n
    if len(atoms) > MAX_ATOMS:
        raise ModelError("ATOM_LIMIT")
    for root in model.roots:
        if root not in nodes:
            raise ModelError("DANGLING_ROOT")
    for n in nodes.values():
        if any(c not in nodes for c in _children(n)):
            raise ModelError("DANGLING_CHILD")

    # Iterative topological order and cycle detection.
    colour, order = {}, []
    for start in sorted(nodes):
        if colour.get(start) == 2:
            continue
        colour[start] = 1
        stack = [(start, 0)]
        while stack:
            cur, idx = stack[-1]
            kids = _children(nodes[cur])
            if idx < len(kids):
                child = kids[idx]
                stack[-1] = (cur, idx + 1)
                state = colour.get(child, 0)
                if state == 1:
                    raise ModelError("CYCLE")
                if state == 0:
                    colour[child] = 1
                    stack.append((child, 0))
            else:
                stack.pop()
                colour[cur] = 2
                order.append(cur)
    reachable, pending = set(), list(model.roots)
    while pending:
        cur = pending.pop()
        if cur in reachable:
            continue
        reachable.add(cur)
        pending.extend(_children(nodes[cur]))
    if reachable != set(nodes):
        raise ModelError("ORPHAN_NODE")
    return nodes, tuple(order), incomplete

def _normalise(cuts, budget):
    ordered = sorted(set(cuts), key=lambda x: (len(x), tuple(sorted(x))))
    out = []
    for c in ordered:
        budget.tick()
        if any(old <= c for old in out):
            continue
        out.append(c)
        if len(out) > MAX_CUTSETS:
            raise ModelError("BUDGET_EXCEEDED")
    return tuple(out)

def _union(groups, budget):
    candidates = []
    for group in groups:
        for cut in group:
            budget.tick()
            candidates.append(cut)
    return _normalise(candidates, budget)

def _product(groups, budget):
    partial = (frozenset(),)
    for group in groups:
        expanded = []
        for left, right in product(partial, group):
            budget.tick()
            expanded.append(left | right)
        partial = _normalise(expanded, budget)
    return partial

def _combinations(n, k):
    # Lazy lexicographic generation; no n-choose-k list is allocated.
    if not 1 <= k <= n:
        return
    indices = list(range(k))
    while True:
        yield tuple(indices)
        pos = k - 1
        while pos >= 0 and indices[pos] == n - k + pos:
            pos -= 1
        if pos < 0:
            return
        indices[pos] += 1
        for j in range(pos + 1, k):
            indices[j] = indices[j - 1] + 1

def evaluate(model, bindings):
    if (model.dimension_schema, model.policy, model.attack_model) != (bindings.dimension_schema, bindings.policy, bindings.attack_model):
        raise ModelError("BINDING_MISMATCH")
    nodes, order, incomplete = _validate(model)
    if incomplete:
        return Report(Disposition.INCOMPLETE, (), None, 0)
    budget = _Budget(bindings.max_candidate_extensions)
    results = {}
    try:
        for node_id in order:
            n = nodes[node_id]
            if n.gate is Gate.ATOM:
                results[node_id] = (frozenset({n.key}),)
            elif n.gate is Gate.ALL_OF:
                results[node_id] = _union(tuple(results[c] for c in n.children), budget)
            elif n.gate is Gate.ANY_OF:
                results[node_id] = _product(tuple(results[c] for c in n.children), budget)
            else:
                needed = len(n.children) - n.required + 1
                groups = tuple(results[c] for c in n.children)
                candidates = []
                for selected in _combinations(len(groups), needed):
                    budget.tick()
                    candidates.extend(_product(tuple(groups[i] for i in selected), budget))
                results[node_id] = _normalise(candidates, budget)
        cuts = _union(tuple(results[r] for r in model.roots), budget)
    except ModelError as e:
        if str(e) == "BUDGET_EXCEEDED":
            return Report(Disposition.BUDGET_EXCEEDED, (), None, budget.used)
        raise
    minimum = min((len(c) for c in cuts), default=None)
    return Report(Disposition.COMPLETE, cuts, minimum, budget.used)

def fails(model, failed):
    """Separate Boolean semantics used by the exhaustive small-model oracle."""
    nodes = {n.node_id: n for n in model.nodes}
    order, seen = [], set()
    def visit(root):
        stack = [(root, False)]
        while stack:
            node_id, exiting = stack.pop()
            if exiting:
                order.append(node_id)
                continue
            if node_id in seen:
                continue
            seen.add(node_id)
            stack.append((node_id, True))
            stack.extend((c, False) for c in reversed(_children(nodes[node_id])))
    for root in model.roots:
        visit(root)
    healthy = {}
    for node_id in order:
        n = nodes[node_id]
        if n.gate is Gate.ATOM:
            healthy[node_id] = n.key not in failed
        else:
            values = [healthy[c] for c in n.children]
            healthy[node_id] = (
                all(values) if n.gate is Gate.ALL_OF else
                any(values) if n.gate is Gate.ANY_OF else
                sum(values) >= n.required
            )
    return not all(healthy[r] for r in model.roots)

def brute_force(model):
    atoms = sorted({n.key for n in model.nodes if n.gate is Gate.ATOM})
    failures = []
    for count in range(len(atoms) + 1):
        for chosen in combinations(atoms, count):
            s = frozenset(chosen)
            if fails(model, s):
                failures.append(s)
    minimal = [x for x in failures if not any(y < x for y in failures)]
    return tuple(sorted(set(minimal), key=lambda x: (len(x), tuple(sorted(x)))))
