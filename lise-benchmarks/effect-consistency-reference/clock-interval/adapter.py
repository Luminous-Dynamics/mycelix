"""Conservative clock-interval adapter for the pinned LISE history oracle."""
from __future__ import annotations

from copy import deepcopy
from itertools import permutations, product
from typing import Any, Callable, Iterable


class EvidenceError(ValueError):
    def __init__(self, reason: str, defer: bool = False):
        super().__init__(reason)
        self.reason = reason
        self.defer = defer


def _interval(event: dict[str, Any]) -> tuple[int, int]:
    centre = event.get("utc_time_ns")
    uncertainty = event.get("utc_uncertainty_ns")
    if isinstance(centre, bool) or not isinstance(centre, int):
        raise EvidenceError("INVALID_UTC_TIME")
    if isinstance(uncertainty, bool) or not isinstance(uncertainty, int) or uncertainty < 0:
        raise EvidenceError("INVALID_UTC_UNCERTAINTY")
    return centre - uncertainty, centre + uncertainty


def _possible_before(a: dict[str, Any], b: dict[str, Any]) -> bool:
    earliest_response = max(a["response_lower"], a["invoke_lower"] + 1)
    latest_invocation = min(b["invoke_upper"], b["response_upper"] - 1)
    return earliest_response <= a["response_upper"] and latest_invocation >= b["invoke_lower"] and earliest_response < latest_invocation


def _pair_relations(a: dict[str, Any], b: dict[str, Any], ancestors: dict[str, set[str]]) -> tuple[str, ...]:
    a_resp, b_inv = a["response_event_id"], b["invoke_event_id"]
    b_resp, a_inv = b["response_event_id"], a["invoke_event_id"]
    causal_ab = a_resp in ancestors[b_inv]
    causal_ba = b_resp in ancestors[a_inv]
    if causal_ab and causal_ba:
        raise EvidenceError("CALL_CAUSAL_PRECEDENCE_CYCLE")

    # Monotonic clocks are comparable only within the same host boot.
    if (a["host_id"], a["boot_id"]) == (b["host_id"], b["boot_id"]):
        if a["response_local_sequence"] < b["invoke_local_sequence"]:
            return ("A_BEFORE_B",)
        if b["response_local_sequence"] < a["invoke_local_sequence"]:
            return ("B_BEFORE_A",)
        return ("OVERLAP",)

    definite_ab = a["response_upper"] < b["invoke_lower"]
    definite_ba = b["response_upper"] < a["invoke_lower"]
    if definite_ab and definite_ba:
        raise EvidenceError("MUTUALLY_INCONSISTENT_INTERVALS")
    if causal_ab:
        if definite_ba or not _possible_before(a, b):
            raise EvidenceError("CAUSAL_EDGE_CONTRADICTS_INTERVALS")
        return ("A_BEFORE_B",)
    if causal_ba:
        if definite_ab or not _possible_before(b, a):
            raise EvidenceError("CAUSAL_EDGE_CONTRADICTS_INTERVALS")
        return ("B_BEFORE_A",)
    if definite_ab:
        return ("A_BEFORE_B",)
    if definite_ba:
        return ("B_BEFORE_A",)

    options = []
    if _possible_before(a, b):
        options.append("A_BEFORE_B")
    if _possible_before(b, a):
        options.append("B_BEFORE_A")
    if a["response_upper"] >= b["invoke_lower"] and b["response_upper"] >= a["invoke_lower"]:
        options.append("OVERLAP")
    if not options:
        raise EvidenceError("NO_FEASIBLE_CLOCK_RELATION", defer=True)
    return tuple(options)


def _acyclic(ids: tuple[str, ...], edges: set[tuple[str, str]]) -> bool:
    incoming = {item: 0 for item in ids}
    outgoing = {item: set() for item in ids}
    for left, right in edges:
        if right not in outgoing[left]:
            outgoing[left].add(right)
            incoming[right] += 1
    ready = [item for item in ids if incoming[item] == 0]
    visited = 0
    while ready:
        current = ready.pop()
        visited += 1
        for child in outgoing[current]:
            incoming[child] -= 1
            if incoming[child] == 0:
                ready.append(child)
    return visited == len(ids)


def evaluate(history: dict[str, Any], checker: Callable[[dict[str, Any]], Iterable[str]], max_scenarios: int = 4096) -> dict[str, Any]:
    """Evaluate every clock-compatible relation scenario using an independent checker.

    Pairwise interval relations are conservatively composed; this can over-defer
    when clock-offset correlations make a Cartesian combination globally impossible.
    """
    try:
        if not isinstance(history, dict) or history.get("schema") != "LISE-CROSS-HOST-CLOCK-INTERVAL-HISTORY-1":
            raise EvidenceError("HISTORY_SCHEMA_UNSUPPORTED")
        policy = history.get("clock_policy")
        if not isinstance(policy, dict) or policy.get("appraisal_status") != "VERIFIED":
            raise EvidenceError("CLOCK_CALIBRATION_UNVERIFIED", True)
        for key in ("profile_id", "calibration_evidence_ref"):
            if not isinstance(policy.get(key), str) or not policy[key]:
                raise EvidenceError("CLOCK_CALIBRATION_BINDING_MISSING", True)
        for key in ("profile_digest", "calibration_evidence_digest"):
            value = policy.get(key)
            if not isinstance(value, str) or len(value) != 71 or not value.startswith("sha256:"):
                raise EvidenceError("CLOCK_CALIBRATION_DIGEST_INVALID")
        if policy.get("source") not in {"PTP", "NTP", "HYBRID"}:
            raise EvidenceError("CLOCK_SOURCE_UNSUPPORTED", True)
        maximum = policy.get("max_event_uncertainty_ns")
        if isinstance(maximum, bool) or not isinstance(maximum, int) or maximum <= 0:
            raise EvidenceError("CLOCK_UNCERTAINTY_BOUND_INVALID")

        events = {}
        domains: dict[tuple[str, str], list[dict[str, Any]]] = {}
        for event in history.get("events", []):
            if not isinstance(event, dict):
                raise EvidenceError("EVENT_NOT_OBJECT")
            event_id = event.get("event_id")
            if not isinstance(event_id, str) or not event_id or event_id in events:
                raise EvidenceError("EVENT_ID_EMPTY_OR_DUPLICATE")
            for field in ("host_id", "boot_id", "clock_profile_digest"):
                if not isinstance(event.get(field), str) or not event[field]:
                    raise EvidenceError("EVENT_BINDING_MISSING")
            if event["clock_profile_digest"] != policy["profile_digest"]:
                raise EvidenceError("EVENT_CLOCK_PROFILE_MISMATCH", True)
            seq, mono = event.get("local_sequence"), event.get("monotonic_time_ns")
            if any(isinstance(x, bool) or not isinstance(x, int) or x < 0 for x in (seq, mono)):
                raise EvidenceError("LOCAL_CLOCK_VALUE_INVALID")
            lower, upper = _interval(event)
            if event["utc_uncertainty_ns"] > maximum:
                raise EvidenceError("CLOCK_UNCERTAINTY_EXCEEDS_PROFILE", True)
            e = dict(event, utc_lower=lower, utc_upper=upper)
            events[event_id] = e
            domains.setdefault((e["host_id"], e["boot_id"]), []).append(e)

        edges: dict[str, set[str]] = {key: set() for key in events}
        for members in domains.values():
            members.sort(key=lambda item: item["local_sequence"])
            sequences = [item["local_sequence"] for item in members]
            if len(sequences) != len(set(sequences)):
                raise EvidenceError("DUPLICATE_LOCAL_SEQUENCE")
            for earlier, later in zip(members, members[1:]):
                if earlier["monotonic_time_ns"] > later["monotonic_time_ns"]:
                    raise EvidenceError("LOCAL_MONOTONIC_REGRESSION")
                if earlier["utc_lower"] > later["utc_upper"]:
                    raise EvidenceError("UTC_INTERVAL_CONTRADICTS_LOCAL_ORDER")
                edges[earlier["event_id"]].add(later["event_id"])
        for event_id, event in events.items():
            parents = event.get("causal_parent_ids", [])
            if not isinstance(parents, list) or any(not isinstance(parent, str) for parent in parents) or len(parents) != len(set(parents)):
                raise EvidenceError("CAUSAL_PARENT_SET_INVALID")
            for parent in parents:
                if parent not in events:
                    raise EvidenceError("CAUSAL_PARENT_UNKNOWN", True)
                edges[parent].add(event_id)

        indegree = {key: 0 for key in events}
        for children in edges.values():
            for child in children:
                indegree[child] += 1
        ready = [key for key, value in indegree.items() if value == 0]
        topological = []
        while ready:
            current = ready.pop()
            topological.append(current)
            for child in edges[current]:
                indegree[child] -= 1
                if indegree[child] == 0:
                    ready.append(child)
        if len(topological) != len(events):
            raise EvidenceError("EVENT_CAUSAL_GRAPH_CYCLE")
        ancestors = {key: set() for key in events}
        for current in topological:
            for child in edges[current]:
                ancestors[child].add(current)
                ancestors[child].update(ancestors[current])

        calls = history.get("calls")
        checker_history = history.get("checker_history")
        if not isinstance(calls, list) or len(calls) < 2:
            raise EvidenceError("CALL_SET_INCOMPLETE", True)
        if len(calls) > 5:
            raise EvidenceError("CALL_BOUND_EXCEEDED", True)
        if not isinstance(checker_history, dict) or checker_history.get("schema") != "lise-effect-history-v1":
            raise EvidenceError("INDEPENDENT_CHECKER_HISTORY_MISSING", True)
        checker_calls = checker_history.get("concurrent_reservations")
        if not isinstance(checker_calls, list) or len(checker_calls) != len(calls):
            raise EvidenceError("CHECKER_CALL_COUNT_MISMATCH")
        mapped, seen_indexes, seen_ids = [], set(), set()
        for call in calls:
            if not isinstance(call, dict):
                raise EvidenceError("CALL_RECORD_INVALID")
            call_id, index = call.get("call_id"), call.get("checker_call_index")
            if not isinstance(call_id, str) or not call_id or call_id in seen_ids:
                raise EvidenceError("CALL_ID_INVALID")
            if isinstance(index, bool) or not isinstance(index, int) or index < 0 or index >= len(checker_calls) or index in seen_indexes:
                raise EvidenceError("CHECKER_INDEX_INVALID")
            seen_ids.add(call_id); seen_indexes.add(index)
            inv, resp = events.get(call.get("invoke_event_id")), events.get(call.get("response_event_id"))
            if inv is None or resp is None or inv["event_id"] == resp["event_id"]:
                raise EvidenceError("CALL_EVENT_REFERENCE_INVALID")
            if (inv["host_id"], inv["boot_id"]) != (resp["host_id"], resp["boot_id"]):
                raise EvidenceError("CALL_HOST_BOOT_MISMATCH", True)
            if (inv.get("event_kind") != "INVOKE" or resp.get("event_kind") != "RESPONSE"
                or any(item.get("call_id") != call_id for item in (inv, resp))
                or any(item.get("operation_id") != call.get("operation_id") for item in (inv, resp))
                or any(item.get("fingerprint") != call.get("fingerprint") for item in (inv, resp))):
                raise EvidenceError("CALL_EVENT_BINDING_MISMATCH")
            if resp["local_sequence"] <= inv["local_sequence"] or resp["monotonic_time_ns"] < inv["monotonic_time_ns"]:
                raise EvidenceError("CALL_RESPONSE_ORDER_INVALID")
            if inv["utc_lower"] >= resp["utc_upper"]:
                raise EvidenceError("CALL_UTC_INTERVAL_HAS_NO_STRICT_ORDER", True)
            record = checker_calls[index]
            if not isinstance(record, dict) or record.get("op_id") != call.get("operation_id") or record.get("fingerprint") != call.get("fingerprint"):
                raise EvidenceError("CHECKER_CALL_BINDING_MISMATCH")
            mapped.append({
                "call_id": call_id, "index": index, "invoke_event_id": inv["event_id"],
                "response_event_id": resp["event_id"], "host_id": inv["host_id"], "boot_id": inv["boot_id"],
                "invoke_lower": inv["utc_lower"], "invoke_upper": inv["utc_upper"],
                "response_lower": resp["utc_lower"], "response_upper": resp["utc_upper"],
                "invoke_local_sequence": inv["local_sequence"], "response_local_sequence": resp["local_sequence"],
            })
        if seen_indexes != set(range(len(calls))):
            raise EvidenceError("CHECKER_INDEX_GAP")

        pairs, scenario_count = [], 1
        for i, a in enumerate(mapped):
            for b in mapped[i + 1:]:
                options = _pair_relations(a, b, ancestors)
                pairs.append((a["call_id"], b["call_id"], options))
                scenario_count *= len(options)
                if scenario_count > max_scenarios:
                    raise EvidenceError("RELATION_SCENARIO_BOUND_EXCEEDED", True)
        scenarios = set()
        for selected in product(*(row[2] for row in pairs)):
            constraints = set()
            for (left, right, _), relation in zip(pairs, selected):
                if relation == "A_BEFORE_B":
                    constraints.add((left, right))
                elif relation == "B_BEFORE_A":
                    constraints.add((right, left))
            if _acyclic(tuple(item["call_id"] for item in mapped), constraints):
                scenarios.add(tuple(sorted(constraints)))
        if not scenarios:
            raise EvidenceError("NO_ACYCLIC_CLOCK_SCENARIO", True)

        legal_orders = set()
        for order in permutations(mapped):
            clone = deepcopy(checker_history)
            positions = {item["call_id"]: index for index, item in enumerate(order)}
            for item in mapped:
                pos = positions[item["call_id"]]
                clone["concurrent_reservations"][item["index"]]["invoke"] = 2 * pos
                clone["concurrent_reservations"][item["index"]]["complete"] = 2 * pos + 1
            if not tuple(checker(clone)):
                legal_orders.add(tuple(item["call_id"] for item in order))
        passing = sum(
            any(all(order.index(left) < order.index(right) for left, right in constraints) for order in legal_orders)
            for constraints in map(set, scenarios)
        )
        if passing == len(scenarios):
            decision = "ROBUST_PASS_WITHIN_CLOCK_INTERVALS"
        elif passing == 0:
            decision = "DEFINITE_NON_LINEARIZABLE"
        else:
            decision = "CLOCK_ORDER_UNCERTAIN"
        return {
            "decision": decision,
            "relation_scenarios": len(scenarios),
            "candidate_orders_checked": len(list(permutations(mapped))),
            "scenarios_with_legal_linearization": passing,
            "pair_relations": [{"call_a": x, "call_b": y, "possible_relations": list(opts)} for x,y,opts in pairs],
        }
    except EvidenceError as error:
        return {"decision": "DEFER" if error.defer else "DENY", "reason": error.reason}


def _acyclic(ids: tuple[str, ...], edges: set[tuple[str, str]]) -> bool:
    indegree = {key: 0 for key in ids}
    outgoing = {key: set() for key in ids}
    for left, right in edges:
        if right not in outgoing[left]:
            outgoing[left].add(right); indegree[right] += 1
    ready = [key for key, value in indegree.items() if value == 0]
    count = 0
    while ready:
        node = ready.pop(); count += 1
        for child in outgoing[node]:
            indegree[child] -= 1
            if indegree[child] == 0: ready.append(child)
    return count == len(ids)
