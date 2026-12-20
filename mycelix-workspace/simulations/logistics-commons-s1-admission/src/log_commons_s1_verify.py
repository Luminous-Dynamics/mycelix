"""Effects-disabled reference verifier for LOG-COMMONS-S1 proposals.

This module verifies a normalized Symtropy batch proposal against its embedded,
content-addressed static network snapshot and demand set. It does not authenticate
the producer, establish physical capacity, reserve resources, or dispatch anything.
Only Python's standard library is required.
"""
from __future__ import annotations

import hashlib
import json
import re
from dataclasses import dataclass
from typing import Any

SCHEMA_ID = "log-commons/symtropy-transport-proposal/v0.1"
CLAIM_CEILING = (
    "FEASIBLE_WITHIN_DECLARED_STATIC_EDGE_MODEL_AND_SUPPLIED_CANDIDATE_POOLS"
)
_SHA256 = re.compile(r"^[0-9a-f]{64}$")
_GIT_SHA = re.compile(r"^[0-9a-f]{40}$")

METRIC_FIELDS = (
    "distance_metres",
    "elapsed_seconds",
    "operator_cost_minor_units",
    "user_cash_cost_minor_units",
    "external_cost_minor_units",
    "energy_wh",
    "ghg_grams_co2e",
    "safety_risk_micro_units",
    "disruption_risk_micro_units",
)
OBJECTIVE_TO_METRIC = {
    "OperatorCostMinorUnits": "operator_cost_minor_units",
    "UserCashCostMinorUnits": "user_cash_cost_minor_units",
    "ExternalCostMinorUnits": "external_cost_minor_units",
    "EnergyWattHours": "energy_wh",
    "GreenhouseGasGramsCo2e": "ghg_grams_co2e",
    "SafetyRiskMicroUnits": "safety_risk_micro_units",
    "DisruptionRiskMicroUnits": "disruption_risk_micro_units",
}
COMPLETENESS = {
    "ExhaustiveWithinDeclaredSearch",
    "ParetoFrontierOnly",
    "HeuristicSubset",
    "Unknown",
}


@dataclass(frozen=True)
class AdmissionError(Exception):
    code: str
    message: str
    disposition: str = "REJECTED"

    def __str__(self) -> str:
        return f"{self.code}: {self.message}"


def _reject(code: str, message: str, disposition: str = "REJECTED") -> None:
    raise AdmissionError(code, message, disposition)


def canonical_json_bytes(value: Any) -> bytes:
    """Canonical profile encoding: sorted ASCII keys, compact JSON, UTF-8.

    Profile v0.1 prohibits floating-point values. The schema also limits object
    keys to ASCII identifiers. This is a profile-specific canonical form, not a
    claim of general RFC 8785/JCS compatibility.
    """
    def check(node: Any, path: str = "$Result") -> None:
        if isinstance(node, float):
            _reject("FLOAT_NOT_ALLOWED", f"floating-point value at {path}")
        if isinstance(node, dict):
            for key, child in node.items():
                if not isinstance(key, str) or not key.isascii():
                    _reject("NON_ASCII_KEY", f"non-ASCII object key at {path}")
                check(child, f"{path}.{key}")
        elif isinstance(node, list):
            for index, child in enumerate(node):
                check(child, f"{path}[{index}]")
        elif node is None or isinstance(node, (str, int, bool)):
            return
        else:
            _reject("UNSUPPORTED_JSON_VALUE", f"unsupported value at {path}")

    check(value)
    return json.dumps(
        value, sort_keys=True, separators=(",", ":"), ensure_ascii=False
    ).encode("utf-8")


def sha256_json(value: Any) -> str:
    return hashlib.sha256(canonical_json_bytes(value)).hexdigest()


def load_json_strict(raw: str | bytes) -> Any:
    """Reject duplicate keys and non-standard JSON constants."""
    def unique_pairs(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
        result: dict[str, Any] = {}
        for key, value in pairs:
            if key in result:
                _reject("DUPLICATE_JSON_KEY", f"duplicate JSON key: {key}")
            result[key] = value
        return result

    def reject_constant(value: str) -> None:
        _reject("INVALID_JSON_CONSTANT", f"non-standard JSON constant: {value}")

    return json.loads(raw, object_pairs_hook=unique_pairs, parse_constant=reject_constant)


def verify_proposal_json(raw: str | bytes, **kwargs: Any) -> dict[str, Any]:
    """Strictly parse and verify a proposal JSON document."""
    parsed = load_json_strict(raw)
    if not isinstance(parsed, dict):
        _reject("INVALID_SHAPE", "proposal JSON root must be an object")
    return verify_proposal(parsed, **kwargs)


def _object(value: Any, name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        _reject("INVALID_SHAPE", f"{name} must be an object")
    return value


def _list(value: Any, name: str) -> list[Any]:
    if not isinstance(value, list):
        _reject("INVALID_SHAPE", f"{name} must be an array")
    return value


def _text(value: Any, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        _reject("INVALID_FIELD", f"{name} must be a non-empty string")
    return value


def _uint(value: Any, name: str, *, positive: bool = False) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        _reject("INVALID_INTEGER", f"{name} must be a non-negative integer")
    if positive and value == 0:
        _reject("INVALID_INTEGER", f"{name} must be positive")
    if value > (2**64 - 1):
        _reject("INTEGER_OVERFLOW", f"{name} exceeds u64")
    return value


def _sorted_unique(values: list[str], name: str) -> None:
    if values != sorted(values) or len(values) != len(set(values)):
        _reject("NON_CANONICAL_ORDER", f"{name} must be sorted and unique")


def _validate_metrics(metrics: Any, name: str) -> dict[str, int]:
    metrics = _object(metrics, name)
    if set(metrics) != set(METRIC_FIELDS):
        _reject("METRIC_FIELDS_MISMATCH", f"{name} must contain exactly {METRIC_FIELDS}")
    return {key: _uint(metrics[key], f"{name}.{key}") for key in METRIC_FIELDS}


def _add(target: dict[str, int], field: str, value: int) -> None:
    total = target[field] + value
    if total > (2**64 - 1):
        _reject("INTEGER_OVERFLOW", f"aggregate {field} exceeds u64")
    target[field] = total


def verify_proposal(
    proposal: dict[str, Any],
    *,
    now_ms: int,
    expected_network_snapshot_sha256: str,
    expected_demand_set_sha256: str,
    expected_candidate_pools_sha256: str,
    expected_scenario_sha256: str,
    expected_model_profile_sha256: str,
) -> dict[str, Any]:
    """Independently check a proposal. Returns a non-authoritative disposition.

    External digests must come from separately admitted owner/source records.
    A matching digest proves byte identity only; it does not authenticate an
    issuer or establish that a source statement is physically true.
    """
    proposal = _object(proposal, "proposal")
    if proposal.get("schema") != SCHEMA_ID:
        _reject("UNSUPPORTED_PROFILE", "unknown proposal schema", "UNSUPPORTED")

    proposal_id = _text(proposal.get("proposal_id"), "proposal_id")
    if proposal.get("evidence_class") not in {"synthetic", "replayed", "measured", "derived"}:
        _reject("INVALID_EVIDENCE_CLASS", "evidence_class must be synthetic, replayed, measured, or derived")
    search_steps = _uint(proposal.get("search_steps"), "search_steps", positive=True)
    generated_at = _uint(proposal.get("generated_at_ms"), "generated_at_ms")
    valid_until = _uint(proposal.get("valid_until_ms"), "valid_until_ms")
    now_ms = _uint(now_ms, "now_ms")
    if valid_until < generated_at:
        _reject("INVALID_VALIDITY", "proposal validity ends before it was generated")
    if generated_at > now_ms:
        _reject("FUTURE_PROPOSAL", "proposal generation time is in the future", "INDETERMINATE")
    if now_ms > valid_until:
        _reject("EXPIRED_PROPOSAL", "proposal has expired", "INDETERMINATE")

    producer = _object(proposal.get("producer"), "producer")
    if producer.get("repository") != "Luminous-Dynamics/symtropy":
        _reject("UNEXPECTED_PRODUCER", "producer repository is not the declared Symtropy repository")
    producer_commit = _text(producer.get("commit"), "producer.commit")
    if not _GIT_SHA.fullmatch(producer_commit):
        _reject("INVALID_PRODUCER_COMMIT", "producer.commit must be a 40-character lowercase Git SHA")
    _text(producer.get("crate"), "producer.crate")

    model_profile = _object(proposal.get("model_profile"), "model_profile")
    _text(model_profile.get("id"), "model_profile.id")
    _text(model_profile.get("version"), "model_profile.version")
    model_digest = _text(model_profile.get("sha256"), "model_profile.sha256")
    if not _SHA256.fullmatch(model_digest):
        _reject("INVALID_MODEL_DIGEST", "model profile digest must be SHA-256")
    if model_digest != expected_model_profile_sha256:
        _reject("MODEL_PROFILE_MISMATCH", "model profile does not match the admitted profile", "INDETERMINATE")

    scenario = _object(proposal.get("scenario"), "scenario")
    _text(scenario.get("id"), "scenario.id")
    scenario_manifest = _object(scenario.get("manifest"), "scenario.manifest")
    scenario_digest = _text(scenario.get("sha256"), "scenario.sha256")
    if sha256_json(scenario_manifest) != scenario_digest:
        _reject("SCENARIO_DIGEST_MISMATCH", "scenario digest does not match canonical manifest bytes")
    if scenario_digest != expected_scenario_sha256:
        _reject("SCENARIO_NOT_ADMITTED", "scenario is not the admitted scenario", "INDETERMINATE")

    network_snapshot = _object(proposal.get("network_snapshot"), "network_snapshot")
    _text(network_snapshot.get("id"), "network_snapshot.id")
    _text(network_snapshot.get("revision"), "network_snapshot.revision")
    edges = _list(network_snapshot.get("edges"), "network_snapshot.edges")
    edge_ids: list[str] = []
    edge_by_id: dict[str, dict[str, Any]] = {}
    for index, raw_edge in enumerate(edges):
        edge = _object(raw_edge, f"edges[{index}]")
        edge_id = _text(edge.get("id"), f"edges[{index}].id")
        edge_ids.append(edge_id)
        if edge_id in edge_by_id:
            _reject("DUPLICATE_EDGE_ID", f"duplicate edge identity {edge_id}")
        capacity = _uint(edge.get("capacity"), f"edge {edge_id}.capacity", positive=True)
        unit = _text(edge.get("capacity_unit"), f"edge {edge_id}.capacity_unit")
        if unit not in {"Passengers", "Tonnes", "Teu", "Pallets", "Shipments"}:
            _reject("UNSUPPORTED_CAPACITY_UNIT", f"unsupported quantity unit {unit}", "UNSUPPORTED")
        edge_by_id[edge_id] = {
            "id": edge_id,
            "from": _text(edge.get("from"), f"edge {edge_id}.from"),
            "to": _text(edge.get("to"), f"edge {edge_id}.to"),
            "capacity": capacity,
            "capacity_unit": unit,
            "metrics": _validate_metrics(edge.get("metrics"), f"edge {edge_id}.metrics"),
        }
    _sorted_unique(edge_ids, "network_snapshot.edges IDs")

    source_snapshot = _object(proposal.get("source_snapshot"), "source_snapshot")
    _text(source_snapshot.get("id"), "source_snapshot.id")
    observed_at = _uint(source_snapshot.get("observed_at_ms"), "source_snapshot.observed_at_ms")
    snapshot_valid_until = _uint(source_snapshot.get("valid_until_ms"), "source_snapshot.valid_until_ms")
    snapshot_digest = _text(source_snapshot.get("sha256"), "source_snapshot.sha256")
    if not _SHA256.fullmatch(snapshot_digest):
        _reject("INVALID_SNAPSHOT_DIGEST", "source snapshot digest must be SHA-256")
    computed_snapshot_digest = sha256_json(network_snapshot)
    if computed_snapshot_digest != snapshot_digest:
        _reject("SNAPSHOT_DIGEST_MISMATCH", "network snapshot does not match its declared digest")
    if snapshot_digest != expected_network_snapshot_sha256:
        _reject("SNAPSHOT_NOT_ADMITTED", "network snapshot differs from admitted source snapshot", "INDETERMINATE")
    if snapshot_valid_until < observed_at or generated_at < observed_at or generated_at > snapshot_valid_until:
        _reject("INVALID_SNAPSHOT_VALIDITY", "proposal generation is outside the source snapshot validity interval")
    if now_ms > snapshot_valid_until:
        _reject("STALE_SOURCE_SNAPSHOT", "source snapshot is no longer current", "INDETERMINATE")
    if valid_until > snapshot_valid_until:
        _reject("PROPOSAL_OUTLIVES_SOURCE", "proposal validity extends beyond its source snapshot")

    demands = _list(proposal.get("demands"), "demands")
    demand_ids: list[str] = []
    demand_by_id: dict[str, dict[str, Any]] = {}
    for index, raw_demand in enumerate(demands):
        demand = _object(raw_demand, f"demands[{index}]")
        demand_id = _text(demand.get("id"), f"demands[{index}].id")
        demand_ids.append(demand_id)
        if demand_id in demand_by_id:
            _reject("DUPLICATE_DEMAND_ID", f"duplicate demand identity {demand_id}")
        demand_by_id[demand_id] = {
            "id": demand_id,
            "origin": _text(demand.get("origin"), f"demand {demand_id}.origin"),
            "destination": _text(demand.get("destination"), f"demand {demand_id}.destination"),
            "quantity": _uint(demand.get("quantity"), f"demand {demand_id}.quantity", positive=True),
            "quantity_unit": _text(demand.get("quantity_unit"), f"demand {demand_id}.quantity_unit"),
        }
        if demand_by_id[demand_id]["quantity_unit"] not in {"Passengers", "Tonnes", "Teu", "Pallets", "Shipments"}:
            _reject("UNSUPPORTED_DEMAND_UNIT", f"unsupported demand unit for {demand_id}", "UNSUPPORTED")
    _sorted_unique(demand_ids, "demands IDs")
    demand_digest = sha256_json(demands)
    declared_demand_digest = _text(source_snapshot.get("demand_set_sha256"), "source_snapshot.demand_set_sha256")
    if demand_digest != declared_demand_digest:
        _reject("DEMAND_DIGEST_MISMATCH", "demand list does not match its declared digest")
    if demand_digest != expected_demand_set_sha256:
        _reject("DEMAND_SET_NOT_ADMITTED", "demand set differs from the admitted source demand set", "INDETERMINATE")

    currency = _text(proposal.get("currency"), "currency")
    if not re.fullmatch(r"[A-Z]{3}", currency):
        _reject("INVALID_CURRENCY", "currency must be a three-letter uppercase code")

    objective = _text(proposal.get("objective"), "objective")
    if objective not in OBJECTIVE_TO_METRIC:
        _reject("UNSUPPORTED_OBJECTIVE", f"unsupported objective {objective}", "UNSUPPORTED")

    candidate_pools = _list(proposal.get("candidate_pools"), "candidate_pools")
    candidate_ids: list[str] = []
    candidate_by_id: dict[str, dict[str, Any]] = {}
    for index, raw_pool in enumerate(candidate_pools):
        pool = _object(raw_pool, f"candidate_pools[{index}]")
        demand_id = _text(pool.get("demand_id"), f"candidate_pools[{index}].demand_id")
        candidate_ids.append(demand_id)
        if demand_id not in demand_by_id or demand_id in candidate_by_id:
            _reject("CANDIDATE_DEMAND_MISMATCH", f"unknown or duplicate candidate pool for {demand_id}")
        completeness = _text(pool.get("completeness"), f"candidate pool {demand_id}.completeness")
        if completeness not in COMPLETENESS:
            _reject("UNSUPPORTED_COMPLETENESS", f"unknown candidate completeness {completeness}", "UNSUPPORTED")
        search_domain_id = pool.get("search_domain_id")
        if completeness == "ExhaustiveWithinDeclaredSearch":
            _text(search_domain_id, f"candidate pool {demand_id}.search_domain_id")
        elif search_domain_id is not None:
            _reject("UNEXPECTED_SEARCH_DOMAIN", f"search domain supplied for non-exhaustive pool {demand_id}")
        routes = _list(pool.get("routes"), f"candidate pool {demand_id}.routes")
        if not routes:
            _reject("EMPTY_CANDIDATE_POOL", f"candidate pool {demand_id} is empty")
        route_signatures: list[tuple[str, ...]] = []
        for route_index, raw_route in enumerate(routes):
            route = _list(raw_route, f"candidate pool {demand_id}.routes[{route_index}]")
            route_ids = tuple(_text(edge_id, f"candidate route {demand_id} edge") for edge_id in route)
            if not route_ids or len(route_ids) != len(set(route_ids)):
                _reject("INVALID_CANDIDATE_ROUTE", f"candidate route for {demand_id} is empty or repeats an edge")
            route_signatures.append(route_ids)
        if route_signatures != sorted(route_signatures) or len(route_signatures) != len(set(route_signatures)):
            _reject("NON_CANONICAL_CANDIDATES", f"candidate routes for {demand_id} must be sorted and unique")
        candidate_by_id[demand_id] = {
            "completeness": completeness,
            "search_domain_id": search_domain_id,
            "routes": set(route_signatures),
        }
    _sorted_unique(candidate_ids, "candidate pool demand IDs")
    candidate_pools_digest = sha256_json(candidate_pools)
    declared_candidate_pools_digest = _text(source_snapshot.get("candidate_pools_sha256"), "source_snapshot.candidate_pools_sha256")
    if candidate_pools_digest != declared_candidate_pools_digest:
        _reject("CANDIDATE_POOL_DIGEST_MISMATCH", "candidate pools do not match their declared digest")
    if candidate_pools_digest != expected_candidate_pools_sha256:
        _reject("CANDIDATE_POOLS_NOT_ADMITTED", "candidate pools differ from the separately admitted producer inputs", "INDETERMINATE")
    if candidate_ids != demand_ids:
        _reject("CANDIDATE_COVERAGE_MISMATCH", "every demand must have exactly one candidate pool")

    assignments = _list(proposal.get("assignments"), "assignments")
    unserved = _list(proposal.get("unserved"), "unserved")
    assignment_ids = [_text(_object(x, "assignment").get("demand_id"), "assignment.demand_id") for x in assignments]
    unserved_ids = [_text(_object(x, "unserved item").get("demand_id"), "unserved.demand_id") for x in unserved]
    _sorted_unique(assignment_ids, "assignment demand IDs")
    _sorted_unique(unserved_ids, "unserved demand IDs")
    if set(assignment_ids) & set(unserved_ids):
        _reject("DEMAND_DOUBLE_CLASSIFIED", "a demand is both assigned and unserved")
    if set(assignment_ids) | set(unserved_ids) != set(demand_ids):
        _reject("DEMAND_COVERAGE_INCOMPLETE", "each demand must be assigned once or explicitly unserved")

    recomputed_metrics = {field: 0 for field in METRIC_FIELDS}
    capacity_used: dict[str, dict[str, Any]] = {}
    for assignment in assignments:
        demand_id = assignment["demand_id"]
        if demand_id not in demand_by_id:
            _reject("UNKNOWN_ASSIGNMENT_DEMAND", f"assignment references unknown demand {demand_id}")
        demand = demand_by_id[demand_id]
        route_ids = tuple(_text(x, f"assignment {demand_id} route edge") for x in _list(assignment.get("route_edge_ids"), "route_edge_ids"))
        if not route_ids or len(route_ids) != len(set(route_ids)):
            _reject("INVALID_ASSIGNMENT_ROUTE", f"route for {demand_id} is empty or repeats an edge")
        if route_ids not in candidate_by_id[demand_id]["routes"]:
            _reject("ROUTE_NOT_IN_CANDIDATE_POOL", f"selected route for {demand_id} was not supplied to the producer")
        node = demand["origin"]
        for edge_id in route_ids:
            edge = edge_by_id.get(edge_id)
            if edge is None:
                _reject("UNKNOWN_ROUTE_EDGE", f"route for {demand_id} references unknown edge {edge_id}")
            if edge["from"] != node:
                _reject("DISCONNECTED_ROUTE", f"route for {demand_id} is disconnected at edge {edge_id}")
            if edge["capacity_unit"] != demand["quantity_unit"]:
                _reject("CAPACITY_UNIT_MISMATCH", f"edge {edge_id} capacity unit differs from demand {demand_id}")
            node = edge["to"]
            edge_metrics = edge["metrics"]
            for field in ("distance_metres", "elapsed_seconds"):
                _add(recomputed_metrics, field, edge_metrics[field])
            for field in METRIC_FIELDS[2:]:
                _add(recomputed_metrics, field, edge_metrics[field] * demand["quantity"])
            usage = capacity_used.setdefault(edge_id, {
                "edge_id": edge_id,
                "quantity_unit": edge["capacity_unit"],
                "quantity_used": 0,
                "capacity_limit": edge["capacity"],
                "demand_ids": [],
            })
            usage["quantity_used"] += demand["quantity"]
            if usage["quantity_used"] > (2**64 - 1):
                _reject("INTEGER_OVERFLOW", f"capacity accumulation overflows on {edge_id}")
            usage["demand_ids"].append(demand_id)
            if usage["quantity_used"] > edge["capacity"]:
                _reject("EDGE_CAPACITY_EXCEEDED", f"static edge capacity exceeded on {edge_id}")
        if node != demand["destination"]:
            _reject("ROUTE_ENDPOINT_MISMATCH", f"route for {demand_id} does not reach its destination")

    for item in unserved:
        demand_id = item["demand_id"]
        if demand_id not in demand_by_id:
            _reject("UNKNOWN_UNSERVED_DEMAND", f"unserved record references unknown demand {demand_id}")
        _text(item.get("reason"), f"unserved {demand_id}.reason")

    reported_metrics = _validate_metrics(proposal.get("reported_metrics"), "reported_metrics")
    if reported_metrics != recomputed_metrics:
        _reject("AGGREGATE_METRIC_MISMATCH", "producer aggregate metrics differ from independent recomputation")
    objective_value = _uint(proposal.get("objective_value"), "objective_value")
    if objective_value != recomputed_metrics[OBJECTIVE_TO_METRIC[objective]]:
        _reject("OBJECTIVE_VALUE_MISMATCH", "objective value differs from independently recomputed metric")

    expected_capacity_uses = []
    for edge_id in sorted(capacity_used):
        usage = capacity_used[edge_id]
        usage["demand_ids"].sort()
        expected_capacity_uses.append(usage)
    reported_capacity_uses = _list(proposal.get("reported_capacity_uses"), "reported_capacity_uses")
    normalized_reported = []
    for index, item in enumerate(reported_capacity_uses):
        item = _object(item, f"reported_capacity_uses[{index}]")
        normalized_reported.append({
            "edge_id": _text(item.get("edge_id"), "capacity_use.edge_id"),
            "quantity_unit": _text(item.get("quantity_unit"), "capacity_use.quantity_unit"),
            "quantity_used": _uint(item.get("quantity_used"), "capacity_use.quantity_used"),
            "capacity_limit": _uint(item.get("capacity_limit"), "capacity_use.capacity_limit", positive=True),
            "demand_ids": _list(item.get("demand_ids"), "capacity_use.demand_ids"),
        })
    if normalized_reported != expected_capacity_uses:
        _reject("CAPACITY_LEDGER_MISMATCH", "reported capacity ledger differs from independently reconstructed use")

    declared_scope = _text(proposal.get("optimality_scope"), "optimality_scope")
    all_exhaustive = all(
        candidate_by_id[demand_id]["completeness"] == "ExhaustiveWithinDeclaredSearch"
        for demand_id in demand_ids
    )
    expected_scope = (
        "ExactOverCallerAssertedSearchDomains" if all_exhaustive
        else "ExactOverSuppliedCandidatePools"
    )
    if declared_scope != expected_scope:
        _reject("OPTIMALITY_SCOPE_MISMATCH", "declared optimality scope exceeds or contradicts candidate-pool metadata")

    if proposal.get("proposal_state") != "PROPOSAL_ONLY":
        _reject("INVALID_PROPOSAL_STATE", "S1 adapter only accepts non-authoritative proposal state")
    if proposal.get("claim_ceiling") != CLAIM_CEILING:
        _reject("CLAIM_CEILING_MISMATCH", "proposal claim ceiling is missing or overstates this profile")

    return {
        "schema": "log-commons/s1-admission-report/v0.1",
        "proposal_id": proposal_id,
        "disposition": "ACCEPTED_NONAUTHORITATIVE_PROPOSAL",
        "producer_authentication": "NOT_EVALUATED_BY_THIS_REFERENCE_VERIFIER",
        "capacity_semantics": "STATIC_EDGE_CAPACITY_ONLY",
        "optimality_scope": expected_scope,
        "assigned_demand_count": len(assignment_ids),
        "unserved_demand_count": len(unserved_ids),
        "recomputed_metrics": recomputed_metrics,
        "recomputed_capacity_uses": expected_capacity_uses,
        "source_snapshot_sha256": computed_snapshot_digest,
        "demand_set_sha256": demand_digest,
        "candidate_pools_sha256": candidate_pools_digest,
        "search_steps": search_steps,
        "scenario_sha256": scenario_digest,
        "claim_ceiling": CLAIM_CEILING,
        "non_authorities": [
            "NO_RESERVATION",
            "NO_OWNER_COMMITMENT",
            "NO_DISPATCH_AUTHORIZATION",
            "NO_PHYSICAL_CAPACITY_ASSERTION",
            "NO_GLOBAL_NETWORK_OPTIMALITY_CLAIM",
        ],
    }
