#!/usr/bin/env python3
"""Reference composition evaluator for manufacturing capability evidence.

This is a deliberately small, dependency-free benchmark oracle. It composes
existing owner contracts (capability passport, temporal capacity snapshot,
owner-authorized reservation and feasibility scope) without replacing them.
It is not a production verifier, scheduler, MES, credential verifier or
reservation authority.
"""
from __future__ import annotations

from dataclasses import dataclass, asdict
from enum import Enum
from itertools import combinations
from typing import Any, Dict, Iterable, List, Mapping, Sequence, Tuple


class Disposition(str, Enum):
    FEASIBLE = "FEASIBLE"
    INFEASIBLE = "INFEASIBLE"
    UNKNOWN = "UNKNOWN"
    UNSUPPORTED = "UNSUPPORTED"


@dataclass(frozen=True)
class Finding:
    code: str
    disposition: Disposition
    requirement_id: str
    detail: str


@dataclass(frozen=True)
class RouteResult:
    route_id: str
    disposition: Disposition
    findings: Tuple[Finding, ...]


@dataclass(frozen=True)
class CompositionResult:
    case_id: str
    disposition: Disposition
    selected_route_id: str | None
    routes: Tuple[RouteResult, ...]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "case_id": self.case_id,
            "disposition": self.disposition.value,
            "selected_route_id": self.selected_route_id,
            "routes": [
                {
                    "route_id": r.route_id,
                    "disposition": r.disposition.value,
                    "findings": [
                        {
                            **asdict(f),
                            "disposition": f.disposition.value,
                        }
                        for f in r.findings
                    ],
                }
                for r in self.routes
            ],
        }


def _parse_int(value: Any) -> int | None:
    return value if isinstance(value, int) and not isinstance(value, bool) else None


def _valid_window(start: Any, end: Any) -> bool:
    return _parse_int(start) is not None and _parse_int(end) is not None and start < end


def _active(record: Mapping[str, Any], at_start: int, at_end: int) -> bool:
    start = _parse_int(record.get("valid_from"))
    end = _parse_int(record.get("valid_until"))
    return start is not None and end is not None and start <= at_start and at_end <= end


def _exact_scope_match(requirement: Mapping[str, Any], claim: Mapping[str, Any]) -> bool:
    fields = (
        "legal_entity_id",
        "site_id",
        "resource_id",
        "process_id",
        "product_revision",
        "scope_digest",
        "method_id",
        "unit",
        "claim_type",
        "issuer_role",
    )
    return all(requirement.get(k) == claim.get(k) for k in fields)


def _capacity_audit(pool: Mapping[str, Any], reservations: Sequence[Mapping[str, Any]],
                    required: Mapping[str, Any]) -> Tuple[Disposition, str]:
    """Check snapshot arithmetic only. Does not establish commit serialization."""
    if pool.get("capacity_kind") != "concurrent_occupancy":
        return Disposition.UNSUPPORTED, "capacity pool is not explicitly typed as concurrent occupancy"
    if pool.get("unit") != required.get("unit"):
        return Disposition.INFEASIBLE, "capacity unit differs from requirement"
    if pool.get("site_id") != required.get("site_id") or pool.get("resource_id") != required.get("resource_id"):
        return Disposition.INFEASIBLE, "capacity pool identity differs from requirement"
    if pool.get("scope_digest") != required.get("scope_digest"):
        return Disposition.UNKNOWN, "capacity evidence scope does not bind the requested scope"
    if pool.get("evidence_state") != "independently_verified" or pool.get("issuer_authorized") is not True:
        return Disposition.UNKNOWN, "capacity evidence is not independently verified by an authorized issuer"
    if pool.get("capacity_claim_type") != "resource_capacity_window" or pool.get("issuer_role") != "resource_owner" or pool.get("issuer_authorized_for_claim_type") is not True:
        return Disposition.UNKNOWN, "capacity window lacks resource-owner authority for this claim type"
    if not isinstance(pool.get("capacity_revision"), str) or not pool.get("capacity_revision"):
        return Disposition.UNKNOWN, "capacity revision is missing"
    if not _active(pool, required["start"], required["end"]):
        return Disposition.UNKNOWN, "capacity evidence is not valid for the requested interval"

    segments = pool.get("segments")
    if not isinstance(segments, list) or not segments:
        return Disposition.UNKNOWN, "capacity segments are missing"
    cursor = pool.get("window_start")
    window_end = pool.get("window_end")
    if not _valid_window(cursor, window_end):
        return Disposition.UNKNOWN, "capacity horizon is malformed"
    normalized: List[Tuple[int, int, int]] = []
    for seg in segments:
        s, e, cap = seg.get("start"), seg.get("end"), seg.get("capacity")
        if not _valid_window(s, e) or _parse_int(cap) is None or cap < 0 or s != cursor:
            return Disposition.UNKNOWN, "capacity segments are malformed, non-contiguous or negative"
        normalized.append((s, e, cap))
        cursor = e
    if cursor != window_end:
        return Disposition.UNKNOWN, "capacity segments do not cover the complete declared horizon"
    if required["start"] < pool["window_start"] or required["end"] > window_end:
        return Disposition.UNKNOWN, "requested interval lies outside the capacity evidence horizon"

    req_start, req_end = required["start"], required["end"]
    requested_qty = _parse_int(required.get("quantity"))
    if requested_qty is None or requested_qty <= 0:
        return Disposition.INFEASIBLE, "requested capacity quantity must be a positive integer"

    reservation_ids = [r.get("reservation_id") for r in reservations]
    if any(not isinstance(rid, str) or not rid for rid in reservation_ids):
        return Disposition.UNKNOWN, "reservation identifier is missing or malformed"
    if len(set(reservation_ids)) != len(reservation_ids):
        return Disposition.UNKNOWN, "reservation identifiers are not unique in the supplied evidence set"

    relevant: List[Mapping[str, Any]] = []
    for reservation in reservations:
        if reservation.get("resource_id") != pool.get("resource_id"):
            continue
        if reservation.get("unit") != pool.get("unit"):
            return Disposition.UNKNOWN, "reservation uses an incompatible capacity unit"
        if not _valid_window(reservation.get("start"), reservation.get("end")):
            return Disposition.UNKNOWN, "reservation interval is malformed"
        if reservation["start"] < req_end and reservation["end"] > req_start:
            relevant.append(reservation)

    booking_id = required.get("reservation_id")
    matching = [r for r in relevant if r.get("reservation_id") == booking_id]
    if len(matching) != 1:
        return Disposition.UNKNOWN, "exactly one matching owner reservation is required"
    booking = matching[0]
    exact_booking_fields = (
        booking.get("order_id") == required.get("order_id"),
        booking.get("site_id") == required.get("site_id"),
        booking.get("resource_id") == required.get("resource_id"),
        booking.get("scope_digest") == required.get("scope_digest"),
        booking.get("unit") == required.get("unit"),
        booking.get("start") == req_start,
        booking.get("end") == req_end,
        booking.get("quantity") == requested_qty,
    )
    if not all(exact_booking_fields):
        return Disposition.UNKNOWN, "reservation does not bind the exact order, scope, unit, quantity and interval"
    if booking.get("state") != "COMMITTED" or booking.get("owner_authorized") is not True or not booking.get("authorization_ref"):
        return Disposition.UNKNOWN, "reservation is not an owner-authorized committed booking"
    if booking.get("booking_authority_role") != "resource_owner":
        return Disposition.UNKNOWN, "booking authority role is not the resource owner"
    if booking.get("capacity_revision") != pool.get("capacity_revision"):
        return Disposition.UNKNOWN, "reservation was committed against a stale or mismatched capacity revision"
    if not _active(booking, req_start, req_end) or booking.get("revoked") is True:
        return Disposition.UNKNOWN, "reservation is expired, revoked or not valid for the requested interval"

    # Sweep every boundary of the requested interval, capacity segments and bookings.
    points = {req_start, req_end}
    for s, e, _ in normalized:
        if req_start < s < req_end:
            points.add(s)
        if req_start < e < req_end:
            points.add(e)
    for r in relevant:
        points.add(max(req_start, r["start"]))
        points.add(min(req_end, r["end"]))
    ordered = sorted(points)
    for left, right in zip(ordered, ordered[1:]):
        if left >= right:
            continue
        cap = next((c for s, e, c in normalized if s <= left and right <= e), None)
        if cap is None:
            return Disposition.UNKNOWN, "capacity is not defined for a subinterval"
        load = 0
        for r in relevant:
            if r["start"] < right and r["end"] > left:
                qty = _parse_int(r.get("quantity"))
                if qty is None or qty < 0:
                    return Disposition.UNKNOWN, "reservation quantity is malformed"
                load += qty
        if load > cap:
            return Disposition.INFEASIBLE, f"over-capacity interval [{left},{right}): load {load} > capacity {cap}"
    return Disposition.FEASIBLE, "capacity snapshot is feasible and matching owner booking is present"


def _evaluate_requirement(requirement: Mapping[str, Any], evidence: Mapping[str, Any]) -> List[Finding]:
    req_id = str(requirement.get("requirement_id", "<missing>"))
    start, end = requirement.get("start"), requirement.get("end")
    if not _valid_window(start, end):
        return [Finding("MALFORMED_REQUIREMENT_WINDOW", Disposition.UNSUPPORTED, req_id,
                        "requirement must use integer half-open [start,end) interval")]
    if requirement.get("capacity_semantics") != "CONCURRENT_OCCUPANCY":
        return [Finding("RATE_NOT_CAPACITY", Disposition.UNSUPPORTED, req_id,
                        "throughput rate/nameplate rate cannot stand in for concurrent occupancy capacity")]

    claims = evidence.get("capability_claims", [])
    claim_id = requirement.get("capability_claim_id")
    matches = [c for c in claims if c.get("claim_id") == claim_id]
    if len(matches) != 1:
        return [Finding("CAPABILITY_CLAIM_MISSING_OR_DUPLICATE", Disposition.UNKNOWN, req_id,
                        "exactly one capability claim reference is required")]
    claim = matches[0]
    if not _exact_scope_match(requirement, claim):
        return [Finding("CAPABILITY_SCOPE_MISMATCH", Disposition.INFEASIBLE, req_id,
                        "capability claim is not bound to the exact entity/site/resource/process/product/method scope")]
    if claim.get("evidence_state") != "independently_verified" or claim.get("issuer_authorized") is not True:
        return [Finding("CAPABILITY_NOT_QUALIFIED", Disposition.UNKNOWN, req_id,
                        "self-declaration or unauthorised attestation is not qualification")]
    if claim.get("qualification_state") != "qualified" or claim.get("issuer_authorized_for_claim_type") is not True:
        return [Finding("QUALIFICATION_AUTHORITY_INCOMPLETE", Disposition.UNKNOWN, req_id,
                        "independent verification must be separately promoted to exact-scope qualification by an authorized issuer role")]
    if claim.get("revoked") is True or not _active(claim, start, end):
        return [Finding("CAPABILITY_STALE_OR_REVOKED", Disposition.UNKNOWN, req_id,
                        "capability qualification is not current for the complete production interval")]
    if not claim.get("document_digest") or not claim.get("scope_digest"):
        return [Finding("CAPABILITY_EVIDENCE_UNBOUND", Disposition.UNKNOWN, req_id,
                        "document and structured scope digests are required")]

    pools = evidence.get("capacity_pools", [])
    pool_matches = [p for p in pools if p.get("pool_id") == requirement.get("capacity_pool_id")]
    if len(pool_matches) != 1:
        return [Finding("CAPACITY_POOL_MISSING_OR_DUPLICATE", Disposition.UNKNOWN, req_id,
                        "exactly one capacity pool reference is required")]
    reservations = evidence.get("reservations", [])
    capacity_status, capacity_detail = _capacity_audit(pool_matches[0], reservations, requirement)
    return [Finding("CAPACITY_" + capacity_status.value, capacity_status, req_id, capacity_detail)]


def evaluate_case(case: Mapping[str, Any]) -> CompositionResult:
    case_id = str(case.get("case_id", "<missing>"))
    routes = case.get("routes")
    if not isinstance(routes, list) or not routes:
        return CompositionResult(case_id, Disposition.UNSUPPORTED, None, tuple())
    evidence = case.get("evidence", {})
    results: List[RouteResult] = []
    for route in routes:
        route_id = str(route.get("route_id", "<missing>"))
        reqs = route.get("requirements")
        if not isinstance(reqs, list) or not reqs:
            results.append(RouteResult(route_id, Disposition.UNSUPPORTED, (
                Finding("EMPTY_ROUTE", Disposition.UNSUPPORTED, "<route>", "route requires at least one requirement"),)))
            continue
        findings: List[Finding] = []
        for req in reqs:
            findings.extend(_evaluate_requirement(req, evidence))
        dispositions = {f.disposition for f in findings}
        if Disposition.INFEASIBLE in dispositions:
            disposition = Disposition.INFEASIBLE
        elif Disposition.UNSUPPORTED in dispositions:
            disposition = Disposition.UNSUPPORTED
        elif Disposition.UNKNOWN in dispositions:
            disposition = Disposition.UNKNOWN
        else:
            disposition = Disposition.FEASIBLE
        results.append(RouteResult(route_id, disposition, tuple(findings)))

    route_states = {r.disposition for r in results}
    feasible_routes = sorted(r.route_id for r in results if r.disposition == Disposition.FEASIBLE)
    if feasible_routes:
        overall = Disposition.FEASIBLE
        selected = feasible_routes[0]  # stable deterministic route choice; no economics ranking implied
    elif route_states and route_states <= {Disposition.INFEASIBLE}:
        overall, selected = Disposition.INFEASIBLE, None
    elif route_states and route_states <= {Disposition.UNSUPPORTED}:
        overall, selected = Disposition.UNSUPPORTED, None
    else:
        overall, selected = Disposition.UNKNOWN, None
    return CompositionResult(case_id, overall, selected, tuple(results))


def _node_disjoint_alternative_roots(graph: Mapping[str, Any], target: str) -> Tuple[str, ...]:
    """Return dependency roots that defeat qualified independent sourcing.

    The reference deliberately requires different suppliers and pairwise-disjoint
    declared upstream-root sets. It is not a general graph min-cut algorithm and
    does not infer independence from supplier names alone.
    """
    paths = [p for p in graph.get("supplier_paths", []) if p.get("target") == target and p.get("qualified") is True]
    suppliers = [p.get("supplier_id") for p in paths]
    if len(paths) < 2 or any(not isinstance(s, str) or not s for s in suppliers):
        return ("INSUFFICIENT_QUALIFIED_PATHS",)
    if len(set(suppliers)) < 2:
        return ("DUPLICATE_SUPPLIER_ID",)
    roots: List[set[str]] = []
    for path in paths:
        raw = path.get("upstream_roots")
        if not isinstance(raw, list) or not raw or any(not isinstance(x, str) or not x for x in raw):
            return ("INDEPENDENCE_EVIDENCE_INCOMPLETE",)
        roots.append(set(raw))
    shared: set[str] = set()
    for left, right in combinations(roots, 2):
        shared.update(left.intersection(right))
    return tuple(sorted(shared))


def audit_resilience_alternatives(graph: Mapping[str, Any], target: str) -> Dict[str, Any]:
    shared_roots = _node_disjoint_alternative_roots(graph, target)
    if shared_roots == ("INSUFFICIENT_QUALIFIED_PATHS",):
        return {"target": target, "independent_alternatives": False,
                "blockers": ["INSUFFICIENT_QUALIFIED_PATHS"]}
    if shared_roots == ("DUPLICATE_SUPPLIER_ID",):
        return {"target": target, "independent_alternatives": False,
                "blockers": ["DUPLICATE_SUPPLIER_ID"]}
    if shared_roots == ("INDEPENDENCE_EVIDENCE_INCOMPLETE",):
        return {"target": target, "independent_alternatives": None,
                "blockers": ["INDEPENDENCE_EVIDENCE_INCOMPLETE"]}
    if shared_roots:
        return {"target": target, "independent_alternatives": False,
                "blockers": ["SHARED_UPSTREAM_CUT_SET"], "shared_roots": list(shared_roots)}
    return {"target": target, "independent_alternatives": True, "blockers": []}


def evaluate_corpus(cases: Iterable[Mapping[str, Any]]) -> List[Dict[str, Any]]:
    return [evaluate_case(case).to_dict() for case in cases]
