#!/usr/bin/env python3
"""Validate and compose fixed, privacy-preserving regional DTN service offers.

This is a bounded reference validator, not SABR/CGR/ION IRF, a capacity ledger,
a resource booking service, or a cryptographic verifier. It hands booking to
existing owner-side booking interfaces and only validates their receipts.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping, Sequence
import hashlib
import json

import jsonschema


class FederationError(ValueError):
    """The candidate route or one of its offers is ineligible or malformed."""


class BookingReceiptError(ValueError):
    """An owner-side booking receipt is conflicting or mis-scoped."""


ROOT = Path(__file__).resolve().parents[1]
OFFER_SCHEMA_PATH = ROOT / "regional_offer.schema.json"
REQUEST_SCHEMA_PATH = ROOT / "route_request.schema.json"
BOOKING_SCHEMA_PATH = ROOT / "booking_receipt.schema.json"


def load_json(path: Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise FederationError(f"cannot_read_json:{path.name}:{exc}") from exc


def canonical_bytes(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def digest(value: Any) -> str:
    return hashlib.sha256(canonical_bytes(value)).hexdigest()


def without_key(value: Mapping[str, Any], key: str) -> dict[str, Any]:
    return {k: v for k, v in value.items() if k != key}


def plan_body(offer: Mapping[str, Any]) -> dict[str, Any]:
    return without_key(offer["plan"], "commitment_digest")


def offer_scope(offer: Mapping[str, Any]) -> dict[str, Any]:
    """The exact offer scope carried by the issuer's evidence envelope."""
    return {
        "offer_id": offer["offer_id"],
        "operator_id": offer["operator_id"],
        "segment_kind": offer["segment_kind"],
        "source_region": offer["source_region"],
        "destination_region": offer["destination_region"],
        "source_boundary": offer["source_boundary"],
        "destination_boundary": offer["destination_boundary"],
        "plan_commitment_digest": offer["plan"]["commitment_digest"],
        "service": offer["service"],
        "resource": offer["resource"],
        "bridge_authority": offer["bridge_authority"],
        "failure_domain": offer["failure_domain"],
        "cost": offer["cost"],
    }


_VALIDATOR_CACHE: dict[Path, jsonschema.Draft202012Validator] = {}


def validate_schema(instance: Any, schema_path: Path) -> None:
    try:
        validator = _VALIDATOR_CACHE.get(schema_path)
        if validator is None:
            schema = load_json(schema_path)
            jsonschema.Draft202012Validator.check_schema(schema)
            validator = jsonschema.Draft202012Validator(schema)
            _VALIDATOR_CACHE[schema_path] = validator
        errors = sorted(validator.iter_errors(instance), key=lambda e: list(e.absolute_path))
        if errors:
            exc = errors[0]
            path = "/".join(str(x) for x in exc.absolute_path)
            raise FederationError(f"schema_validation_failed:{path}:{exc.message}")
    except jsonschema.SchemaError as exc:
        raise FederationError(f"schema_invalid:{schema_path.name}:{exc.message}") from exc


def _require_int(value: Any, name: str, minimum: int = 0) -> int:
    if type(value) is not int or value < minimum:
        raise FederationError(f"invalid_integer:{name}")
    return value


def validate_offer(offer: Mapping[str, Any], *, now_ns: int, evidence_now_unix_s: int) -> None:
    validate_schema(offer, OFFER_SCHEMA_PATH)
    if offer["evidence"]["issuer_id"] != offer["operator_id"]:
        raise FederationError("offer_issuer_operator_mismatch")

    p = offer["plan"]
    s = offer["service"]
    ev = offer["evidence"]
    if p["generated_at_ns"] > now_ns:
        raise FederationError("plan_generated_in_future")
    if p["expires_at_ns"] <= now_ns or p["expires_at_ns"] <= p["generated_at_ns"]:
        raise FederationError("plan_expired_or_invalid")
    if digest(plan_body(offer)) != p["commitment_digest"]:
        raise FederationError("plan_commitment_digest_mismatch")
    if s["window_start_ns"] < p["generated_at_ns"] or s["window_end_ns"] > p["expires_at_ns"]:
        raise FederationError("service_window_outside_plan_validity")
    if s["window_end_ns"] <= s["window_start_ns"]:
        raise FederationError("invalid_service_window")
    if s["max_volume_bytes"] > (s["data_rate_bps"] * (s["window_end_ns"] - s["window_start_ns"])) // 8_000_000_000:
        raise FederationError("offer_volume_exceeds_rate_times_window")
    if ev["observed_at_unix_s"] > evidence_now_unix_s:
        raise FederationError("evidence_observed_in_future")
    if ev["expires_at_unix_s"] <= evidence_now_unix_s or ev["expires_at_unix_s"] <= ev["observed_at_unix_s"]:
        raise FederationError("evidence_expired_or_invalid")
    expected_scope_digest = digest(offer_scope(offer))
    if expected_scope_digest != ev["scope_digest"]:
        raise FederationError("offer_evidence_scope_digest_mismatch")
    if digest({"scope": offer_scope(offer), "offer": offer["offer_id"]}) != ev["payload_digest"]:
        raise FederationError("offer_evidence_payload_digest_mismatch")
    if digest(without_key(offer, "offer_digest")) != offer["offer_digest"]:
        raise FederationError("offer_digest_mismatch")

    if offer["segment_kind"] == "regional_transit":
        if offer["source_region"] != offer["destination_region"]:
            raise FederationError("regional_transit_region_mismatch")
        if offer["bridge_authority"] is not None:
            raise FederationError("regional_transit_must_not_carry_bridge_authority")
    elif offer["segment_kind"] == "passageway":
        auth = offer["bridge_authority"]
        if offer["source_region"] == offer["destination_region"]:
            raise FederationError("passageway_must_cross_regions")
        if auth["bridge_operator_id"] != offer["operator_id"]:
            raise FederationError("bridge_authority_operator_mismatch")
        if auth["valid_until_unix_s"] <= evidence_now_unix_s:
            raise FederationError("bridge_authority_expired")
        auth_evidence = auth["evidence"]
        auth_scope = {
            "offer_id": offer["offer_id"],
            "bridge_operator_id": auth["bridge_operator_id"],
            "source_region": offer["source_region"],
            "destination_region": offer["destination_region"],
            "membership_epoch": auth["membership_epoch"],
            "authorization_id": auth["authorization_id"],
            "valid_until_unix_s": auth["valid_until_unix_s"],
        }
        if auth_evidence["issuer_id"] != auth["bridge_operator_id"]:
            raise FederationError("bridge_authorization_issuer_mismatch")
        if digest(auth_scope) != auth_evidence["scope_digest"]:
            raise FederationError("bridge_authorization_scope_digest_mismatch")
        if digest({"scope": auth_scope, "decision": "authorized"}) != auth_evidence["payload_digest"]:
            raise FederationError("bridge_authorization_payload_digest_mismatch")
        if auth_evidence["observed_at_unix_s"] > evidence_now_unix_s:
            raise FederationError("bridge_authorization_observed_in_future")
        if auth_evidence["expires_at_unix_s"] <= evidence_now_unix_s:
            raise FederationError("bridge_authorization_evidence_expired")
        if auth["valid_until_unix_s"] > auth_evidence["expires_at_unix_s"]:
            raise FederationError("bridge_authorization_outlives_its_evidence")

    fd = offer["failure_domain"]
    if fd["claim_state"] == "unknown" and fd["inventory_evidence_digest"] is not None:
        raise FederationError("unknown_failure_domain_must_not_carry_a_positive_inventory_commitment")
    if fd["claim_state"] != "unknown" and fd["inventory_evidence_digest"] is None:
        raise FederationError("failure_domain_claim_missing_inventory_commitment")


def _offer_map(offers: Sequence[Mapping[str, Any]]) -> dict[str, Mapping[str, Any]]:
    result: dict[str, Mapping[str, Any]] = {}
    for offer in offers:
        offer_id = offer.get("offer_id")
        if not isinstance(offer_id, str) or not offer_id:
            raise FederationError("offer_id_missing")
        if offer_id in result:
            raise FederationError("duplicate_offer_id")
        result[offer_id] = offer
    return result


def compose_route(request: Mapping[str, Any]) -> dict[str, Any]:
    """Validate a fixed sequence and calculate a conservative candidate route.

    Output is ELIGIBLE_FOR_OWNER_BOOKING only. It does not reserve capacity,
    activate a gateway, forward a bundle, or establish delivery.
    """
    validate_schema(request, REQUEST_SCHEMA_PATH)
    now_ns = _require_int(request["now_ns"], "now_ns")
    evidence_now = _require_int(request["evidence_now_unix_s"], "evidence_now_unix_s")
    earliest = _require_int(request["earliest_departure_ns"], "earliest_departure_ns")
    deadline = _require_int(request["deadline_ns"], "deadline_ns", 1)
    payload = _require_int(request["payload_bytes"], "payload_bytes", 1)
    if earliest < now_ns or deadline <= earliest:
        raise FederationError("invalid_route_time_bounds")

    offers = _offer_map(request["offers"])
    selected_ids = request["offer_ids"]
    if any(offer_id not in offers for offer_id in selected_ids):
        raise FederationError("route_references_unknown_offer")
    selected = [offers[offer_id] for offer_id in selected_ids]
    for offer in selected:
        validate_offer(offer, now_ns=now_ns, evidence_now_unix_s=evidence_now)
        if offer["plan"]["time_scale"] != request["time_scale"]:
            raise FederationError("time_scale_mismatch_requires_explicit_conversion_adapter")
        if offer["service"]["schedule_class"] != "scheduled":
            raise FederationError("non_scheduled_contact_requires_probabilistic_or_opportunistic_adapter")
        if payload > offer["service"]["max_volume_bytes"]:
            raise FederationError(f"payload_exceeds_offer_volume:{offer['offer_id']}")

    offer_plan_digests: dict[str, str] = {}
    currencies: set[str] = set()
    current_region = selected[0]["source_region"]
    current_boundary = selected[0]["source_boundary"]
    current_time = earliest
    first_departure: int | None = None
    total_uncertainty = 0
    total_price = 0
    total_energy = 0
    total_bytes_forwarded = 0
    total_relay_burden = 0
    max_metadata_exposure = 0

    for offer in selected:
        if offer["source_region"] != current_region:
            raise FederationError(f"region_discontinuity:{offer['offer_id']}")
        if offer["source_boundary"] != current_boundary:
            raise FederationError(f"boundary_discontinuity:{offer['offer_id']}")
        commitment = offer["plan"]["commitment_digest"]
        offer_plan_digests[offer["offer_id"]] = commitment

        plan = offer["plan"]
        service = offer["service"]
        clock_margin = plan["clock_error_bound_ns"]
        safe_start = service["window_start_ns"] + clock_margin
        safe_end = service["window_end_ns"] - clock_margin
        depart = max(current_time, safe_start)
        serialization_ns = (payload * 8 * 1_000_000_000 + service["data_rate_bps"] - 1) // service["data_rate_bps"]
        if depart + serialization_ns > safe_end:
            raise FederationError(f"payload_does_not_fit_safe_service_window:{offer['offer_id']}")
        arrival = (depart + serialization_ns + service["fixed_transit_ns"]
                   + service["transit_uncertainty_ns"] + service["owlt_uncertainty_ns"])
        if first_departure is None:
            first_departure = depart
        current_time = arrival
        current_region = offer["destination_region"]
        current_boundary = offer["destination_boundary"]

        cost = offer["cost"]
        currencies.add(cost["currency"])
        total_price += cost["amount_minor_units"]
        total_energy += cost["energy_mwh"]
        total_relay_burden += cost["relay_burden_units"]
        max_metadata_exposure = max(max_metadata_exposure, cost["metadata_exposure_rank"])
        total_bytes_forwarded += payload
        total_uncertainty += service["transit_uncertainty_ns"] + service["owlt_uncertainty_ns"] + clock_margin

    if len(currencies) != 1:
        raise FederationError("incomparable_cost_currencies")
    expected_manifest = {offer_id: offer_plan_digests[offer_id] for offer_id in selected_ids}
    if request["offer_plan_digests"] != expected_manifest:
        raise FederationError("offer_plan_digest_manifest_mismatch")
    if current_time > deadline:
        raise FederationError("candidate_route_misses_deadline")

    metrics = {
        "predicted_arrival_ns": current_time,
        "total_uncertainty_ns": total_uncertainty,
        "currency": next(iter(currencies)),
        "amount_minor_units": total_price,
        "energy_mwh": total_energy,
        "bytes_forwarded": total_bytes_forwarded,
        "metadata_exposure_rank": max_metadata_exposure,
        "relay_burden_units": total_relay_burden,
    }
    route_subject = {
        "request_id": request["request_id"],
        "transaction_id": request["transaction_id"],
        "offer_ids": selected_ids,
        "offer_digests": [offer["offer_digest"] for offer in selected],
        "offer_plan_digests": expected_manifest,
        "payload_bytes": payload,
        "time_scale": request["time_scale"],
        "metrics": metrics,
    }
    return {
        "schema_version": "lcf.regional-dtn-route-candidate.v0.1",
        "status": "ELIGIBLE_FOR_OWNER_BOOKING",
        "route_id": digest(route_subject),
        "request_id": request["request_id"],
        "transaction_id": request["transaction_id"],
        "offer_ids": list(selected_ids),
        "offer_plan_digests": expected_manifest,
        "payload_bytes": payload,
        "time_scale": request["time_scale"],
        "predicted_departure_ns": first_departure,
        "predicted_arrival_ns": current_time,
        "metrics": metrics,
        "diversity_assurance": "UNKNOWN_NOT_ESTABLISHED_BY_ROUTE_OFFER_COMPOSITION",
        "claim_limit": "candidate_only_no_owner_booking_no_activation_no_forwarding_no_delivery",
    }


def dominates(a: Mapping[str, Any], b: Mapping[str, Any]) -> bool:
    """True when a is no worse on all cost metrics and strictly better on one."""
    if a["currency"] != b["currency"]:
        raise FederationError("cannot_compare_different_currencies")
    keys = ("predicted_arrival_ns", "total_uncertainty_ns", "amount_minor_units",
            "energy_mwh", "bytes_forwarded", "metadata_exposure_rank", "relay_burden_units")
    no_worse = all(a[k] <= b[k] for k in keys)
    strictly_better = any(a[k] < b[k] for k in keys)
    return no_worse and strictly_better


def pareto_frontier(candidates: Sequence[Mapping[str, Any]]) -> list[Mapping[str, Any]]:
    """Return the exact non-dominated set using an incremental skyline.

    Sorting by arrival time means a later candidate cannot strictly dominate an
    earlier one on the first metric. Each new candidate is compared only with
    the current frontier; candidates it dominates are removed. This preserves
    the exhaustive Pareto definition while avoiding comparisons against points
    already known to be dominated. Worst-case complexity remains quadratic
    when every point is non-dominated.
    """
    eligible = [c for c in candidates if c.get("status") == "ELIGIBLE_FOR_OWNER_BOOKING"]
    currencies = {c["metrics"]["currency"] for c in eligible}
    if len(currencies) > 1:
        raise FederationError("cannot_rank_candidates_with_different_currencies")
    # Tiny sets use the exhaustive implementation because the simple loop has
    # lower constant overhead than sorting and maintaining a skyline.
    if len(eligible) <= 8:
        return sorted(
            [candidate for candidate in eligible
             if not any(other is not candidate and dominates(other["metrics"], candidate["metrics"])
                        for other in eligible)],
            key=lambda c: c["route_id"],
        )
    ordered = sorted(eligible, key=lambda c: (c["metrics"]["predicted_arrival_ns"], c["route_id"]))
    frontier: list[Mapping[str, Any]] = []
    for candidate in ordered:
        metrics = candidate["metrics"]
        if any(dominates(existing["metrics"], metrics) for existing in frontier):
            continue
        frontier = [existing for existing in frontier
                    if not dominates(metrics, existing["metrics"])]
        frontier.append(candidate)
    return sorted(frontier, key=lambda c: c["route_id"])


def booking_receipt_digest(receipt: Mapping[str, Any]) -> str:
    return digest(without_key(receipt, "receipt_digest"))


def evaluate_booking_receipts(candidate: Mapping[str, Any], request: Mapping[str, Any],
                              receipts: Sequence[Mapping[str, Any]], *, now_ns: int,
                              now_unix_s: int) -> dict[str, Any]:
    """Verify structural binding of owner receipts; signature verification is external.

    Capacity and CAS remain owned by the resource owner. This function never
    creates holds, releases them, or interprets timeout as a rejection.
    """
    if candidate.get("status") != "ELIGIBLE_FOR_OWNER_BOOKING":
        raise BookingReceiptError("booking_requires_eligible_candidate")
    if type(now_ns) is not int or type(now_unix_s) is not int:
        raise BookingReceiptError("booking_evaluation_time_must_be_integer")
    if candidate.get("request_id") != request.get("request_id") or candidate.get("transaction_id") != request.get("transaction_id"):
        raise BookingReceiptError("candidate_request_or_transaction_binding_mismatch")
    if now_ns > candidate["predicted_departure_ns"]:
        raise BookingReceiptError("candidate_departure_time_elapsed_replan_required")
    if now_ns > request["now_ns"] or now_unix_s > request["evidence_now_unix_s"]:
        # Revalidate the exact candidate at reconciliation time. If the
        # projection has changed or is no longer feasible, prior owner
        # receipts do not authorize the new route.
        refreshed_request = dict(request)
        refreshed_request["now_ns"] = now_ns
        refreshed_request["evidence_now_unix_s"] = now_unix_s
        try:
            refreshed_candidate = compose_route(refreshed_request)
        except FederationError as exc:
            raise BookingReceiptError(f"candidate_stale_or_no_longer_feasible:{exc}") from exc
        if refreshed_candidate["route_id"] != candidate.get("route_id"):
            raise BookingReceiptError("candidate_changed_at_booking_reconciliation_replan_required")
    else:
        if compose_route(request)["route_id"] != candidate.get("route_id"):
            raise BookingReceiptError("candidate_route_id_does_not_match_request")
    by_offer = {offer["offer_id"]: offer for offer in request["offers"]}
    for offer_id in candidate["offer_ids"]:
        offer = by_offer.get(offer_id)
        if offer is None:
            raise BookingReceiptError("candidate_offer_missing_from_request")
        try:
            validate_offer(offer, now_ns=now_ns, evidence_now_unix_s=now_unix_s)
        except FederationError as exc:
            raise BookingReceiptError(f"candidate_offer_stale_or_invalid:{exc}") from exc
    for receipt in receipts:
        try:
            validate_schema(receipt, BOOKING_SCHEMA_PATH)
        except FederationError as exc:
            raise BookingReceiptError(f"booking_receipt_schema_invalid:{exc}") from exc
    receipt_offer_ids = [receipt["offer_id"] for receipt in receipts]
    receipt_ids = [receipt["receipt_id"] for receipt in receipts]
    if len(receipt_offer_ids) != len(set(receipt_offer_ids)):
        raise BookingReceiptError("duplicate_booking_receipt_for_offer")
    if len(receipt_ids) != len(set(receipt_ids)):
        raise BookingReceiptError("duplicate_booking_receipt_id")
    for receipt in receipts:
        offer = by_offer.get(receipt["offer_id"])
        if offer is None or receipt["offer_id"] not in candidate["offer_ids"]:
            raise BookingReceiptError("booking_receipt_unknown_offer")
        if receipt["transaction_id"] != candidate["transaction_id"]:
            raise BookingReceiptError("booking_receipt_transaction_mismatch")
        if receipt["route_id"] != candidate["route_id"]:
            raise BookingReceiptError("booking_receipt_route_id_mismatch")
        if receipt["offer_digest"] != offer["offer_digest"]:
            raise BookingReceiptError("booking_receipt_offer_digest_mismatch")
        if (receipt["owner_id"] != offer["resource"]["owner_id"]
                or receipt["resource_id"] != offer["resource"]["resource_id"]
                or receipt["resource_revision"] != offer["resource"]["revision"]):
            raise BookingReceiptError("booking_receipt_owner_resource_revision_mismatch")
        if receipt["observed_at_unix_s"] > now_unix_s or receipt["expires_at_unix_s"] <= now_unix_s:
            raise BookingReceiptError("booking_receipt_future_or_expired")
        if receipt["time_scale"] != offer["plan"]["time_scale"]:
            raise BookingReceiptError("booking_receipt_time_scale_mismatch")
        if receipt["hold_valid_until_ns"] < offer["service"]["window_end_ns"]:
            raise BookingReceiptError("booking_receipt_hold_expires_before_service_window")
        if receipt["expires_at_unix_s"] <= receipt["observed_at_unix_s"]:
            raise BookingReceiptError("booking_receipt_invalid_validity_window")
        if booking_receipt_digest(receipt) != receipt["receipt_digest"]:
            raise BookingReceiptError("booking_receipt_digest_mismatch")

    states = {receipt["offer_id"]: receipt["state"] for receipt in receipts}
    missing = [offer_id for offer_id in candidate["offer_ids"] if offer_id not in states]
    held = [offer_id for offer_id, state in states.items() if state == "held"]
    rejected = [offer_id for offer_id, state in states.items() if state == "rejected"]
    expired = [offer_id for offer_id, state in states.items() if state == "expired"]
    unknown = [offer_id for offer_id, state in states.items() if state == "unknown"]
    if not receipts:
        status = "AWAITING_OWNER_BOOKING"
    elif not held and not unknown and not missing and expired and not rejected:
        status = "BOOKING_EXPIRED"
    elif not held and not unknown and not missing and rejected and not expired:
        status = "BOOKING_REJECTED"
    elif not held and not unknown and not missing:
        status = "BOOKING_REJECTED_OR_EXPIRED"
    elif missing or unknown:
        status = "UNKNOWN_REQUIRES_RECONCILIATION" if held else "BOOKING_INCOMPLETE_OR_UNKNOWN"
    elif rejected and held:
        status = "PARTIAL_HOLD_REQUIRES_RECONCILIATION"
    elif len(held) == len(candidate["offer_ids"]):
        status = "HELD_NOT_ARMED"
    else:
        status = "BOOKING_INCOMPLETE_OR_UNKNOWN"
    return {
        "status": status,
        "held_offer_ids": [offer_id for offer_id in candidate["offer_ids"] if offer_id in held],
        "rejected_offer_ids": [offer_id for offer_id in candidate["offer_ids"] if offer_id in rejected],
        "expired_offer_ids": [offer_id for offer_id in candidate["offer_ids"] if offer_id in expired],
        "unknown_offer_ids": [offer_id for offer_id in candidate["offer_ids"] if offer_id in unknown],
        "missing_receipt_offer_ids": missing,
        "claim_limit": "owner_receipt_state_only_not_armed_not_forwarding_not_delivered",
    }
