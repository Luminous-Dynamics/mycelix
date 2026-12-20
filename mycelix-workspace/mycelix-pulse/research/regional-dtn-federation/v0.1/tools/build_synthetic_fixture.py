#!/usr/bin/env python3
"""Deterministically build the checked-in synthetic three-region example."""
from __future__ import annotations
import hashlib, json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from regional_federation import compose_route
NOW_NS = 1_800_000_000_000_000_000
EVIDENCE_NOW = 1_800_000_000


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()


def sha(value):
    return hashlib.sha256(canonical(value)).hexdigest()


def add_offer(*, offer_id, operator, kind, src_region, dst_region, src_boundary, dst_boundary,
              profile, start_s, end_s, rate, volume, transit_s, uncertainty_s, price, energy,
              exposure, relay, resource_id, resource_revision, bridge=None):
    plan = {
        "profile": profile,
        "implementation_revision": "synthetic-pinned-source-revision-001",
        "revision": 3,
        "generated_at_ns": NOW_NS,
        "expires_at_ns": NOW_NS + 3_600_000_000_000,
        "time_scale": "TAI",
        "clock_error_bound_ns": 1_000_000,
    }
    plan["commitment_digest"] = sha(plan)
    service = {
        "service_id": f"service-{offer_id}",
        "schedule_class": "scheduled",
        "window_start_ns": NOW_NS + start_s * 1_000_000_000,
        "window_end_ns": NOW_NS + end_s * 1_000_000_000,
        "data_rate_bps": rate,
        "max_volume_bytes": volume,
        "fixed_transit_ns": transit_s * 1_000_000_000,
        "transit_uncertainty_ns": uncertainty_s * 1_000_000_000,
        "owlt_uncertainty_ns": 100_000_000,
    }
    resource = {
        "resource_id": resource_id,
        "owner_id": operator,
        "revision": resource_revision,
        "unit": "bytes",
        "booking_profile": "mycelix-resource-booking-v1",
    }
    bridge_auth = None
    if bridge is not None:
        bridge_scope = {
            "offer_id": offer_id,
            "bridge_operator_id": operator,
            "source_region": src_region,
            "destination_region": dst_region,
            "membership_epoch": bridge["membership_epoch"],
            "authorization_id": bridge["authorization_id"],
            "valid_until_unix_s": bridge["valid_until_unix_s"],
        }
        bridge_auth = {
            "bridge_operator_id": operator,
            **bridge,
            "evidence": {
                "claim_type": "bridge_authorization",
                "evidence_id": f"evidence-{offer_id}-bridge",
                "issuer_id": operator,
                "scope_digest": sha(bridge_scope),
                "payload_digest": sha({"scope": bridge_scope, "decision": "authorized"}),
                "observed_at_unix_s": EVIDENCE_NOW - 2,
                "expires_at_unix_s": EVIDENCE_NOW + 900,
                "signature_ref": f"signature-ref:{offer_id}:bridge",
                "verifier_profile": "mycelix-bridge-authority-v0.1",
            },
        }
    failure_domain = {"claim_state": "unknown", "inventory_evidence_digest": None}
    cost = {
        "currency": "USD",
        "amount_minor_units": price,
        "energy_mwh": energy,
        "metadata_exposure_rank": exposure,
        "relay_burden_units": relay,
    }
    body = {
        "schema_version": "lcf.regional-dtn-offer.v0.1",
        "offer_id": offer_id,
        "operator_id": operator,
        "segment_kind": kind,
        "source_region": src_region,
        "destination_region": dst_region,
        "source_boundary": src_boundary,
        "destination_boundary": dst_boundary,
        "plan": plan,
        "service": service,
        "resource": resource,
        "bridge_authority": bridge_auth,
        "failure_domain": failure_domain,
        "cost": cost,
    }
    scope = {
        "offer_id": offer_id,
        "operator_id": operator,
        "segment_kind": kind,
        "source_region": src_region,
        "destination_region": dst_region,
        "source_boundary": src_boundary,
        "destination_boundary": dst_boundary,
        "plan_commitment_digest": plan["commitment_digest"],
        "service": service,
        "resource": resource,
        "bridge_authority": bridge_auth,
        "failure_domain": failure_domain,
        "cost": cost,
    }
    body["evidence"] = {
        "claim_type": "regional_route_offer",
        "evidence_id": f"evidence-{offer_id}",
        "issuer_id": operator,
        "scope_digest": sha(scope),
        "payload_digest": sha({"scope": scope, "offer": offer_id}),
        "observed_at_unix_s": EVIDENCE_NOW - 2,
        "expires_at_unix_s": EVIDENCE_NOW + 900,
        "signature_ref": f"signature-ref:{offer_id}",
        "verifier_profile": "mycelix-regional-offer-v0.1",
    }
    body["offer_digest"] = sha(body)
    return body


offers = [
    add_offer(
        offer_id="offer-a-local", operator="operator-a", kind="regional_transit",
        src_region="region-a", dst_region="region-a", src_boundary="ingress-a",
        dst_boundary="passage-a", profile="ccsds_sabr", start_s=2, end_s=20,
        rate=100_000_000, volume=20_000_000, transit_s=1, uncertainty_s=1,
        price=240, energy=50, exposure=1, relay=2, resource_id="resource-a-01", resource_revision=7,
    ),
    add_offer(
        offer_id="offer-ab-bridge", operator="bridge-operator-ab", kind="passageway",
        src_region="region-a", dst_region="region-b", src_boundary="passage-a",
        dst_boundary="passage-b", profile="ion_irf", start_s=6, end_s=35,
        rate=50_000_000, volume=12_000_000, transit_s=3, uncertainty_s=2,
        price=400, energy=120, exposure=2, relay=4, resource_id="bridge-ab-01", resource_revision=12,
        bridge={"membership_epoch": 9, "authorization_id": "bridge-membership-9", "valid_until_unix_s": EVIDENCE_NOW + 600},
    ),
    add_offer(
        offer_id="offer-b-local", operator="operator-b", kind="regional_transit",
        src_region="region-b", dst_region="region-b", src_boundary="passage-b",
        dst_boundary="destination-b", profile="ccsds_sabr", start_s=14, end_s=50,
        rate=80_000_000, volume=16_000_000, transit_s=2, uncertainty_s=1,
        price=180, energy=65, exposure=1, relay=2, resource_id="resource-b-02", resource_revision=4,
    ),
]
request = {
    "schema_version": "lcf.regional-dtn-route-request.v0.1",
    "request_id": "request-synthetic-clinic-001",
    "transaction_id": "transaction-synthetic-clinic-001",
    "time_scale": "TAI",
    "now_ns": NOW_NS + 1_000_000_000,
    "evidence_now_unix_s": EVIDENCE_NOW,
    "earliest_departure_ns": NOW_NS + 1_500_000_000,
    "deadline_ns": NOW_NS + 45_000_000_000,
    "payload_bytes": 1_000_000,
    "offer_ids": [o["offer_id"] for o in offers],
    "offers": offers,
    "offer_plan_digests": {o["offer_id"]: o["plan"]["commitment_digest"] for o in offers},
}
(ROOT / "fixtures" / "route_request.synthetic.json").write_text(
    json.dumps(request, indent=2, sort_keys=True) + "\n", encoding="utf-8"
)

# Illustrates partial booking: one owner holds, a second rejects, and a third
# has not replied. The expected result is UNKNOWN_REQUIRES_RECONCILIATION.
route_candidate = compose_route(request)


def receipt(offer, state, receipt_id):
    base = {
        "schema_version": "lcf.regional-dtn-booking-receipt.v0.1",
        "receipt_id": receipt_id,
        "transaction_id": request["transaction_id"],
        "route_id": route_candidate["route_id"],
        "offer_id": offer["offer_id"],
        "offer_digest": offer["offer_digest"],
        "owner_id": offer["resource"]["owner_id"],
        "resource_id": offer["resource"]["resource_id"],
        "resource_revision": offer["resource"]["revision"],
        "time_scale": offer["plan"]["time_scale"],
        "hold_valid_until_ns": offer["service"]["window_end_ns"],
        "state": state,
        "observed_at_unix_s": EVIDENCE_NOW - 1,
        "expires_at_unix_s": EVIDENCE_NOW + 300,
        "signature_ref": f"signature-ref:{receipt_id}",
        "verifier_profile": "mycelix-owner-booking-v0.1",
    }
    base["receipt_digest"] = sha(base)
    return base


receipts = [
    receipt(offers[0], "held", "receipt-held-a"),
    receipt(offers[1], "rejected", "receipt-rejected-ab"),
]
(ROOT / "fixtures" / "booking_receipts.partial.synthetic.json").write_text(
    json.dumps(receipts, indent=2, sort_keys=True) + "\n", encoding="utf-8"
)
