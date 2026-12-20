#!/usr/bin/env python3
"""Run the synthetic route composition and partial-booking illustration."""
from __future__ import annotations

import json
from pathlib import Path

from regional_federation import load_json, compose_route, evaluate_booking_receipts

ROOT = Path(__file__).resolve().parents[1]
request = load_json(ROOT / "fixtures" / "route_request.synthetic.json")
receipts = load_json(ROOT / "fixtures" / "booking_receipts.partial.synthetic.json")
route = compose_route(request)
booking = evaluate_booking_receipts(
    route, request, receipts,
    now_ns=request["now_ns"],
    now_unix_s=request["evidence_now_unix_s"],
)
result = {
    "profile": "LCF-REGIONAL-DTN-FEDERATION-V0.1",
    "qualification_class": "SYNTHETIC_REFERENCE_FIXTURE",
    "route_candidate": route,
    "booking_reconciliation": booking,
    "claim_ceiling": [
        "route composition does not reserve owner resources",
        "owner hold receipts are structurally bound but cryptographic signature verification is delegated",
        "held does not mean armed, activated, forwarding, or delivered",
        "route offer composition does not establish physical path independence",
        "no ION/SABR/BPv7 wire protocol or router is implemented here",
    ],
}
out = ROOT / "reports" / "synthetic-evaluation-v0.1.json"
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
print(json.dumps({
    "route_status": route["status"],
    "predicted_arrival_ns": route["predicted_arrival_ns"],
    "metrics": route["metrics"],
    "booking_status": booking["status"],
    "held_offer_ids": booking["held_offer_ids"],
    "rejected_offer_ids": booking["rejected_offer_ids"],
    "missing_receipt_offer_ids": booking["missing_receipt_offer_ids"],
}, indent=2, sort_keys=True))
