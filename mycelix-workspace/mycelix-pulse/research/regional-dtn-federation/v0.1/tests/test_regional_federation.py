from __future__ import annotations

import copy
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from regional_federation import (  # noqa: E402
    BookingReceiptError,
    FederationError,
    booking_receipt_digest,
    compose_route,
    digest,
    evaluate_booking_receipts,
    load_json,
    offer_scope,
    pareto_frontier,
    validate_offer,
    validate_schema,
    OFFER_SCHEMA_PATH,
    REQUEST_SCHEMA_PATH,
    BOOKING_SCHEMA_PATH,
)

FIXTURE = ROOT / "fixtures" / "route_request.synthetic.json"
PARTIAL_RECEIPTS = ROOT / "fixtures" / "booking_receipts.partial.synthetic.json"


def base_request():
    return load_json(FIXTURE)


def reseal_offer(offer: dict) -> dict:
    """Update commitments after an intentional semantic mutation in a test."""
    offer["plan"]["commitment_digest"] = digest({k: v for k, v in offer["plan"].items() if k != "commitment_digest"})
    auth = offer.get("bridge_authority")
    if auth is not None:
        auth_scope = {
            "offer_id": offer["offer_id"],
            "bridge_operator_id": auth["bridge_operator_id"],
            "source_region": offer["source_region"],
            "destination_region": offer["destination_region"],
            "membership_epoch": auth["membership_epoch"],
            "authorization_id": auth["authorization_id"],
            "valid_until_unix_s": auth["valid_until_unix_s"],
        }
        auth["evidence"]["scope_digest"] = digest(auth_scope)
        auth["evidence"]["payload_digest"] = digest({"scope": auth_scope, "decision": "authorized"})
    offer["evidence"]["scope_digest"] = digest(offer_scope(offer))
    offer["evidence"]["payload_digest"] = digest({"scope": offer_scope(offer), "offer": offer["offer_id"]})
    offer["offer_digest"] = digest({k: v for k, v in offer.items() if k != "offer_digest"})
    return offer


def reseal_request(request: dict) -> dict:
    request["offer_plan_digests"] = {
        offer["offer_id"]: offer["plan"]["commitment_digest"]
        for offer_id in request["offer_ids"]
        for offer in request["offers"] if offer["offer_id"] == offer_id
    }
    return request


def make_receipt(offer: dict, request: dict, state: str, receipt_id: str, route_id: str | None = None) -> dict:
    route_id = route_id or compose_route(request)["route_id"]
    receipt = {
        "schema_version": "lcf.regional-dtn-booking-receipt.v0.1",
        "receipt_id": receipt_id,
        "transaction_id": request["transaction_id"],
        "route_id": route_id,
        "offer_id": offer["offer_id"],
        "offer_digest": offer["offer_digest"],
        "owner_id": offer["resource"]["owner_id"],
        "resource_id": offer["resource"]["resource_id"],
        "resource_revision": offer["resource"]["revision"],
        "time_scale": offer["plan"]["time_scale"],
        "hold_valid_until_ns": offer["service"]["window_end_ns"],
        "state": state,
        "observed_at_unix_s": request["evidence_now_unix_s"] - 1,
        "expires_at_unix_s": request["evidence_now_unix_s"] + 300,
        "signature_ref": f"signature:{receipt_id}",
        "verifier_profile": "test-owner-booking-verifier-v0.1",
    }
    receipt["receipt_digest"] = booking_receipt_digest(receipt)
    return receipt


class SchemaTests(unittest.TestCase):
    def test_all_draft_2020_12_schemas_are_valid(self):
        import jsonschema
        for schema_path in (OFFER_SCHEMA_PATH, REQUEST_SCHEMA_PATH, BOOKING_SCHEMA_PATH):
            schema = load_json(schema_path)
            jsonschema.Draft202012Validator.check_schema(schema)

    def test_synthetic_request_validates_against_schema(self):
        request = base_request()
        validate_schema(request, REQUEST_SCHEMA_PATH)
        for offer in request["offers"]:
            validate_schema(offer, OFFER_SCHEMA_PATH)

    def test_booking_receipt_fixture_validates_against_schema(self):
        for receipt in load_json(PARTIAL_RECEIPTS):
            validate_schema(receipt, BOOKING_SCHEMA_PATH)

    def test_unknown_offer_field_is_rejected(self):
        offer = copy.deepcopy(base_request()["offers"][0])
        offer["unreviewed_override"] = True
        with self.assertRaises(FederationError):
            validate_schema(offer, OFFER_SCHEMA_PATH)


class OfferValidationTests(unittest.TestCase):
    def test_all_three_synthetic_offers_are_admissible(self):
        request = base_request()
        for offer in request["offers"]:
            validate_offer(offer, now_ns=request["now_ns"],
                           evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_offer_digest_tampering_is_detected(self):
        request = base_request()
        offer = request["offers"][0]
        offer["evidence"]["signature_ref"] = "signature-ref:tampered"
        with self.assertRaisesRegex(FederationError, "offer_digest_mismatch"):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_plan_digest_tampering_is_detected(self):
        request = base_request()
        offer = request["offers"][0]
        offer["plan"]["revision"] += 1
        with self.assertRaisesRegex(FederationError, "plan_commitment_digest_mismatch"):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_offer_evidence_payload_digest_is_checked(self):
        request = base_request()
        offer = copy.deepcopy(request["offers"][0])
        offer["evidence"]["payload_digest"] = "f" * 64
        offer["offer_digest"] = digest({k: v for k, v in offer.items() if k != "offer_digest"})
        with self.assertRaisesRegex(FederationError, "offer_evidence_payload_digest_mismatch"):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_scope_tampering_is_detected(self):
        request = base_request()
        offer = request["offers"][0]
        offer["destination_boundary"] = "attacker-boundary"
        with self.assertRaisesRegex(FederationError, "offer_evidence_scope_digest_mismatch"):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_wrong_issuer_rejected_even_when_digest_is_resealed(self):
        request = base_request()
        offer = copy.deepcopy(request["offers"][0])
        offer["evidence"]["issuer_id"] = "attacker"
        reseal_offer(offer)
        with self.assertRaisesRegex(FederationError, "issuer_operator_mismatch"):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_expired_evidence_rejected(self):
        request = base_request()
        offer = copy.deepcopy(request["offers"][0])
        offer["evidence"]["expires_at_unix_s"] = request["evidence_now_unix_s"]
        reseal_offer(offer)
        with self.assertRaisesRegex(FederationError, "evidence_expired"):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_future_observation_rejected(self):
        request = base_request()
        offer = copy.deepcopy(request["offers"][0])
        offer["evidence"]["observed_at_unix_s"] = request["evidence_now_unix_s"] + 1
        reseal_offer(offer)
        with self.assertRaisesRegex(FederationError, "observed_in_future"):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_expired_plan_rejected(self):
        request = base_request()
        offer = copy.deepcopy(request["offers"][0])
        offer["plan"]["expires_at_ns"] = request["now_ns"]
        reseal_offer(offer)
        with self.assertRaisesRegex(FederationError, "plan_expired"):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_service_window_must_remain_within_plan_validity(self):
        request = base_request()
        offer = copy.deepcopy(request["offers"][0])
        offer["service"]["window_end_ns"] = offer["plan"]["expires_at_ns"] + 1
        reseal_offer(offer)
        with self.assertRaises(FederationError):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_passageway_requires_operator_bound_authorization(self):
        request = base_request()
        bridge = copy.deepcopy(request["offers"][1])
        bridge["bridge_authority"]["bridge_operator_id"] = "different-operator"
        reseal_offer(bridge)
        with self.assertRaisesRegex(FederationError, "bridge_authority_operator_mismatch"):
            validate_offer(bridge, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_bridge_authorization_scope_and_issuer_are_checked(self):
        request = base_request()
        bridge = copy.deepcopy(request["offers"][1])
        bridge["bridge_authority"]["evidence"]["issuer_id"] = "other-operator"
        reseal_offer(bridge)
        with self.assertRaisesRegex(FederationError, "bridge_authorization_issuer_mismatch"):
            validate_offer(bridge, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_bridge_membership_epoch_and_authorization_are_bound_to_offer(self):
        request = base_request()
        bridge = copy.deepcopy(request["offers"][1])
        bridge["bridge_authority"]["membership_epoch"] += 1
        reseal_offer(bridge)
        self.assertNotEqual(bridge["bridge_authority"]["membership_epoch"], request["offers"][1]["bridge_authority"]["membership_epoch"])
        validate_offer(bridge, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_bridge_authorization_payload_digest_is_bound(self):
        request = base_request()
        bridge = copy.deepcopy(request["offers"][1])
        bridge["bridge_authority"]["evidence"]["payload_digest"] = "f" * 64
        bridge["evidence"]["scope_digest"] = digest(offer_scope(bridge))
        bridge["evidence"]["payload_digest"] = digest({"scope": offer_scope(bridge), "offer": bridge["offer_id"]})
        bridge["offer_digest"] = digest({k: v for k, v in bridge.items() if k != "offer_digest"})
        with self.assertRaisesRegex(FederationError, "bridge_authorization_payload_digest_mismatch"):
            validate_offer(bridge, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_bridge_authorization_cannot_outlive_its_evidence(self):
        request = base_request()
        bridge = copy.deepcopy(request["offers"][1])
        bridge["bridge_authority"]["valid_until_unix_s"] = bridge["bridge_authority"]["evidence"]["expires_at_unix_s"] + 1
        reseal_offer(bridge)
        with self.assertRaisesRegex(FederationError, "outlives_its_evidence"):
            validate_offer(bridge, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_bridge_authorization_expiry_is_enforced(self):
        request = base_request()
        bridge = copy.deepcopy(request["offers"][1])
        bridge["bridge_authority"]["valid_until_unix_s"] = request["evidence_now_unix_s"]
        reseal_offer(bridge)
        with self.assertRaisesRegex(FederationError, "bridge_authority_expired"):
            validate_offer(bridge, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_regional_transit_cannot_claim_bridge_authority(self):
        request = base_request()
        local = copy.deepcopy(request["offers"][0])
        local["bridge_authority"] = copy.deepcopy(request["offers"][1]["bridge_authority"])
        reseal_offer(local)
        with self.assertRaises(FederationError):
            validate_offer(local, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])

    def test_unknown_failure_domain_is_not_promoted_by_name_only(self):
        request = base_request()
        offer = copy.deepcopy(request["offers"][0])
        offer["failure_domain"] = {"claim_state": "unknown", "inventory_evidence_digest": "a" * 64}
        reseal_offer(offer)
        with self.assertRaisesRegex(FederationError, "unknown_failure_domain"):
            validate_offer(offer, now_ns=request["now_ns"], evidence_now_unix_s=request["evidence_now_unix_s"])


class RouteCompositionTests(unittest.TestCase):
    def test_three_region_route_is_eligible_for_booking(self):
        route = compose_route(base_request())
        self.assertEqual(route["status"], "ELIGIBLE_FOR_OWNER_BOOKING")
        self.assertEqual(route["offer_ids"], ["offer-a-local", "offer-ab-bridge", "offer-b-local"])
        self.assertLessEqual(route["predicted_arrival_ns"], 1_800_000_000_000_000_000 + 45_000_000_000)
        self.assertEqual(route["diversity_assurance"], "UNKNOWN_NOT_ESTABLISHED_BY_ROUTE_OFFER_COMPOSITION")
        self.assertNotIn("composite_score", route["metrics"])

    def test_mixed_time_scales_are_rejected(self):
        request = base_request()
        offer = request["offers"][2]
        offer["plan"]["time_scale"] = "UTC"
        reseal_offer(offer)
        reseal_request(request)
        with self.assertRaisesRegex(FederationError, "time_scale_mismatch"):
            compose_route(request)

    def test_region_discontinuity_is_rejected(self):
        request = base_request()
        offer = request["offers"][1]
        offer["destination_region"] = "region-c"
        reseal_offer(offer)
        reseal_request(request)
        with self.assertRaisesRegex(FederationError, "region_discontinuity"):
            compose_route(request)

    def test_boundary_discontinuity_is_rejected(self):
        request = base_request()
        offer = request["offers"][2]
        offer["source_boundary"] = "wrong-boundary"
        reseal_offer(offer)
        reseal_request(request)
        with self.assertRaisesRegex(FederationError, "boundary_discontinuity"):
            compose_route(request)

    def test_offer_plan_manifest_must_be_exact(self):
        request = base_request()
        request["offer_plan_digests"]["offer-ab-bridge"] = "0" * 64
        with self.assertRaisesRegex(FederationError, "offer_plan_digest_manifest_mismatch"):
            compose_route(request)

    def test_payload_exceeding_one_offer_is_rejected(self):
        request = base_request()
        request["payload_bytes"] = 12_000_001
        with self.assertRaisesRegex(FederationError, "payload_exceeds_offer_volume"):
            compose_route(request)

    def test_low_rate_cannot_hide_serialization_overrun(self):
        request = base_request()
        offer = request["offers"][0]
        offer["service"]["data_rate_bps"] = 10_000_000
        reseal_offer(offer)
        reseal_request(request)
        request["earliest_departure_ns"] = request["now_ns"] + 18_500_000_000
        with self.assertRaisesRegex(FederationError, "payload_does_not_fit_safe_service_window"):
            compose_route(request)

    def test_request_cannot_start_in_the_past(self):
        request = base_request()
        request["earliest_departure_ns"] = request["now_ns"] - 1
        with self.assertRaisesRegex(FederationError, "invalid_route_time_bounds"):
            compose_route(request)

    def test_duplicate_offer_id_rejected(self):
        request = base_request()
        request["offer_ids"] = ["offer-a-local", "offer-a-local"]
        with self.assertRaises(FederationError):
            compose_route(request)

    def test_missing_used_offer_plan_digest_rejected(self):
        request = base_request()
        request["offer_plan_digests"].pop("offer-b-local")
        with self.assertRaisesRegex(FederationError, "offer_plan_digest_manifest_mismatch"):
            compose_route(request)

    def test_predicted_contact_requires_a_separate_probabilistic_adapter(self):
        request = base_request()
        offer = request["offers"][0]
        offer["service"]["schedule_class"] = "predicted"
        reseal_offer(offer)
        reseal_request(request)
        with self.assertRaisesRegex(FederationError, "non_scheduled_contact_requires_probabilistic"):
            compose_route(request)

    def test_unknown_schedule_class_does_not_fall_back(self):
        request = base_request()
        request["offers"][0]["service"]["schedule_class"] = "guaranteed"
        with self.assertRaises(FederationError):
            compose_route(request)

    def test_offer_time_uncertainty_is_included(self):
        request = base_request()
        baseline = compose_route(request)
        offer = request["offers"][2]
        offer["service"]["transit_uncertainty_ns"] += 5_000_000_000
        reseal_offer(offer)
        reseal_request(request)
        changed = compose_route(request)
        self.assertEqual(changed["predicted_arrival_ns"] - baseline["predicted_arrival_ns"], 5_000_000_000)

    def test_plan_implementation_revision_is_bound_in_commitment(self):
        request = base_request()
        baseline = compose_route(request)
        request["offers"][0]["plan"]["implementation_revision"] = "different-commit"
        reseal_offer(request["offers"][0])
        reseal_request(request)
        changed = compose_route(request)
        self.assertNotEqual(changed["route_id"], baseline["route_id"])


class ParetoTests(unittest.TestCase):
    def test_dominated_candidate_is_removed_without_weighted_score(self):
        a = {"route_id": "a", "status": "ELIGIBLE_FOR_OWNER_BOOKING", "metrics": {
            "predicted_arrival_ns": 10, "total_uncertainty_ns": 2, "currency": "USD",
            "amount_minor_units": 100, "energy_mwh": 10, "bytes_forwarded": 1000,
            "metadata_exposure_rank": 1, "relay_burden_units": 1}}
        b = {"route_id": "b", "status": "ELIGIBLE_FOR_OWNER_BOOKING", "metrics": {
            "predicted_arrival_ns": 12, "total_uncertainty_ns": 3, "currency": "USD",
            "amount_minor_units": 120, "energy_mwh": 12, "bytes_forwarded": 1000,
            "metadata_exposure_rank": 2, "relay_burden_units": 2}}
        self.assertEqual([x["route_id"] for x in pareto_frontier([a, b])], ["a"])

    def test_tradeoff_candidates_both_survive(self):
        a = {"route_id": "fast-expensive", "status": "ELIGIBLE_FOR_OWNER_BOOKING", "metrics": {
            "predicted_arrival_ns": 10, "total_uncertainty_ns": 2, "currency": "USD",
            "amount_minor_units": 200, "energy_mwh": 20, "bytes_forwarded": 1000,
            "metadata_exposure_rank": 1, "relay_burden_units": 2}}
        b = {"route_id": "slow-cheap", "status": "ELIGIBLE_FOR_OWNER_BOOKING", "metrics": {
            "predicted_arrival_ns": 12, "total_uncertainty_ns": 3, "currency": "USD",
            "amount_minor_units": 100, "energy_mwh": 10, "bytes_forwarded": 1000,
            "metadata_exposure_rank": 1, "relay_burden_units": 1}}
        self.assertEqual({x["route_id"] for x in pareto_frontier([a, b])}, {"fast-expensive", "slow-cheap"})

    def test_cross_currency_comparison_is_rejected(self):
        a = {"currency": "USD", "predicted_arrival_ns": 1, "total_uncertainty_ns": 1,
             "amount_minor_units": 1, "energy_mwh": 1, "bytes_forwarded": 1,
             "metadata_exposure_rank": 1, "relay_burden_units": 1}
        b = {**a, "currency": "EUR"}
        from regional_federation import dominates
        with self.assertRaisesRegex(FederationError, "different_currencies"):
            dominates(a, b)

    def test_incremental_frontier_matches_exhaustive_oracle_on_seeded_metrics(self):
        import random
        from regional_federation import dominates

        rng = random.Random(20261220)
        for case in range(40):
            candidates = []
            for index in range(rng.randint(1, 80)):
                candidates.append({
                    "route_id": f"{case:02d}-{index:03d}",
                    "status": "ELIGIBLE_FOR_OWNER_BOOKING",
                    "metrics": {
                        "predicted_arrival_ns": rng.randint(1, 1000),
                        "total_uncertainty_ns": rng.randint(1, 1000),
                        "currency": "USD",
                        "amount_minor_units": rng.randint(1, 1000),
                        "energy_mwh": rng.randint(1, 1000),
                        "bytes_forwarded": rng.randint(1, 1000),
                        "metadata_exposure_rank": rng.randint(0, 3),
                        "relay_burden_units": rng.randint(0, 50),
                    },
                })
            exhaustive = [
                candidate for candidate in candidates
                if not any(
                    other is not candidate and dominates(other["metrics"], candidate["metrics"])
                    for other in candidates
                )
            ]
            expected = sorted(c["route_id"] for c in exhaustive)
            actual = sorted(c["route_id"] for c in pareto_frontier(candidates))
            self.assertEqual(actual, expected)

    def test_pareto_frontier_rejects_mixed_currencies(self):
        a = {"route_id": "usd", "status": "ELIGIBLE_FOR_OWNER_BOOKING", "metrics": {
            "predicted_arrival_ns": 10, "total_uncertainty_ns": 2, "currency": "USD",
            "amount_minor_units": 100, "energy_mwh": 10, "bytes_forwarded": 1000,
            "metadata_exposure_rank": 1, "relay_burden_units": 1}}
        b = {"route_id": "eur", "status": "ELIGIBLE_FOR_OWNER_BOOKING", "metrics": {
            "predicted_arrival_ns": 12, "total_uncertainty_ns": 3, "currency": "EUR",
            "amount_minor_units": 80, "energy_mwh": 12, "bytes_forwarded": 1000,
            "metadata_exposure_rank": 2, "relay_burden_units": 2}}
        with self.assertRaisesRegex(FederationError, "different_currencies"):
            pareto_frontier([a, b])


class BookingReceiptTests(unittest.TestCase):
    def setUp(self):
        self.request = base_request()
        self.candidate = compose_route(self.request)

    def test_partial_hold_returns_unknown_and_never_false_active(self):
        receipts = load_json(PARTIAL_RECEIPTS)
        result = evaluate_booking_receipts(self.candidate, self.request, receipts,
                                           now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])
        self.assertEqual(result["status"], "UNKNOWN_REQUIRES_RECONCILIATION")
        self.assertEqual(result["held_offer_ids"], ["offer-a-local"])
        self.assertEqual(result["rejected_offer_ids"], ["offer-ab-bridge"])
        self.assertEqual(result["missing_receipt_offer_ids"], ["offer-b-local"])
        self.assertIn("not_armed", result["claim_limit"])

    def test_no_receipts_means_awaiting_booking(self):
        result = evaluate_booking_receipts(self.candidate, self.request, [],
                                           now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])
        self.assertEqual(result["status"], "AWAITING_OWNER_BOOKING")

    def test_all_owner_holds_mean_held_not_armed(self):
        receipts = [make_receipt(offer, self.request, "held", f"held-{offer['offer_id']}")
                    for offer in self.request["offers"]]
        result = evaluate_booking_receipts(self.candidate, self.request, receipts,
                                           now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])
        self.assertEqual(result["status"], "HELD_NOT_ARMED")

    def test_all_rejected_means_booking_rejected(self):
        receipts = [make_receipt(offer, self.request, "rejected", f"reject-{offer['offer_id']}")
                    for offer in self.request["offers"]]
        result = evaluate_booking_receipts(self.candidate, self.request, receipts,
                                           now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])
        self.assertEqual(result["status"], "BOOKING_REJECTED")

    def test_unknown_owner_result_is_not_treated_as_rejection(self):
        receipts = [make_receipt(offer, self.request, "unknown", f"unknown-{offer['offer_id']}")
                    for offer in self.request["offers"]]
        result = evaluate_booking_receipts(self.candidate, self.request, receipts,
                                           now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])
        self.assertEqual(result["status"], "BOOKING_INCOMPLETE_OR_UNKNOWN")

    def test_held_plus_rejected_is_partial_hold_not_rollback(self):
        receipts = [make_receipt(self.request["offers"][0], self.request, "held", "held-a"),
                    make_receipt(self.request["offers"][1], self.request, "rejected", "reject-ab"),
                    make_receipt(self.request["offers"][2], self.request, "held", "held-b")]
        result = evaluate_booking_receipts(self.candidate, self.request, receipts,
                                           now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])
        self.assertEqual(result["status"], "PARTIAL_HOLD_REQUIRES_RECONCILIATION")

    def test_receipt_from_another_route_candidate_is_rejected(self):
        receipt = make_receipt(self.request["offers"][0], self.request, "held", "other-route", route_id="0" * 64)
        with self.assertRaisesRegex(BookingReceiptError, "route_id_mismatch"):
            evaluate_booking_receipts(self.candidate, self.request, [receipt],
                                      now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])

    def test_owner_receipt_reconciliation_revalidates_offer_evidence_freshness(self):
        receipts = [make_receipt(offer, self.request, "held", f"stale-{offer['offer_id']}")
                    for offer in self.request["offers"]]
        with self.assertRaisesRegex(BookingReceiptError, "candidate_stale_or_no_longer_feasible"):
            evaluate_booking_receipts(
                self.candidate, self.request, receipts,
                now_ns=self.request["now_ns"] + 1,
                now_unix_s=self.request["evidence_now_unix_s"] + 901,
            )

    def test_elapsed_route_departure_requires_replanning(self):
        with self.assertRaisesRegex(BookingReceiptError, "departure_time_elapsed"):
            evaluate_booking_receipts(self.candidate, self.request, [],
                                      now_ns=self.candidate["predicted_departure_ns"] + 1,
                                      now_unix_s=self.request["evidence_now_unix_s"])

    def test_wrong_transaction_receipt_rejected(self):
        receipt = make_receipt(self.request["offers"][0], self.request, "held", "wrong-tx")
        receipt["transaction_id"] = "other"
        receipt["receipt_digest"] = booking_receipt_digest(receipt)
        with self.assertRaisesRegex(BookingReceiptError, "transaction_mismatch"):
            evaluate_booking_receipts(self.candidate, self.request, [receipt],
                                      now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])

    def test_wrong_resource_owner_rejected(self):
        receipt = make_receipt(self.request["offers"][0], self.request, "held", "wrong-owner")
        receipt["owner_id"] = "attacker"
        receipt["receipt_digest"] = booking_receipt_digest(receipt)
        with self.assertRaisesRegex(BookingReceiptError, "owner_resource_revision_mismatch"):
            evaluate_booking_receipts(self.candidate, self.request, [receipt],
                                      now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])

    def test_offer_digest_mismatch_rejected(self):
        receipt = make_receipt(self.request["offers"][0], self.request, "held", "wrong-digest")
        receipt["offer_digest"] = "0" * 64
        receipt["receipt_digest"] = booking_receipt_digest(receipt)
        with self.assertRaisesRegex(BookingReceiptError, "offer_digest_mismatch"):
            evaluate_booking_receipts(self.candidate, self.request, [receipt],
                                      now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])

    def test_booking_receipt_digest_mismatch_rejected(self):
        receipt = make_receipt(self.request["offers"][0], self.request, "held", "tampered")
        receipt["resource_revision"] += 1
        with self.assertRaises(BookingReceiptError):
            evaluate_booking_receipts(self.candidate, self.request, [receipt],
                                      now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])

    def test_duplicate_booking_receipt_for_same_offer_rejected(self):
        receipt = make_receipt(self.request["offers"][0], self.request, "held", "dup")
        duplicate = dict(receipt, receipt_id="dup-2")
        duplicate["receipt_digest"] = booking_receipt_digest(duplicate)
        with self.assertRaisesRegex(BookingReceiptError, "duplicate_booking_receipt"):
            evaluate_booking_receipts(self.candidate, self.request, [receipt, duplicate],
                                      now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])

    def test_all_expired_owner_reservations_are_distinguished(self):
        receipts = [make_receipt(offer, self.request, "expired", f"expired-{offer['offer_id']}")
                    for offer in self.request["offers"]]
        result = evaluate_booking_receipts(
            self.candidate, self.request, receipts,
            now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"],
        )
        self.assertEqual(result["status"], "BOOKING_EXPIRED")
        self.assertEqual(len(result["expired_offer_ids"]), 3)

    def test_duplicate_receipt_id_across_different_offers_rejected(self):
        a = make_receipt(self.request["offers"][0], self.request, "held", "same-id")
        b = make_receipt(self.request["offers"][1], self.request, "held", "same-id")
        with self.assertRaisesRegex(BookingReceiptError, "duplicate_booking_receipt_id"):
            evaluate_booking_receipts(
                self.candidate, self.request, [a, b],
                now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"],
            )

    def test_expired_booking_receipt_rejected(self):
        receipt = make_receipt(self.request["offers"][0], self.request, "held", "expired")
        receipt["expires_at_unix_s"] = self.request["evidence_now_unix_s"]
        receipt["receipt_digest"] = booking_receipt_digest(receipt)
        with self.assertRaisesRegex(BookingReceiptError, "future_or_expired"):
            evaluate_booking_receipts(self.candidate, self.request, [receipt],
                                      now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])

    def test_hold_must_cover_offered_service_window(self):
        receipt = make_receipt(self.request["offers"][0], self.request, "held", "short-hold")
        receipt["hold_valid_until_ns"] -= 1
        receipt["receipt_digest"] = booking_receipt_digest(receipt)
        with self.assertRaisesRegex(BookingReceiptError, "hold_expires_before"):
            evaluate_booking_receipts(self.candidate, self.request, [receipt],
                                      now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])

    def test_receipt_time_scale_must_match_offer(self):
        receipt = make_receipt(self.request["offers"][0], self.request, "held", "wrong-time")
        receipt["time_scale"] = "UTC"
        receipt["receipt_digest"] = booking_receipt_digest(receipt)
        with self.assertRaisesRegex(BookingReceiptError, "time_scale_mismatch"):
            evaluate_booking_receipts(self.candidate, self.request, [receipt],
                                      now_ns=self.request["now_ns"], now_unix_s=self.request["evidence_now_unix_s"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
