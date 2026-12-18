#!/usr/bin/env python3
"""Check the captured same-host process race with the pinned #6971 oracle."""
from __future__ import annotations

import argparse
import importlib.util
import json
from pathlib import Path
import sys


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--history", required=True, type=Path)
    parser.add_argument("--checker", required=True, type=Path)
    args = parser.parse_args()

    with args.history.open(encoding="utf-8") as stream:
        captured = json.load(stream)

    if captured.get("schema") != "LISE-PROCESS-RACE-HISTORY-1":
        raise SystemExit("unexpected runtime process-history schema")

    history = captured.get("checker_history")
    if not isinstance(history, dict) or history.get("schema") != "lise-effect-history-v1":
        raise SystemExit("runtime history is missing the #6971 checker input")

    mapping = captured.get("runtime_mapping", {})
    required_mapping_fields = {
        "capability_identity",
        "replica_labels",
        "term_and_fencing_token",
        "dispatch_event",
        "provider_reconciliation",
    }
    if not required_mapping_fields.issubset(mapping):
        raise SystemExit("checker history is missing its runtime-mapping claim limits")
    if "not a measured" not in mapping["term_and_fencing_token"]:
        raise SystemExit("fencing-token mapping must be labeled as an unmeasured fixture constant")
    if "test-only one-shot nonce" not in mapping["capability_identity"] or "no signed" not in mapping["capability_identity"]:
        raise SystemExit("capability mapping must disclose that the key is a test-only nonce, not an authenticated token")
    if "not a production" not in mapping["dispatch_event"]:
        raise SystemExit("dispatch mapping must disclose the test-harness claim ceiling")

    runtime_events = captured.get("events", [])
    outcomes = [event.get("outcome") for event in runtime_events]
    required_runtime_outcomes = {
        "RESERVATION_GRANTED",
        "OWNER_LOCK_WAITING_FOR_RETRY",
        "PROVIDER_REQUEST_SENT",
        "PROVIDER_APPLIED_ACK_DROPPED",
        "PROVIDER_ACK_ABSENT_REQUESTER_STILL_BLOCKED",
        "RESERVATION_EXISTING_AND_PROVIDER_RECONCILED_APPLIED",
        "RECOVERED_ALREADY_RESERVED_AND_PROVIDER_RECONCILED_APPLIED",
    }
    if not required_runtime_outcomes.issubset(set(outcomes)):
        raise SystemExit(
            "runtime trace is missing required reservation/provider/recovery events: "
            f"{sorted(required_runtime_outcomes - set(outcomes))!r}"
        )
    if len(runtime_events) != 7 or len(outcomes) != len(set(outcomes)):
        raise SystemExit("runtime trace must contain exactly seven unique process events")
    if [event["response_monotonic_ns"] for event in runtime_events] != sorted(
        event["response_monotonic_ns"] for event in runtime_events
    ):
        raise SystemExit("raw process events are not stored in observed response order")
    provider_key = "cap-shared-race|op-shared-race|digest-shared-race"
    if not runtime_events or any(
        event.get("capability_id") != "cap-shared-race"
        or event.get("provider_idempotency_key") != provider_key
        or event.get("operation_id") != "op-shared-race"
        or event.get("fingerprint") != "digest-shared-race"
        for event in runtime_events
    ):
        raise SystemExit("runtime events do not preserve the exact capability/operation/provider key")

    by_outcome = {event["outcome"]: event for event in runtime_events}
    granted_event = by_outcome["RESERVATION_GRANTED"]
    waiting_event = by_outcome["OWNER_LOCK_WAITING_FOR_RETRY"]
    request_event = by_outcome["PROVIDER_REQUEST_SENT"]
    provider_event = by_outcome["PROVIDER_APPLIED_ACK_DROPPED"]
    ack_drop_event = by_outcome["PROVIDER_ACK_ABSENT_REQUESTER_STILL_BLOCKED"]
    retry_event = by_outcome["RESERVATION_EXISTING_AND_PROVIDER_RECONCILED_APPLIED"]
    recovery_event = by_outcome["RECOVERED_ALREADY_RESERVED_AND_PROVIDER_RECONCILED_APPLIED"]

    if granted_event["process_id"] == waiting_event["process_id"]:
        raise SystemExit("the two contender events must come from distinct OS process IDs")
    if request_event["process_id"] != granted_event["process_id"]:
        raise SystemExit("provider request was not sent by the reservation owner process")
    if provider_event["process_id"] in {
        granted_event["process_id"],
        waiting_event["process_id"],
    }:
        raise SystemExit("fake provider must be a separate OS process from both contenders")
    if provider_event["node_id"] != "provider-p":
        raise SystemExit("provider effect event is not attributed to the provider process")
    if ack_drop_event["node_id"] != "fault-controller":
        raise SystemExit("dropped-ack event is not attributed to the fault controller")
    if ack_drop_event["process_id"] in {
        granted_event["process_id"],
        waiting_event["process_id"],
        provider_event["process_id"],
    }:
        raise SystemExit("acknowledgement absence must be observed by a separate controller process")
    if (
        ack_drop_event["invocation_monotonic_ns"] != provider_event["response_monotonic_ns"]
        or ack_drop_event["response_monotonic_ns"] <= ack_drop_event["invocation_monotonic_ns"]
    ):
        raise SystemExit("fault-controller event does not follow provider commit")
    if retry_event["process_id"] != waiting_event["process_id"]:
        raise SystemExit("recovery retry did not come from the waiting contender process")
    if retry_event["invocation_monotonic_ns"] != waiting_event["invocation_monotonic_ns"]:
        raise SystemExit("the waiting process did not preserve its original logical invocation")
    if not (
        waiting_event["invocation_monotonic_ns"]
        < granted_event["response_monotonic_ns"]
        < request_event["response_monotonic_ns"]
        <= provider_event["invocation_monotonic_ns"]
        < provider_event["response_monotonic_ns"]
        < ack_drop_event["response_monotonic_ns"]
        < retry_event["response_monotonic_ns"]
        < recovery_event["invocation_monotonic_ns"]
    ):
        raise SystemExit("raw process event ordering does not match overlap, provider commit, dropped acknowledgement and recovery")

    calls = history.get("concurrent_reservations", [])
    if len(calls) != 2:
        raise SystemExit(f"expected exactly two concurrent reservation calls; got {len(calls)}")
    if {call.get("result") for call in calls} != {"granted", "existing"}:
        raise SystemExit("expected one granted reservation and one exact existing retry")
    if len({call.get("op_id") for call in calls}) != 1:
        raise SystemExit("contending calls do not share one logical operation ID")
    if len({call.get("fingerprint") for call in calls}) != 1:
        raise SystemExit("contending calls do not share one operation fingerprint")

    calls_by_result = {call["result"]: call for call in calls}
    granted_call = calls_by_result["granted"]
    existing_call = calls_by_result["existing"]
    expected_mappings = [
        (granted_call, granted_event),
        (existing_call, waiting_event),
    ]
    for call, event in expected_mappings:
        if (
            call.get("call_id") != event.get("node_id")
            or call.get("invoke") != event.get("invocation_monotonic_ns")
            or call.get("op_id") != event.get("operation_id")
            or call.get("fingerprint") != event.get("fingerprint")
        ):
            raise SystemExit("checker reservation call does not map to its raw runtime event")
    if granted_call.get("complete") != granted_event.get("response_monotonic_ns"):
        raise SystemExit("granted call completion does not match its raw response")
    if existing_call.get("complete") != retry_event.get("response_monotonic_ns"):
        raise SystemExit("existing call completion does not match its post-recovery response")

    actual_events = history.get("events", [])
    by_kind = {}
    for event in actual_events:
        by_kind.setdefault(event.get("kind"), []).append(event)
    if any(len(by_kind.get(kind, [])) != 1 for kind in ("dispatch", "delivery", "provider_observation", "reconcile")):
        raise SystemExit("expected exactly one dispatch, delivery, UNKNOWN observation and reconciliation")
    delivery = by_kind["delivery"][0]
    observation = by_kind["provider_observation"][0]
    reconciliation = by_kind["reconcile"][0]
    reservations = by_kind.get("reserve", [])
    if len(reservations) != 2 or {event.get("decision") for event in reservations} != {"grant", "existing"}:
        raise SystemExit("checker history must contain one grant and one exact-existing reservation")
    dispatch = by_kind["dispatch"][0]
    if dispatch.get("replica") != granted_call.get("replica"):
        raise SystemExit("dispatch was not attributed to the process that won the reservation")
    if (
        delivery.get("idempotency_key") != provider_key
        or delivery.get("capability") != "cap-shared-race"
        or delivery.get("op_id") != "op-shared-race"
        or delivery.get("fingerprint") != "digest-shared-race"
    ):
        raise SystemExit("checker delivery event does not use the runtime provider key and operation")
    if observation.get("status") != "unknown" or reconciliation.get("status") != "applied":
        raise SystemExit("provider UNKNOWN must be reconciled to applied")
    if reconciliation.get("independent") is not True or reconciliation.get("effect_observed") is not True:
        raise SystemExit("the #6971 reconciliation event must be read-only and independently represented")
    if actual_events.index(observation) >= actual_events.index(reconciliation):
        raise SystemExit("provider reconciliation must follow the UNKNOWN observation")

    latest_invocation = max(int(call["invoke"]) for call in calls)
    earliest_response = min(int(call["complete"]) for call in calls)
    if not latest_invocation < earliest_response:
        raise SystemExit("captured invocation/response intervals do not overlap")

    spec = importlib.util.spec_from_file_location("lise_6971_checker", args.checker)
    if spec is None or spec.loader is None:
        raise SystemExit("could not load pinned #6971 checker")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)

    actual = module.check_history(history)
    expected = history.get("expected_violations")
    if expected is None:
        raise SystemExit("history does not declare its expected violation set")
    if actual != expected:
        raise SystemExit(
            "independent #6971 checker mismatch: "
            f"expected={expected!r}, actual={actual!r}"
        )
    if actual:
        raise SystemExit(f"independent #6971 checker reported violations: {actual!r}")

    if captured.get("observed_reservation_count") != 1:
        raise SystemExit("runtime owner journal did not contain exactly one reservation")
    if captured.get("observed_provider_effect_count") != 1:
        raise SystemExit("runtime fake provider did not contain exactly one effect")

    print(
        "PASS: pinned #6971 independent checker accepted the captured overlapping "
        "two-process history; one durable reservation and one fake-provider effect."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
