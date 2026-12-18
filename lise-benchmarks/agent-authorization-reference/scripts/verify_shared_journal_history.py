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

    mapping = history.get("runtime_mapping", {})
    required_mapping_fields = {
        "replica_labels",
        "term_and_fencing_token",
        "dispatch_event",
        "provider_reconciliation",
    }
    if not required_mapping_fields.issubset(mapping):
        raise SystemExit("checker history is missing its runtime-mapping claim limits")
    if "not a measured" not in mapping["term_and_fencing_token"]:
        raise SystemExit("fencing-token mapping must be labeled as an unmeasured fixture constant")
    if "not a production" not in mapping["dispatch_event"]:
        raise SystemExit("dispatch mapping must disclose the test-harness claim ceiling")

    runtime_events = captured.get("events", [])
    outcomes = [event.get("outcome") for event in runtime_events]
    required_runtime_outcomes = {
        "RESERVATION_GRANTED",
        "OWNER_LOCK_WAITING_FOR_RETRY",
        "PROVIDER_APPLIED_BEFORE_ACK",
        "RESERVATION_EXISTING_AND_PROVIDER_RECONCILED_APPLIED",
        "RECOVERED_ALREADY_RESERVED_AND_PROVIDER_RECONCILED_APPLIED",
    }
    if not required_runtime_outcomes.issubset(set(outcomes)):
        raise SystemExit(
            "runtime trace is missing required reservation/provider/recovery events: "
            f"{sorted(required_runtime_outcomes - set(outcomes))!r}"
        )
    if not runtime_events or any(
        event.get("capability_id") != "cap-shared-race"
        or event.get("operation_id") != "op-shared-race"
        or event.get("fingerprint") != "digest-shared-race"
        for event in runtime_events
    ):
        raise SystemExit("runtime events do not preserve the exact capability/operation/fingerprint")
    contender_events = [
        event for event in runtime_events
        if event.get("outcome") in {
            "RESERVATION_GRANTED",
            "OWNER_LOCK_WAITING_FOR_RETRY",
        }
    ]
    if len({event.get("process_id") for event in contender_events}) != 2:
        raise SystemExit("the two contender events must come from distinct OS process IDs")

    calls = history.get("concurrent_reservations", [])
    if len(calls) != 2:
        raise SystemExit(f"expected exactly two concurrent reservation calls; got {len(calls)}")
    if {call.get("result") for call in calls} != {"granted", "existing"}:
        raise SystemExit("expected one granted reservation and one exact existing retry")
    if len({call.get("op_id") for call in calls}) != 1:
        raise SystemExit("contending calls do not share one logical operation ID")
    if len({call.get("fingerprint") for call in calls}) != 1:
        raise SystemExit("contending calls do not share one operation fingerprint")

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
