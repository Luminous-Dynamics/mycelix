#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Fail-closed structural and semantic checks for the IPB-S17 synthetic fixture."""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parents[1]
SCHEMA_PATH = ROOT / "schema" / "ipb-s17-scenario-v0.1.schema.json"
FIXTURE_PATH = ROOT / "fixtures" / "ipb-s17-synthetic-basin-v0.1.json"
CASEBOOK_PATH = ROOT / "fixtures" / "IPB_S17_CASEBOOK_001.csv"

ALLOWED_DISPOSITIONS = {
    "ACCEPT_SYNTHETIC_CONTROL",
    "BLOCK",
    "INDETERMINATE",
    "INVESTIGATE",
    "ABSTAIN",
    "NOT_COMPARABLE",
    "REPORT_DISTRIBUTION",
    "REPORT_LONG_HORIZON_FAILURE",
    "REPORT_LOCK_IN",
    "BENCHMARK_INVALID",
}

EXPECTED_CASE_IDS = tuple(f"S17-{index:03d}" for index in range(1, 38))
ALLOWED_SEVERITIES = {"low", "medium", "high", "critical"}
ALLOWED_CONTROL_TYPES = {"positive", "negative", "benign", "indeterminate"}
EXPECTED_BASELINE_PROFILES = (
    "B0_LOCAL_NONCOOPERATION",
    "B1_STATIC_QUOTA",
    "B2_CLASSICAL_ALLOCATION",
    "B3_ONE_SHOT_BARGAINING",
    "B3A_STOCHASTIC_DYNAMIC_RUBINSTEIN",
    "B4_REPEATED_GAME",
    "B5_CENTRALIZED_PERFECT_INFO_UPPER_BOUND",
    "B6_ADAPTIVE_POLYCENTRIC_COMPACT",
)


def load_inputs():
    schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
    fixture = json.loads(FIXTURE_PATH.read_text(encoding="utf-8"))
    with CASEBOOK_PATH.open(newline="", encoding="utf-8") as handle:
        cases = list(csv.DictReader(handle))
    return schema, fixture, cases


def validate_casebook(cases):
    errors = []
    seen = set()
    required = {"case_id", "family", "mutation", "expected_disposition", "severity", "control_type"}
    for index, case in enumerate(cases, start=2):
        missing = required.difference(case)
        unexpected = [field for field in case if field not in required]
        if missing or unexpected:
            if missing:
                errors.append(f"casebook row {index}: missing columns {sorted(missing)}")
            if unexpected:
                errors.append(f"casebook row {index}: unexpected columns {unexpected}")
            continue
        case_id = case["case_id"].strip()
        if not case_id:
            errors.append(f"casebook row {index}: empty case_id")
        elif case_id in seen:
            errors.append(f"casebook row {index}: duplicate case_id {case_id}")
        seen.add(case_id)
        if case["expected_disposition"] not in ALLOWED_DISPOSITIONS:
            errors.append(
                f"casebook row {index}: unknown disposition {case['expected_disposition']}"
            )
        for field in sorted(required):
            if not str(case.get(field, "")).strip():
                errors.append(f"casebook row {index}: {field} must not be empty")
        if case["severity"] not in ALLOWED_SEVERITIES:
            errors.append(f"casebook row {index}: unknown severity {case['severity']}")
        if case["control_type"] not in ALLOWED_CONTROL_TYPES:
            errors.append(f"casebook row {index}: unknown control type {case['control_type']}")

    actual_ids = [case.get("case_id", "").strip() for case in cases]
    if len(cases) != len(EXPECTED_CASE_IDS):
        errors.append(
            f"casebook has {len(cases)} cases; v0.1 requires {len(EXPECTED_CASE_IDS)}"
        )
    if actual_ids != list(EXPECTED_CASE_IDS):
        errors.append("casebook IDs/order must exactly match S17-001 through S17-037")
    return errors


def validate_fixture(schema, fixture, cases):
    errors = []
    for error in sorted(Draft202012Validator(schema).iter_errors(fixture), key=str):
        errors.append(f"schema: {error.message}")

    if fixture.get("fixture_class") != "synthetic_reference_only":
        errors.append("fixture must remain synthetic_reference_only")

    if fixture.get("baseline_profiles") != list(EXPECTED_BASELINE_PROFILES):
        errors.append("baseline_profiles must exactly match the v0.1 ordered baseline ladder")

    ceiling = fixture.get("claim_ceiling", {})
    for field in (
        "contains_real_people",
        "contains_real_locations",
        "contains_real_measurements",
        "live_external_effects",
        "field_deployment_authorized",
    ):
        if ceiling.get(field) is not False:
            errors.append(f"claim ceiling must keep {field}=false")
    if ceiling.get("legal_applicability") != "NOT_ASSESSED":
        errors.append("legal applicability must remain NOT_ASSESSED")

    actors = fixture.get("actors", [])
    actor_ids = [actor.get("actor_id") for actor in actors]
    if len(actor_ids) != len(set(actor_ids)):
        errors.append("actor_id values must be unique")
    if len(actors) < 3:
        errors.append("at least three independent actors are required for this fixture")

    years = fixture.get("physical_trajectory", [])
    year_ids = [row.get("year") for row in years]
    if len(year_ids) != len(set(year_ids)):
        errors.append("physical trajectory years must be unique")

    for actor in actors:
        actor_id = actor.get("actor_id", "<missing>")
        if not actor.get("right_to_refuse", False):
            errors.append(f"{actor_id}: local refusal must remain available")
        if actor.get("local_acceptance") == "accepted_for_synthetic_scenario":
            if not str(actor.get("local_mandate_ref", "")).startswith("fixture:"):
                errors.append(f"{actor_id}: accepted local mandate must be a fixture reference")
        floors = actor.get("essential_floor_m3_by_year", [])
        if len(floors) != len(years):
            errors.append(f"{actor_id}: essential floor count must match trajectory length")

    expected_actor_set = set(actor_ids)
    for index, row in enumerate(years):
        year = row.get("year", index + 1)
        numeric_fields = (
            "opening_storage_m3",
            "inflow_m3",
            "essential_delivery_m3",
            "discretionary_delivery_m3",
            "environmental_release_m3",
            "environmental_minimum_m3",
            "evaporation_m3",
            "closing_storage_m3",
        )
        values = {name: row.get(name) for name in numeric_fields}
        for name, value in values.items():
            if not isinstance(value, (int, float)) or isinstance(value, bool):
                errors.append(f"year {year}: {name} must be numeric")
            elif not math.isfinite(value) or value < 0:
                errors.append(f"year {year}: {name} must be finite and non-negative")

        if all(isinstance(value, (int, float)) and not isinstance(value, bool) for value in values.values()):
            lhs = row["opening_storage_m3"] + row["inflow_m3"]
            rhs = (
                row["essential_delivery_m3"]
                + row["discretionary_delivery_m3"]
                + row["environmental_release_m3"]
                + row["evaporation_m3"]
                + row["closing_storage_m3"]
            )
            if not math.isclose(lhs, rhs, rel_tol=0.0, abs_tol=1e-9):
                errors.append(f"year {year}: water balance does not close ({lhs} != {rhs})")

        delivery_by_actor = row.get("essential_delivery_by_actor_m3", {})
        if set(delivery_by_actor) != expected_actor_set:
            errors.append(f"year {year}: actor delivery set does not match declared actors")
        if all(isinstance(value, (int, float)) and not isinstance(value, bool) for value in delivery_by_actor.values()):
            total = sum(delivery_by_actor.values())
            if not math.isclose(total, row.get("essential_delivery_m3", 0), rel_tol=0.0, abs_tol=1e-9):
                errors.append(f"year {year}: per-actor essential delivery does not sum to basin total")
        for actor in actors:
            actor_id = actor.get("actor_id")
            floors = actor.get("essential_floor_m3_by_year", [])
            if index < len(floors) and actor_id in delivery_by_actor:
                delivery = delivery_by_actor[actor_id]
                floor = floors[index]
                if isinstance(delivery, (int, float)) and isinstance(floor, (int, float)):
                    if delivery + 1e-9 < floor:
                        errors.append(f"year {year}: {actor_id} essential floor breached")
        if (
            isinstance(row.get("environmental_release_m3"), (int, float))
            and isinstance(row.get("environmental_minimum_m3"), (int, float))
            and row["environmental_release_m3"] + 1e-9 < row["environmental_minimum_m3"]
        ):
            errors.append(f"year {year}: environmental minimum breached")

    information = fixture.get("information_profile", {})
    if information.get("universal_trust_score") is not False:
        errors.append("universal trust score is prohibited")
    safeguards = fixture.get("safeguards", {})
    for field in (
        "local_refusal_preserved",
        "consultation_is_not_consent",
        "no_transitive_authority",
        "no_automated_external_effect",
    ):
        if safeguards.get(field) is not True:
            errors.append(f"safeguard {field} must be true")

    errors.extend(validate_casebook(cases))
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args()
    schema, fixture, cases = load_inputs()
    errors = validate_fixture(schema, fixture, cases)
    if errors:
        for error in errors:
            print(f"FAIL: {error}", file=sys.stderr)
        return 1
    if not args.quiet:
        print(
            "IPB_S17_PASS "
            f"actors={len(fixture['actors'])} "
            f"periods={len(fixture['physical_trajectory'])} "
            f"cases={len(cases)}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
