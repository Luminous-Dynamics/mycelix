#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Independent synthetic allocation outcome oracle for IPB-S17.

This module evaluates candidate allocation outputs against a frozen physical
trajectory. It does not generate allocations, solve bargaining games, model
hydrology, infer legal rights, authorize action, or assess fairness.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from decimal import Decimal, InvalidOperation
from pathlib import Path
from typing import Any

from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parents[1]
SCENARIO_PATH = ROOT / "fixtures" / "ipb-s17-synthetic-basin-v0.1.json"
SCENARIO_SCHEMA_PATH = ROOT / "schema" / "ipb-s17-scenario-v0.1.schema.json"
PROPOSAL_SCHEMA_PATH = ROOT / "schema" / "ipb-s17-allocation-proposal-v0.1.schema.json"
OUTCOME_SCHEMA_PATH = ROOT / "schema" / "ipb-s17-allocation-outcome-v0.1.schema.json"
CONTROL_SUITE_PATH = ROOT / "fixtures" / "ipb-s17-allocation-oracle-controls-v0.1.json"

EXPECTED_REPOSITORY = "Luminous-Dynamics/mycelix"
EXPECTED_SCENARIO_COMMIT = "f4116a8ff334ccf48af6c469003453ca430d16b4"
EXPECTED_SCENARIO_BLOB = "75ab27c7135965c34e909a207dce49bd4ea2d7e7"
EXPECTED_SCENARIO_RELATIVE_PATH = (
    "mycelix-workspace/research/ipb-s17-transboundary-cooperation/"
    "fixtures/ipb-s17-synthetic-basin-v0.1.json"
)
EXPECTED_CASE_IDS = (
    "REF-CONSERVATION-SERVICE-PASS",
    "NEG-ESSENTIAL-SERVICE-BREACH",
    "NEG-ECOLOGICAL-FLOW-BREACH",
    "INVALID-MASS-BALANCE-RESIDUAL",
    "BENIGN-DISTRIBUTION-SENSITIVITY",
    "INVALID-STORAGE-CONTINUITY",
)
CLAIM_CEILING = {
    "synthetic_only": True,
    "legal_applicability": "NOT_ASSESSED",
    "field_deployment": False,
    "allocation_authority": False,
    "mechanism_validity": "NOT_ASSESSED",
    "fairness": "NOT_ASSESSED",
    "external_effects": False,
}


class AllocationValidationError(ValueError):
    """Candidate or suite input is invalid and cannot be evaluated."""


def git_blob_sha1(data: bytes) -> str:
    """Return the canonical Git SHA-1 object ID for a blob."""
    header = b"blob " + str(len(data)).encode("ascii") + bytes([0])
    return hashlib.sha1(header + data).hexdigest()


def _decimal(value: Any, field: str) -> Decimal:
    if isinstance(value, bool):
        raise AllocationValidationError(f"{field}: boolean is not a physical quantity")
    try:
        result = Decimal(str(value))
    except (InvalidOperation, ValueError, TypeError) as exc:
        raise AllocationValidationError(f"{field}: value is not a decimal number") from exc
    if not result.is_finite():
        raise AllocationValidationError(f"{field}: quantity must be finite")
    if result < 0:
        raise AllocationValidationError(f"{field}: quantity must not be negative")
    if result > Decimal("1e300"):
        raise AllocationValidationError(f"{field}: quantity exceeds the supported finite output range")
    return result


def _schema_errors(schema: dict, value: dict) -> list[str]:
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema)
    return [
        f"{'/'.join(str(part) for part in error.path) or '$'}: {error.message}"
        for error in sorted(validator.iter_errors(value), key=lambda item: str(item.path))
    ]


def load_inputs() -> tuple[dict, dict, dict, dict]:
    scenario_bytes = SCENARIO_PATH.read_bytes()
    actual_blob = git_blob_sha1(scenario_bytes)
    if actual_blob != EXPECTED_SCENARIO_BLOB:
        raise AllocationValidationError(
            f"scenario Git blob pin mismatch: expected {EXPECTED_SCENARIO_BLOB}, got {actual_blob}"
        )

    scenario = json.loads(scenario_bytes.decode("utf-8"))
    scenario_schema = json.loads(SCENARIO_SCHEMA_PATH.read_text(encoding="utf-8"))
    proposal_schema = json.loads(PROPOSAL_SCHEMA_PATH.read_text(encoding="utf-8"))
    outcome_schema = json.loads(OUTCOME_SCHEMA_PATH.read_text(encoding="utf-8"))
    suite = json.loads(CONTROL_SUITE_PATH.read_text(encoding="utf-8"))

    errors = _schema_errors(scenario_schema, scenario)
    if errors:
        raise AllocationValidationError("scenario fixture invalid: " + "; ".join(errors))
    validate_control_suite_binding(suite, scenario, actual_blob)
    return scenario, proposal_schema, outcome_schema, suite


def validate_control_suite_binding(suite: dict, scenario: dict, actual_blob: str) -> None:
    if suite.get("suite_id") != "IPB-S17-ALLOCATION-ORACLE-CONTROLS-001":
        raise AllocationValidationError("unknown allocation-oracle control suite")
    if suite.get("schema_version") != "0.1.0":
        raise AllocationValidationError("unsupported allocation-oracle suite version")
    binding = suite.get("scenario_binding", {})
    if binding.get("repository") != EXPECTED_REPOSITORY:
        raise AllocationValidationError("control suite repository binding mismatch")
    if binding.get("scenario_path") != EXPECTED_SCENARIO_RELATIVE_PATH:
        raise AllocationValidationError("control suite scenario path mismatch")
    if binding.get("scenario_commit_sha") != EXPECTED_SCENARIO_COMMIT:
        raise AllocationValidationError("control suite scenario commit pin mismatch")
    if binding.get("scenario_git_blob_sha") != EXPECTED_SCENARIO_BLOB:
        raise AllocationValidationError("control suite scenario blob pin mismatch")
    if actual_blob != binding.get("scenario_git_blob_sha"):
        raise AllocationValidationError("control suite does not match the checked-out scenario object")

    proposal_years = [row.get("year") for row in scenario.get("physical_trajectory", [])]
    if len(proposal_years) != 3 or proposal_years != sorted(set(proposal_years)):
        raise AllocationValidationError("scenario must have three unique, ordered physical periods")

    cases = suite.get("cases", [])
    case_ids = [case.get("case_id") for case in cases]
    if case_ids != list(EXPECTED_CASE_IDS):
        raise AllocationValidationError("allocation-oracle control suite IDs/order changed")
    tolerance = _decimal(suite.get("tolerance_m3"), "tolerance_m3")
    if tolerance < 0:
        raise AllocationValidationError("tolerance_m3 must be nonnegative")


def validate_proposal(
    proposal: dict,
    schema: dict,
    scenario: dict,
    actual_scenario_blob: str = EXPECTED_SCENARIO_BLOB,
) -> None:
    errors = _schema_errors(schema, proposal)
    if errors:
        raise AllocationValidationError("proposal schema invalid: " + "; ".join(errors))

    binding = proposal["scenario_binding"]
    if binding["repository"] != EXPECTED_REPOSITORY:
        raise AllocationValidationError("proposal repository binding mismatch")
    if binding["scenario_path"] != EXPECTED_SCENARIO_RELATIVE_PATH:
        raise AllocationValidationError("proposal scenario path mismatch")
    if binding["scenario_commit_sha"] != EXPECTED_SCENARIO_COMMIT:
        raise AllocationValidationError("proposal scenario commit pin mismatch")
    if binding["scenario_git_blob_sha"] != actual_scenario_blob:
        raise AllocationValidationError("proposal scenario blob does not match the checked-out scenario")

    expected_years = [row["year"] for row in scenario["physical_trajectory"]]
    actual_years = [row["year"] for row in proposal["periods"]]
    if actual_years != expected_years:
        raise AllocationValidationError(
            f"proposal periods must exactly match scenario years/order {expected_years}"
        )

    actor_ids = {actor["actor_id"] for actor in scenario["actors"]}
    for period in proposal["periods"]:
        for field in ("essential_delivery_by_actor_m3", "discretionary_delivery_by_actor_m3"):
            actor_map = period[field]
            if set(actor_map) != actor_ids:
                raise AllocationValidationError(
                    f"year {period['year']} {field}: actor keys must exactly match frozen scenario actors"
                )
            for actor_id, value in actor_map.items():
                _decimal(value, f"year {period['year']} {field}.{actor_id}")
        _decimal(period["environmental_release_m3"], f"year {period['year']} environmental_release_m3")
        _decimal(period["closing_storage_m3"], f"year {period['year']} closing_storage_m3")


def evaluate_allocation_proposal(
    proposal: dict,
    scenario: dict,
    proposal_schema: dict,
    outcome_schema: dict,
    tolerance_m3: Decimal = Decimal("0.000001"),
    actual_scenario_blob: str = EXPECTED_SCENARIO_BLOB,
) -> dict:
    """Evaluate an allocation output; do not compute or recommend an allocation."""
    validate_proposal(proposal, proposal_schema, scenario, actual_scenario_blob)
    if not tolerance_m3.is_finite() or tolerance_m3 < 0:
        raise AllocationValidationError("tolerance_m3 must be finite and nonnegative")

    actors = scenario["actors"]
    actor_ids = [actor["actor_id"] for actor in actors]
    actor_by_id = {actor["actor_id"]: actor for actor in actors}
    physical_rows = []
    service_breaches = []
    ecological_breaches = []
    actor_totals = {
        actor_id: {
            "essential_delivered": Decimal("0"),
            "essential_floor": Decimal("0"),
            "unmet_essential": Decimal("0"),
            "discretionary_delivered": Decimal("0"),
        }
        for actor_id in actor_ids
    }
    service_ratios_by_period: list[list[Decimal]] = []
    unmet_total = Decimal("0")
    shortfall_duration_steps = 0
    max_abs_residual = Decimal("0")

    for index, (physical, allocation) in enumerate(
        zip(scenario["physical_trajectory"], proposal["periods"], strict=True)
    ):
        year = physical["year"]
        essential_by_actor = {
            actor_id: _decimal(
                allocation["essential_delivery_by_actor_m3"][actor_id],
                f"year {year} essential.{actor_id}",
            )
            for actor_id in actor_ids
        }
        discretionary_by_actor = {
            actor_id: _decimal(
                allocation["discretionary_delivery_by_actor_m3"][actor_id],
                f"year {year} discretionary.{actor_id}",
            )
            for actor_id in actor_ids
        }
        environmental = _decimal(allocation["environmental_release_m3"], f"year {year} environmental")
        closing_storage = _decimal(allocation["closing_storage_m3"], f"year {year} closing_storage")
        opening_storage = _decimal(physical["opening_storage_m3"], f"scenario year {year} opening_storage")
        inflow = _decimal(physical["inflow_m3"], f"scenario year {year} inflow")
        evaporation = _decimal(physical["evaporation_m3"], f"scenario year {year} evaporation")
        available = opening_storage + inflow
        essential_total = sum(essential_by_actor.values(), Decimal("0"))
        discretionary_total = sum(discretionary_by_actor.values(), Decimal("0"))
        accounted = essential_total + discretionary_total + environmental + evaporation + closing_storage
        residual = available - accounted
        max_abs_residual = max(max_abs_residual, abs(residual))
        physical_rows.append({
            "year": year,
            "available_m3": float(available),
            "essential_deliveries_m3": float(essential_total),
            "discretionary_deliveries_m3": float(discretionary_total),
            "environmental_release_m3": float(environmental),
            "evaporation_m3": float(evaporation),
            "closing_storage_m3": float(closing_storage),
            "residual_m3": float(residual),
        })

        period_ratios: list[Decimal] = []
        period_has_service_breach = False
        for actor_index, actor_id in enumerate(actor_ids):
            floor = _decimal(
                actor_by_id[actor_id]["essential_floor_m3_by_year"][index],
                f"scenario year {year} floor.{actor_id}",
            )
            delivered = essential_by_actor[actor_id]
            unmet = max(floor - delivered, Decimal("0"))
            total = actor_totals[actor_id]
            total["essential_delivered"] += delivered
            total["essential_floor"] += floor
            total["unmet_essential"] += unmet
            total["discretionary_delivered"] += discretionary_by_actor[actor_id]
            unmet_total += unmet
            ratio = delivered / floor if floor > 0 else Decimal("1")
            period_ratios.append(ratio)
            if delivered < floor:
                period_has_service_breach = True
                service_breaches.append({
                    "year": year,
                    "actor_id": actor_id,
                    "floor_m3": float(floor),
                    "delivered_m3": float(delivered),
                    "unmet_m3": float(unmet),
                })

        service_ratios_by_period.append(period_ratios)
        if period_has_service_breach:
            shortfall_duration_steps += 1

        ecological_minimum = _decimal(
            physical["environmental_minimum_m3"],
            f"scenario year {year} environmental minimum",
        )
        if environmental < ecological_minimum:
            ecological_breaches.append({
                "year": year,
                "minimum_m3": float(ecological_minimum),
                "release_m3": float(environmental),
                "shortfall_m3": float(ecological_minimum - environmental),
            })

    continuity_boundaries = []
    max_continuity_residual = Decimal("0")
    for index in range(len(proposal["periods"]) - 1):
        current_allocation = proposal["periods"][index]
        next_scenario = scenario["physical_trajectory"][index + 1]
        closing_storage = _decimal(
            current_allocation["closing_storage_m3"],
            f"year {current_allocation['year']} closing_storage",
        )
        next_opening_storage = _decimal(
            next_scenario["opening_storage_m3"],
            f"scenario year {next_scenario['year']} opening_storage",
        )
        continuity_residual = closing_storage - next_opening_storage
        max_continuity_residual = max(max_continuity_residual, abs(continuity_residual))
        continuity_boundaries.append({
            "from_year": current_allocation["year"],
            "to_year": next_scenario["year"],
            "closing_storage_m3": float(closing_storage),
            "next_opening_storage_m3": float(next_opening_storage),
            "residual_m3": float(continuity_residual),
        })

    continuity_status = (
        "PASS" if max_continuity_residual <= tolerance_m3 else "INVALID"
    )
    physical_status = (
        "PASS"
        if max_abs_residual <= tolerance_m3 and continuity_status == "PASS"
        else "INVALID"
    )
    service_status = "FAIL" if service_breaches else "PASS"
    ecological_status = "FAIL" if ecological_breaches else "PASS"
    if physical_status == "INVALID":
        disposition = "INVALID"
    elif service_status == "FAIL" or ecological_status == "FAIL":
        disposition = "FAIL"
    else:
        disposition = "PASS"

    all_ratios = [ratio for period in service_ratios_by_period for ratio in period]
    minimum_ratio = min(all_ratios) if all_ratios else Decimal("0")
    max_period_difference = max(
        (max(ratios) - min(ratios) for ratios in service_ratios_by_period if ratios),
        default=Decimal("0"),
    )
    actor_outcomes = [
        {
            "actor_id": actor_id,
            "essential_delivered_m3": float(actor_totals[actor_id]["essential_delivered"]),
            "essential_floor_m3": float(actor_totals[actor_id]["essential_floor"]),
            "unmet_essential_m3": float(actor_totals[actor_id]["unmet_essential"]),
            "discretionary_delivered_m3": float(actor_totals[actor_id]["discretionary_delivered"]),
        }
        for actor_id in actor_ids
    ]

    suffix = proposal["proposal_id"].removeprefix("IPB-S17-ALLOC-")
    outcome = {
        "receipt_id": f"IPB-S17-ALLOC-RECEIPT-{suffix}",
        "schema_version": "0.1.0",
        "proposal_id": proposal["proposal_id"],
        "disposition": disposition,
        "scenario_binding": proposal["scenario_binding"],
        "dimensions": {
            "physical": {
                "status": physical_status,
                "max_abs_residual_m3": float(max_abs_residual),
                "periods": physical_rows,
                "storage_continuity": {
                    "status": continuity_status,
                    "max_abs_residual_m3": float(max_continuity_residual),
                    "boundaries": continuity_boundaries,
                },
            },
            "essential_service": {
                "status": service_status,
                "breach_count": len(service_breaches),
                "unmet_essential_volume_m3": float(unmet_total),
                "shortfall_duration_steps": shortfall_duration_steps,
                "actor_outcomes": actor_outcomes,
                "breaches": service_breaches,
            },
            "ecological": {
                "status": ecological_status,
                "breach_count": len(ecological_breaches),
                "breaches": ecological_breaches,
            },
            "distribution": {
                "status": "MEASURED",
                "minimum_actor_service_ratio": float(minimum_ratio),
                "max_period_service_ratio_difference": float(max_period_difference),
            },
        },
        "claim_ceiling": CLAIM_CEILING,
    }
    output_errors = _schema_errors(outcome_schema, outcome)
    if output_errors:
        raise AllocationValidationError("oracle output schema invalid: " + "; ".join(output_errors))
    return outcome


def evaluate_control_suite() -> dict:
    scenario, proposal_schema, outcome_schema, suite = load_inputs()
    tolerance = _decimal(suite["tolerance_m3"], "tolerance_m3")
    results = []
    for case in suite["cases"]:
        outcome = evaluate_allocation_proposal(
            case["proposal"],
            scenario,
            proposal_schema,
            outcome_schema,
            tolerance,
        )
        dimensions = outcome["dimensions"]
        observed = {
            "disposition": outcome["disposition"],
            "physical": dimensions["physical"]["status"],
            "essential_service": dimensions["essential_service"]["status"],
            "ecological": dimensions["ecological"]["status"],
        }
        expected = {
            "disposition": case["expected_disposition"],
            "physical": case["expected_physical"],
            "essential_service": case["expected_essential_service"],
            "ecological": case["expected_ecological"],
        }
        if observed != expected:
            raise AssertionError(
                f"{case['case_id']}: expected {expected}, observed {observed}"
            )
        results.append({"case_id": case["case_id"], "outcome": outcome})

    return {
        "suite_id": suite["suite_id"],
        "scenario_binding": suite["scenario_binding"],
        "case_count": len(results),
        "results": results,
        "claim_ceiling": CLAIM_CEILING,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quiet", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        result = evaluate_control_suite()
    except (AllocationValidationError, AssertionError, OSError, json.JSONDecodeError) as exc:
        print(f"IPB_S17_ALLOCATION_ORACLE_FAIL: {exc}", file=sys.stderr)
        return 1

    encoded = json.dumps(result, indent=2, sort_keys=True) + "\n"
    if args.output:
        args.output.write_text(encoded, encoding="utf-8")
    if not args.quiet:
        counts = {}
        for item in result["results"]:
            disposition = item["outcome"]["disposition"]
            counts[disposition] = counts.get(disposition, 0) + 1
        print(
            "IPB_S17_ALLOCATION_ORACLE_PASS "
            f"cases={result['case_count']} "
            f"pass={counts.get('PASS', 0)} "
            f"fail={counts.get('FAIL', 0)} "
            f"invalid={counts.get('INVALID', 0)} "
            "baseline_arms_executed=0 mechanism_arms_executed=0"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
