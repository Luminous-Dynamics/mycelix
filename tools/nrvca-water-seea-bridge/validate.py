#!/usr/bin/env python3
"""Validate the synthetic NRVCA / SEEA-Water crosswalk fixture.

This standard-library validator checks the schema subset used by the fixture
and cross-account conservation / identity invariants. It is not an official
SEEA or SNA compiler and does not load real South African source data.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from datetime import date
from pathlib import Path
from typing import Any

ALLOWED_DISPOSITIONS = {"BLOCKED", "INDETERMINATE", "NOT_ESTIMABLE"}


class ValidationError(ValueError):
    pass


def _matches_type(value: Any, expected: Any) -> bool:
    types = expected if isinstance(expected, list) else [expected]
    for kind in types:
        if kind == "object" and isinstance(value, dict):
            return True
        if kind == "array" and isinstance(value, list):
            return True
        if kind == "string" and isinstance(value, str):
            return True
        if kind == "boolean" and isinstance(value, bool):
            return True
        if kind == "integer" and isinstance(value, int) and not isinstance(value, bool):
            return True
        if kind == "number" and isinstance(value, (int, float)) and not isinstance(value, bool):
            return True
        if kind == "null" and value is None:
            return True
    return False


def validate_schema_subset(value: Any, schema: dict[str, Any], path: str = "$") -> list[str]:
    errors: list[str] = []
    if "const" in schema and value != schema["const"]:
        errors.append(f"{path}: expected constant {schema['const']!r}")
    if "enum" in schema and value not in schema["enum"]:
        errors.append(f"{path}: value {value!r} is not in enum")
    if "type" in schema and not _matches_type(value, schema["type"]):
        return errors + [f"{path}: expected type {schema['type']!r}"]

    if isinstance(value, str):
        if "pattern" in schema and re.search(schema["pattern"], value) is None:
            errors.append(f"{path}: pattern mismatch")
        if schema.get("format") == "date":
            try:
                date.fromisoformat(value)
            except ValueError:
                errors.append(f"{path}: invalid ISO date")

    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if "minimum" in schema and value < schema["minimum"]:
            errors.append(f"{path}: below minimum")

    if isinstance(value, list):
        if len(value) < schema.get("minItems", 0):
            errors.append(f"{path}: fewer than minItems")
        if schema.get("uniqueItems") and len({json.dumps(x, sort_keys=True) for x in value}) != len(value):
            errors.append(f"{path}: items are not unique")
        if "items" in schema:
            for index, item in enumerate(value):
                errors.extend(validate_schema_subset(item, schema["items"], f"{path}[{index}]"))

    if isinstance(value, dict):
        for required in schema.get("required", []):
            if required not in value:
                errors.append(f"{path}: missing required field {required!r}")
        properties = schema.get("properties", {})
        if schema.get("additionalProperties") is False:
            for key in value:
                if key not in properties:
                    errors.append(f"{path}: unexpected field {key!r}")
        for key, child_schema in properties.items():
            if key in value:
                errors.extend(validate_schema_subset(value[key], child_schema, f"{path}.{key}"))

    return errors


def _sum_flow(flows: list[dict[str, Any]], concept: str) -> float:
    matches = [item["quantity"] for item in flows if item["concept"] == concept]
    if len(matches) != 1:
        raise ValidationError(f"expected exactly one {concept!r} flow, found {len(matches)}")
    return matches[0]


def validate_semantics(scenario: dict[str, Any], hostile: dict[str, Any]) -> list[str]:
    errors: list[str] = []

    if scenario.get("evidence_scope") != "synthetic_only":
        errors.append("scenario must remain synthetic_only")
    metadata = scenario.get("metadata", {})
    period = metadata.get("period", {})
    period_id = period.get("period_id")
    period_refs = {
        "physical_accounts": scenario.get("physical_accounts", {}).get("period_ref"),
        "physical_asset_account": scenario.get("physical_asset_account", {}).get("period_ref"),
        "utility_dma_subaccount": scenario.get("utility_dma_subaccount", {}).get("period_ref"),
        "economic_accounts": scenario.get("economic_accounts", {}).get("period_ref"),
    }
    for account_name, account_period in period_refs.items():
        if account_period != period_id:
            errors.append(f"{account_name}: period_ref must match scenario period or use an explicit reviewed temporal bridge")
    if period.get("time_basis") == "hydrological_year_october_september":
        try:
            start = date.fromisoformat(period["start"])
            end = date.fromisoformat(period["end"])
            if (start.month, start.day) != (10, 1) or (end.month, end.day) != (9, 30) or end.year != start.year + 1:
                errors.append("hydrological-year period must run from 1 October through 30 September of the next year")
        except (KeyError, ValueError):
            errors.append("hydrological-year boundaries must be valid ISO dates")
    if metadata.get("can_aggregate_nationally") is not False:
        errors.append("single synthetic catchment cannot be aggregated nationally")
    if metadata.get("source_vintage_status") != "synthetic_fixture_no_external_source_bytes_ingested":
        errors.append("fixture must not claim external source-data ingestion")

    physical = scenario.get("physical_accounts", {})
    flows = physical.get("flows", [])
    try:
        abstraction = _sum_flow(flows, "abstraction_from_environment")
        distribution_loss = _sum_flow(flows, "distribution_loss_operational_subaccount")
        supply = _sum_flow(flows, "supply_to_economy")
        household_use = _sum_flow(flows, "use_by_households")
        industry_use = _sum_flow(flows, "use_by_industry")
        return_flow = _sum_flow(flows, "return_flow_to_environment")
        consumptive_use = _sum_flow(flows, "derived_consumptive_use")
        if not math.isclose(abstraction, distribution_loss + supply, abs_tol=1e-9):
            errors.append("abstraction must equal distribution subaccount loss plus supply to economy")
        if not math.isclose(supply, household_use + industry_use, abs_tol=1e-9):
            errors.append("supply to economy must equal household plus industry use")
        if not math.isclose(supply, return_flow + consumptive_use, abs_tol=1e-9):
            errors.append("supply to economy must equal return flow plus derived consumptive use")
    except (KeyError, TypeError, ValidationError) as exc:
        errors.append(f"physical flow identity error: {exc}")

    asset = scenario.get("physical_asset_account", {})
    try:
        if not math.isclose(
            asset["opening_stock_m3"] + asset["net_stock_change_m3"],
            asset["closing_stock_m3"],
            abs_tol=1e-9,
        ):
            errors.append("opening stock plus net stock change must equal closing stock")
    except (KeyError, TypeError) as exc:
        errors.append(f"asset stock account malformed: {exc}")

    dma = scenario.get("utility_dma_subaccount", {})
    try:
        nrv = dma["system_input_m3"] - dma["billed_authorized_consumption_m3"]
        components = (
            dma["unbilled_authorized_consumption_m3"]
            + dma["apparent_losses_m3"]
            + dma["real_losses_m3"]
        )
        gap = nrv - components
        if not math.isclose(nrv, dma["derived_nrw_m3"], abs_tol=1e-9):
            errors.append("DMA NRW must equal system input less billed authorized consumption")
        if not math.isclose(components, dma["classified_nrw_components_m3"], abs_tol=1e-9):
            errors.append("classified NRW components do not reconcile")
        if not math.isclose(gap, dma["unallocated_nrw_component_gap_m3"], abs_tol=1e-9):
            errors.append("unallocated NRW component gap does not reconcile")
        if not math.isclose(gap, dma["water_balance_residual_m3"], abs_tol=1e-9):
            errors.append("the stated NRW component gap must match the separate water-balance residual")
        if dma["catchment_account_equivalence"] is not False:
            errors.append("DMA water audit must not be equated to catchment account")
        expected_closure = "closed" if abs(dma["water_balance_residual_m3"]) <= dma["closure_tolerance_m3"] else "not_closed"
        if dma["closure_status"] != expected_closure:
            errors.append(f"DMA closure status should be {expected_closure!r}")
    except (KeyError, TypeError) as exc:
        errors.append(f"DMA account malformed: {exc}")

    economics = scenario.get("economic_accounts", {})
    production = economics.get("production_accounts", [])
    production_by_id = {item.get("account_id"): item for item in production}
    if len(production_by_id) != len(production):
        errors.append("production account IDs must be unique")
    for item in production:
        try:
            if item["gross_output_minor"] - item["intermediate_consumption_minor"] != item["gross_value_added_minor"]:
                errors.append(f"{item.get('account_id')}: GVA must equal gross output less intermediate consumption")
        except KeyError as exc:
            errors.append(f"production account missing {exc}")

    transactions = economics.get("transactions", [])
    transaction_ids = [item.get("transaction_id") for item in transactions]
    if len(transaction_ids) != len(set(transaction_ids)):
        errors.append("transaction IDs must be unique; buyer/seller sides are roles of one transaction")
    for tx in transactions:
        seller = production_by_id.get(tx.get("seller_id"))
        buyer = production_by_id.get(tx.get("buyer_id"))
        if seller is None or buyer is None:
            errors.append(f"{tx.get('transaction_id')}: seller and buyer must resolve to production accounts")
            continue
        if tx.get("currency") != economics.get("currency"):
            errors.append(f"{tx.get('transaction_id')}: currency mismatch")
        if tx.get("amount_minor", 0) > seller.get("gross_output_minor", -1):
            errors.append(f"{tx.get('transaction_id')}: transaction exceeds seller output")
        if tx.get("amount_minor", 0) > buyer.get("intermediate_consumption_minor", -1):
            errors.append(f"{tx.get('transaction_id')}: purchaser intermediate consumption omits transaction")

    for instrument in economics.get("public_support", []):
        kind = instrument.get("kind")
        if kind == "grant":
            if instrument.get("cash_contribution") is not True or "amount_minor" not in instrument:
                errors.append(f"{instrument.get('instrument_id')}: grant must be explicit cash amount")
            if "notional_minor" in instrument:
                errors.append(f"{instrument.get('instrument_id')}: grant cannot be represented by guarantee notional")
        elif kind == "guarantee":
            if instrument.get("cash_contribution") is not False or "notional_minor" not in instrument:
                errors.append(f"{instrument.get('instrument_id')}: guarantee must be notional, not cash")
            if "amount_minor" in instrument:
                errors.append(f"{instrument.get('instrument_id')}: guarantee cannot be represented as cash amount")
        if instrument.get("counts_as_private_principal") is not False:
            errors.append(f"{instrument.get('instrument_id')}: public support cannot auto-promote to private principal")

    for mapping in scenario.get("crosswalk", []):
        status = mapping.get("mapping_status")
        loss = mapping.get("mapping_loss", "")
        target = mapping.get("target_account")
        if status in {"narrower", "lossy", "not_mappable"} and not loss.strip():
            errors.append(f"{mapping.get('mapping_id')}: non-exact mapping requires a loss report")
        if status == "not_mappable" and target != "none":
            errors.append(f"{mapping.get('mapping_id')}: not_mappable mapping must not name a target account")
        if status == "exact" and target == "none":
            errors.append(f"{mapping.get('mapping_id')}: exact mapping must resolve to an account")

    if scenario.get("claim_disposition", {}).get("official_statistical_status") != "not_claimed":
        errors.append("synthetic fixture cannot claim official statistical status")
    if scenario.get("claim_disposition", {}).get("national_account_claim") != "not_estimable":
        errors.append("one synthetic catchment cannot make a national account claim")
    if scenario.get("claim_disposition", {}).get("causal_additionality") != "not_estimable":
        errors.append("synthetic account identities do not identify causal additionality")

    cases = hostile.get("cases", [])
    ids = [item.get("id") for item in cases]
    if hostile.get("evidence_scope") != "synthetic_only":
        errors.append("hostile panel must remain synthetic_only")
    if hostile.get("count") != len(cases):
        errors.append("hostile count does not match cases")
    if len(ids) != len(set(ids)):
        errors.append("hostile case IDs must be unique")
    if any(item.get("expected_disposition") not in ALLOWED_DISPOSITIONS for item in cases):
        errors.append("hostile panel contains unsupported disposition")

    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", type=Path, required=True)
    parser.add_argument("--schema", type=Path, required=True)
    parser.add_argument("--hostile", type=Path, required=True)
    args = parser.parse_args()
    try:
        scenario = json.loads(args.scenario.read_text(encoding="utf-8"))
        schema = json.loads(args.schema.read_text(encoding="utf-8"))
        hostile = json.loads(args.hostile.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        print(f"INPUT_ERROR: {exc}", file=sys.stderr)
        return 2
    errors = validate_schema_subset(scenario, schema) + validate_semantics(scenario, hostile)
    if errors:
        print("FAIL")
        for error in errors:
            print(f"- {error}")
        return 1
    physical = scenario["physical_accounts"]["flows"]
    dma = scenario["utility_dma_subaccount"]
    accounts = scenario["economic_accounts"]["production_accounts"]
    print("PASS_CUSTOM_SCHEMA_SUBSET_AND_NRVC_ACCOUNT_INVARIANTS")
    print(f"physical_flows={len(physical)}")
    print(f"hostile_cases={len(hostile['cases'])}")
    print(f"catchment_abstraction_m3={_sum_flow(physical, 'abstraction_from_environment')}")
    print(f"catchment_return_flow_m3={_sum_flow(physical, 'return_flow_to_environment')}")
    print(f"dma_nrw_m3={dma['derived_nrw_m3']}")
    print(f"dma_nrw_component_gap_m3={dma['unallocated_nrw_component_gap_m3']}")
    print(f"production_accounts={len(accounts)}")
    print("national_aggregate=NOT_ESTIMABLE")
    print("official_statistical_status=NOT_CLAIMED")
    print("LIMITATION=custom schema subset and synthetic identities only; not a full SEEA/SNA compiler")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
