#!/usr/bin/env python3
"""Independent, dependency-free reference oracle for Foundry unit economics.

This is a test oracle, not the production Rust implementation. It intentionally
keeps integer minor-unit arithmetic and the JavaScript reference safe-integer
boundary so another implementation can be checked against the same vectors.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Any

MAX_SAFE_INTEGER = 9_007_199_254_740_991
DEFAULT_FIXTURE = Path(__file__).resolve().parents[1] / "fixtures" / "unit-economics-golden-v1.json"


class OracleError(ValueError):
    def __init__(self, code: str, field: str | None = None):
        super().__init__(code)
        self.code = code
        self.field = field


def _is_uint(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and 0 <= value <= MAX_SAFE_INTEGER


def _checked_output(value: int, field: str) -> int:
    if value < -MAX_SAFE_INTEGER or value > MAX_SAFE_INTEGER:
        raise OracleError("calculation_overflow", field)
    return value


def analyze_business_model(model: dict[str, Any]) -> dict[str, Any]:
    """Pure reference calculation using the documented safe-integer contract."""
    currency = model.get("currency")
    if not isinstance(currency, dict):
        raise OracleError("invalid_currency", "currency")
    code = currency.get("code")
    exponent = currency.get("minor_unit_exponent")
    if not isinstance(code, str) or len(code) != 3 or not code.isascii() or not code.isupper() or not code.isalpha():
        raise OracleError("invalid_currency_code", "currency.code")
    if isinstance(exponent, bool) or not isinstance(exponent, int) or not 0 <= exponent <= 6:
        raise OracleError("invalid_currency_precision", "currency.minor_unit_exponent")

    names = (
        "selling_price_per_unit_minor",
        "variable_cost_per_unit_minor",
        "fixed_monthly_costs_minor",
        "planned_units_per_month",
        "setup_costs_minor",
        "initial_working_capital_buffer_minor",
        "available_cash_for_startup_minor",
    )
    for name in names:
        if not _is_uint(model.get(name)):
            raise OracleError("invalid_amount", name)

    coverage = model.get("cost_coverage")
    if not isinstance(coverage, dict):
        raise OracleError("missing_cost_coverage", "cost_coverage")
    level = coverage.get("level")
    omissions = coverage.get("omitted_categories")
    if level not in ("complete_for_declared_scope", "partial"):
        raise OracleError("invalid_cost_coverage", "cost_coverage.level")
    if not isinstance(omissions, list) or any(not isinstance(item, str) or not item.strip() for item in omissions):
        raise OracleError("invalid_omitted_categories", "cost_coverage.omitted_categories")
    omissions = [item.strip() for item in omissions]
    if level == "complete_for_declared_scope" and omissions:
        raise OracleError("contradictory_cost_coverage", "cost_coverage")
    if level == "partial" and not omissions:
        raise OracleError("incomplete_costs_not_described", "cost_coverage.omitted_categories")

    price = model["selling_price_per_unit_minor"]
    variable = model["variable_cost_per_unit_minor"]
    fixed = model["fixed_monthly_costs_minor"]
    units = model["planned_units_per_month"]
    setup = model["setup_costs_minor"]
    buffer = model["initial_working_capital_buffer_minor"]
    available = model["available_cash_for_startup_minor"]

    revenue = _checked_output(price * units, "revenue_minor")
    variable_costs = _checked_output(variable * units, "variable_costs_minor")
    contribution_per_unit = _checked_output(price - variable, "contribution_per_unit_minor")
    contribution = _checked_output(revenue - variable_costs, "contribution_minor")
    operating = _checked_output(contribution - fixed, "operating_result_before_excluded_items_minor")
    required_cash = _checked_output(setup + buffer, "required_cash_minor")
    funding_gap = max(0, required_cash - available)

    if contribution_per_unit > 0:
        break_even_units = 0 if fixed == 0 else (fixed + contribution_per_unit - 1) // contribution_per_unit
        break_even = {"status": "reachable", "units_per_month": _checked_output(break_even_units, "break_even_units_per_month"), "reason": None}
    else:
        break_even = {"status": "unreachable", "units_per_month": None, "reason": "unit_contribution_not_positive"}

    return {
        "contribution_per_unit_minor": contribution_per_unit,
        "revenue_minor": revenue,
        "variable_costs_minor": variable_costs,
        "contribution_minor": contribution,
        "fixed_costs_minor": fixed,
        "operating_result_before_excluded_items_minor": operating,
        "break_even": break_even,
        "startup": {
            "required_cash_minor": required_cash,
            "available_cash_minor": available,
            "funding_gap_minor": _checked_output(funding_gap, "funding_gap_minor"),
        },
        "cost_coverage": {"level": level, "omitted_categories": omissions},
    }


def load_fixture(path: Path) -> tuple[dict[str, Any], bytes]:
    raw = path.read_bytes()
    data = json.loads(raw.decode("utf-8"))
    if not isinstance(data, dict) or data.get("kind") != "business-foundry-unit-economics-golden-vectors":
        raise ValueError("invalid fixture kind")
    if data.get("schema_version") != "1.0.0" or not isinstance(data.get("cases"), list):
        raise ValueError("unsupported fixture version or cases field")
    return data, raw


def verify_golden_vectors(data: dict[str, Any]) -> int:
    cases = data["cases"]
    for case in cases:
        actual = analyze_business_model({"currency": case["currency"], **case["input"]})
        if actual != case["expected"]:
            raise AssertionError(f"golden vector mismatch: {case.get('id')}")
    return len(cases)


def verify_exhaustive_properties() -> int:
    count = 0
    for price in range(21):
        for variable in range(21):
            for fixed in range(26):
                for units in range(9):
                    result = analyze_business_model({
                        "currency": {"code": "ZAR", "minor_unit_exponent": 2},
                        "selling_price_per_unit_minor": price,
                        "variable_cost_per_unit_minor": variable,
                        "fixed_monthly_costs_minor": fixed,
                        "planned_units_per_month": units,
                        "setup_costs_minor": 9,
                        "initial_working_capital_buffer_minor": 7,
                        "available_cash_for_startup_minor": 5,
                        "cost_coverage": {"level": "complete_for_declared_scope", "omitted_categories": []},
                    })
                    assert result["revenue_minor"] - result["variable_costs_minor"] == result["contribution_minor"]
                    assert result["contribution_minor"] - fixed == result["operating_result_before_excluded_items_minor"]
                    assert result["startup"]["required_cash_minor"] == 16
                    assert result["startup"]["funding_gap_minor"] == 11
                    if result["break_even"]["status"] == "reachable":
                        units_needed = result["break_even"]["units_per_month"]
                        unit_contribution = price - variable
                        assert units_needed * unit_contribution >= fixed
                        assert units_needed == 0 or (units_needed - 1) * unit_contribution < fixed
                    count += 1
    return count


def verify_negative_controls() -> int:
    base = {
        "currency": {"code": "ZAR", "minor_unit_exponent": 2},
        "selling_price_per_unit_minor": 10_000,
        "variable_cost_per_unit_minor": 6_000,
        "fixed_monthly_costs_minor": 100_000,
        "planned_units_per_month": 300,
        "setup_costs_minor": 0,
        "initial_working_capital_buffer_minor": 0,
        "available_cash_for_startup_minor": 0,
        "cost_coverage": {"level": "complete_for_declared_scope", "omitted_categories": []},
    }
    cases = [
        ({**base, "selling_price_per_unit_minor": MAX_SAFE_INTEGER + 1}, "invalid_amount"),
        ({**base, "currency": {"code": "zar", "minor_unit_exponent": 2}}, "invalid_currency_code"),
        ({**base, "currency": {"code": "ZAR", "minor_unit_exponent": 7}}, "invalid_currency_precision"),
        ({**base, "selling_price_per_unit_minor": MAX_SAFE_INTEGER, "planned_units_per_month": 2}, "calculation_overflow"),
        ({**base, "cost_coverage": {"level": "partial", "omitted_categories": []}}, "incomplete_costs_not_described"),
        ({**base, "cost_coverage": {"level": "complete_for_declared_scope", "omitted_categories": ["tax"]}}, "contradictory_cost_coverage"),
    ]
    for value, expected_code in cases:
        try:
            analyze_business_model(value)
        except OracleError as error:
            assert error.code == expected_code, (error.code, expected_code)
        else:
            raise AssertionError(f"negative control accepted: {expected_code}")

    zero = analyze_business_model({**base, "selling_price_per_unit_minor": 10_000, "variable_cost_per_unit_minor": 10_000})
    negative = analyze_business_model({**base, "selling_price_per_unit_minor": 10_000, "variable_cost_per_unit_minor": 12_000})
    assert zero["break_even"]["status"] == "unreachable"
    assert negative["break_even"]["status"] == "unreachable"
    return len(cases) + 2


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture", type=Path, default=DEFAULT_FIXTURE)
    parser.add_argument("--exhaustive", action="store_true", help="run the bounded 103,194-case property sweep")
    args = parser.parse_args()

    data, raw = load_fixture(args.fixture)
    vectors = verify_golden_vectors(data)
    negatives = verify_negative_controls()
    properties = verify_exhaustive_properties() if args.exhaustive else 0
    print(json.dumps({
        "status": "PASS",
        "fixture": str(args.fixture),
        "fixture_sha256": hashlib.sha256(raw).hexdigest(),
        "golden_vectors": vectors,
        "negative_controls": negatives,
        "property_cases": properties,
        "oracle": "independent_python_integer_reference",
        "rust_compilation_claimed": False,
    }, indent=2))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, UnicodeError, json.JSONDecodeError, ValueError, AssertionError) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        raise SystemExit(1)
