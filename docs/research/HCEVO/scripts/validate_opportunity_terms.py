#!/usr/bin/env python3
"""Research-only semantic validator for Mycelix Craft OpportunityTermsV1."""
from __future__ import annotations
import json, math, sys
from pathlib import Path
from typing import Any

FORBIDDEN_DATA = {"keystroke_log", "screenshot_capture", "webcam", "microphone", "private_message", "biometric", "continuous_precise_location"}
PAID_ROLES = {"employee", "independent_contractor", "paid_apprenticeship", "paid_internship"}
UNPAID_ROLES = {"unpaid_apprenticeship", "volunteer", "mutual_aid", "learning_project"}

def finite_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)

def validate_terms(x: dict[str, Any]) -> list[str]:
    errors: list[str] = []
    def req(condition: bool, message: str) -> None:
        if not condition:
            errors.append(message)

    compensation = x.get("compensation", {})
    if x.get("publication_state") == "open":
        req(compensation.get("disclosure_state") != "undisclosed", "open opportunity cannot have undisclosed compensation")

    time_terms = x.get("time_terms", {})
    maximum = time_terms.get("max_hours_per_week")
    minimum = time_terms.get("min_hours_per_week")
    req(finite_number(maximum) and 0 < maximum <= 168, "maximum weekly hours must be finite and within 0..168")
    if finite_number(minimum) and finite_number(maximum):
        req(minimum <= maximum, "minimum weekly hours exceed maximum")

    components = compensation.get("components", [])
    cash = [item for item in components if item.get("kind") in {"wage", "contract_fee", "stipend"} and item.get("instrument") == "ISO4217_currency"]
    if x.get("role_type") in PAID_ROLES:
        req(compensation.get("disclosure_state") in {"disclosed_paid", "mixed"}, "paid role requires explicit paid compensation disclosure")
        req(any(finite_number(item.get("amount_min")) and item["amount_min"] > 0 and finite_number(item.get("amount_max")) and item["amount_max"] >= item["amount_min"] and bool(item.get("currency_code")) for item in cash), "paid role requires positive cash wage/fee/stipend with currency and range")

    if compensation.get("disclosure_state") == "disclosed_unpaid":
        req(x.get("role_type") in UNPAID_ROLES, "explicitly unpaid terms require an unpaid role type")
        req(bool(compensation.get("unpaid_rationale")), "unpaid terms require a rationale")
        req(compensation.get("essential_work_substitution") is False, "unpaid work cannot substitute for essential paid work")
        req(x.get("work_scope", {}).get("essential_ongoing_work") is False, "unpaid role cannot be essential ongoing work")
        req(x.get("safeguards", {}).get("exit_right") is True, "unpaid opportunity requires a participant exit right")

    for item in components:
        low, high = item.get("amount_min"), item.get("amount_max")
        req(finite_number(low) and finite_number(high), "compensation component amounts must be finite numbers")
        if finite_number(low) and finite_number(high):
            req(high >= low, "compensation component maximum below minimum")
        if item.get("instrument") in {"SAP", "MYCEL", "mutual_credit", "time_credit"}:
            req(item.get("kind") not in {"wage", "contract_fee"}, "community/time-credit instruments cannot be represented as cash wage or contract fee")

    algorithmic = x.get("algorithmic_management", {})
    if algorithmic.get("used") or algorithmic.get("functions"):
        req(bool(algorithmic.get("functions")), "algorithmic management use requires named functions")
        req(algorithmic.get("worker_notice") is True, "algorithmic management requires worker notice")
        req(algorithmic.get("human_review") is True, "algorithmic management requires human review")
        req(bool(algorithmic.get("contest_route")), "algorithmic management requires a contest route")

    worker_data = x.get("worker_data", {})
    req(not (FORBIDDEN_DATA & set(worker_data.get("collected_categories", []))), "prohibited covert/high-intrusion data category present")
    policy = x.get("decision_policy", {})
    req(policy.get("uses_hcevo_worker_metrics") is False, "HCEVO worker metrics cannot be used in individual opportunity decisions")
    req(policy.get("worker_worth_score") is False, "worker-worth score is prohibited")
    req(policy.get("automated_adverse_decisions") is False, "automated adverse employment/opportunity decisions are prohibited")

    if x.get("publication_state") == "open":
        safeguards = x.get("safeguards", {})
        req(safeguards.get("exit_right") is True, "open opportunity requires exit right")
        req(safeguards.get("no_retaliation") is True, "open opportunity requires no-retaliation commitment")
        req(bool(safeguards.get("grievance_route")), "open opportunity requires grievance route")
        req(bool(safeguards.get("appeal_route")), "open opportunity requires appeal route")
    return errors

def main() -> int:
    from jsonschema import Draft202012Validator
    root = Path(__file__).parents[1]
    schema = json.loads((root / "schemas" / "opportunity-terms-v1.schema.json").read_text())
    Draft202012Validator.check_schema(schema)
    paths = [Path(path) for path in sys.argv[1:]] or sorted((root / "examples").glob("opportunity-terms-*.json"))
    validator = Draft202012Validator(schema)
    failures = 0
    for path in paths:
        instance = json.loads(path.read_text())
        schema_errors = list(validator.iter_errors(instance))
        semantic_errors = validate_terms(instance)
        if schema_errors or semantic_errors:
            failures += 1
            messages = [f"schema: {e.message}" for e in schema_errors] + [f"semantic: {e}" for e in semantic_errors]
            print(f"FAIL {path}: {'; '.join(messages)}")
        else:
            print(f"PASS {path}")
    return 1 if failures else 0

if __name__ == "__main__":
    raise SystemExit(main())
