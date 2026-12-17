"""Bounded arithmetic cross-check for JMP 2025 safely-managed water criteria.

This is not the official JMP trend-estimation process. It consumes already
estimated component proportions and applies the published minimum-of-three
aggregation rule to frozen, explicitly scoped inputs.
"""
from __future__ import annotations

import math
import re
from typing import Any


CRITERIA = ("on_premises", "available_when_needed", "free_from_contamination")
SCOPES = {"COUNTRY", "REGIONAL_GLOBAL"}


def _fraction(value: Any) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(float(value)) and 0.0 <= value <= 1.0
    except (OverflowError, TypeError, ValueError):
        return False


def _binding_ok(binding: Any) -> bool:
    return (
        isinstance(binding, dict)
        and isinstance(binding.get("profile_id"), str)
        and bool(binding["profile_id"])
        and isinstance(binding.get("profile_sha256"), str)
        and re.fullmatch(r"[0-9a-f]{64}", binding["profile_sha256"]) is not None
    )


def aggregate_jmp_2025_safely_managed_components(
    *,
    scope: str,
    improved_source_population_share: Any,
    criterion_share_among_improved: dict[str, Any],
    criterion_data_available: dict[str, bool],
    country_relevant_population_coverage_fraction: Any | None,
    regional_criterion_data_coverage_fraction: dict[str, Any] | None,
    method_binding: dict[str, Any],
) -> dict[str, Any]:
    """Apply published JMP 2025 minimum-of-three arithmetic to supplied trends.

    The input criterion proportions must already be estimated using a documented
    method and share the same population, geography, reference year and scope.
    This helper does not fit OLS regressions, choose observations, impute missing
    criteria, make country consultations or produce an official JMP estimate.

    COUNTRY: requires at least 80% data coverage of the relevant population.
    REGIONAL_GLOBAL: requires at least 30% coverage for each safely-managed
    criterion among the relevant improved-drinking-water population.
    The separate JMP 50% coverage rule for regional/global basic services is not
    applied here because this component calculates safely-managed service only.
    """
    result: dict[str, Any] = {
        "evaluator": "jmp_2025_safely_managed_aggregation_component_v0.1",
        "status": "BLOCKED",
        "scope": scope,
        "improved_source_population_share": None,
        "criterion_population_shares": {},
        "safely_managed_population_share": None,
        "limiting_criterion": None,
        "criterion_data_availability": criterion_data_available,
        "country_relevant_population_coverage_fraction": country_relevant_population_coverage_fraction,
        "regional_criterion_data_coverage_fraction": regional_criterion_data_coverage_fraction,
        "method_binding": method_binding,
        "input_errors": [],
        "notes": [
            "Arithmetic component only; not the complete official JMP estimation and country consultation pipeline.",
            "No trend regression, imputation, urban/rural modelling, or population projection is performed.",
            "The minimum of the three criteria is non-compensatory; it is not a weighted mean.",
        ],
        "claim_ceiling": "JMP_2025_SAFELY_MANAGED_COMPONENT_ARITHMETIC_CROSSCHECK_ONLY",
    }

    if scope not in SCOPES:
        result["input_errors"].append("scope must be COUNTRY or REGIONAL_GLOBAL")
    if not _fraction(improved_source_population_share):
        result["input_errors"].append("improved_source_population_share must be a finite fraction in [0,1]")
    if not _binding_ok(method_binding):
        result["input_errors"].append("method_binding requires profile_id and lowercase SHA-256 digest")
    if not isinstance(criterion_share_among_improved, dict):
        result["input_errors"].append("criterion_share_among_improved must be an object")
    if not isinstance(criterion_data_available, dict):
        result["input_errors"].append("criterion_data_available must be an object")
    else:
        for criterion in CRITERIA:
            if type(criterion_data_available.get(criterion)) is not bool:
                result["input_errors"].append(f"criterion_data_available.{criterion} must be boolean")
    if isinstance(criterion_share_among_improved, dict):
        for criterion in CRITERIA:
            if criterion in criterion_share_among_improved and not _fraction(criterion_share_among_improved[criterion]):
                result["input_errors"].append(f"{criterion} criterion share must be a finite fraction in [0,1]")
    if scope == "COUNTRY" and regional_criterion_data_coverage_fraction is not None:
        result["input_errors"].append("regional criterion coverage must be null for country scope")
    if scope == "REGIONAL_GLOBAL" and country_relevant_population_coverage_fraction is not None:
        result["input_errors"].append("country population coverage must be null for regional/global scope")
    if result["input_errors"]:
        return result

    quality_available = criterion_data_available["free_from_contamination"]
    access_or_availability = (
        criterion_data_available["on_premises"]
        or criterion_data_available["available_when_needed"]
    )
    if not quality_available or not access_or_availability:
        result["status"] = "NOT_ELIGIBLE_UNDER_PUBLISHED_JMP_DATA_REQUIREMENT"
        result["notes"].append(
            "JMP 2025 reports safely-managed drinking-water estimates only where water-quality data and at least one of accessibility or availability are available."
        )
        return result

    if scope == "COUNTRY":
        if not _fraction(country_relevant_population_coverage_fraction):
            result["input_errors"].append("country relevant-population coverage must be a finite fraction in [0,1]")
            return result
        if country_relevant_population_coverage_fraction < 0.80:
            result["status"] = "BELOW_JMP_COUNTRY_COVERAGE_GATE"
            result["notes"].append("JMP 2025 country-level estimates require data for at least 80% of the relevant population.")
            return result
    else:
        if not isinstance(regional_criterion_data_coverage_fraction, dict):
            result["input_errors"].append("regional_criterion_data_coverage_fraction is required for regional/global scope")
            return result
        for criterion in CRITERIA:
            coverage = regional_criterion_data_coverage_fraction.get(criterion)
            if not _fraction(coverage):
                result["input_errors"].append(f"regional coverage for {criterion} must be a finite fraction in [0,1]")
        if result["input_errors"]:
            return result
        if any(regional_criterion_data_coverage_fraction[c] < 0.30 for c in CRITERIA):
            result["status"] = "BELOW_JMP_REGIONAL_CRITERION_COVERAGE_GATE"
            result["notes"].append("JMP 2025 regional/global safely-managed criteria require data coverage for at least 30% of the regional population using improved drinking water.")
            return result

    missing = [criterion for criterion in CRITERIA if not criterion_data_available[criterion]]
    missing_values = [criterion for criterion in CRITERIA if criterion not in criterion_share_among_improved]
    if missing or missing_values:
        result["status"] = "INDETERMINATE_COMPONENTS_INCOMPLETE"
        result["notes"].append(
            "This arithmetic cross-check requires all three estimated criterion shares. The module does not infer, impute or set a missing criterion to zero/pass; consult the full JMP method and published estimate metadata."
        )
        return result

    improved_share = float(improved_source_population_share)
    population_shares = {
        criterion: improved_share * float(criterion_share_among_improved[criterion])
        for criterion in CRITERIA
    }
    limiting = min(population_shares, key=population_shares.get)
    result.update({
        "status": "AGGREGATED_COMPONENT_NOT_OFFICIAL_ESTIMATE",
        "improved_source_population_share": improved_share,
        "criterion_population_shares": population_shares,
        "safely_managed_population_share": population_shares[limiting],
        "limiting_criterion": limiting,
    })
    return result
