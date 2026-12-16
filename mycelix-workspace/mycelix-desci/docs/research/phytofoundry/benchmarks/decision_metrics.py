"""Dependency-free metrics for prospective fruit-selection experiments."""
from __future__ import annotations
from math import sqrt
from typing import Iterable, Sequence

def _finite(values: Iterable[float], name: str) -> list[float]:
    vals = [float(value) for value in values]
    if not vals or any(not (value == value and abs(value) != float("inf")) for value in vals):
        raise ValueError(f"{name} must contain finite values")
    return vals

def top_k_enrichment(ranked_ids: Sequence[str], outcomes: dict[str, float], k: int) -> dict[str, float]:
    """Top-quartile hit rate and enrichment; not a prediction-accuracy metric."""
    if len(set(ranked_ids)) != len(ranked_ids):
        raise ValueError("ranked_ids contains duplicates")
    if not outcomes or not set(ranked_ids).issubset(outcomes):
        raise ValueError("every ranked candidate must have an observed outcome")
    if k <= 0 or k > len(ranked_ids):
        raise ValueError("k must be between 1 and the number ranked")
    values = _finite(outcomes.values(), "outcomes")
    threshold = sorted(values)[max(0, int(0.75 * (len(values) - 1)))]
    selected = [outcomes[candidate] for candidate in ranked_ids[:k]]
    selected_rate = sum(value >= threshold for value in selected) / k
    overall_rate = sum(value >= threshold for value in values) / len(values)
    return {
        "top_quartile_threshold": threshold,
        "selected_hit_rate": selected_rate,
        "random_expected_hit_rate": overall_rate,
        "enrichment": selected_rate / overall_rate,
    }

def selection_gain(selected: Iterable[float], candidate_pool: Iterable[float]) -> float:
    chosen, pool = _finite(selected, "selected"), _finite(candidate_pool, "candidate_pool")
    if len(chosen) > len(pool):
        raise ValueError("selected set cannot exceed candidate pool size")
    return sum(chosen) / len(chosen) - sum(pool) / len(pool)

def selection_regret(selected: Iterable[float], candidate_pool: Iterable[float]) -> float:
    chosen, pool = _finite(selected, "selected"), _finite(candidate_pool, "candidate_pool")
    if len(chosen) > len(pool):
        raise ValueError("selected set cannot exceed candidate pool size")
    oracle = sorted(pool, reverse=True)[:len(chosen)]
    return sum(oracle) / len(oracle) - sum(chosen) / len(chosen)

def interval_coverage(observed: Iterable[float], lower: Iterable[float], upper: Iterable[float]) -> float:
    y, lo, hi = _finite(observed, "observed"), _finite(lower, "lower"), _finite(upper, "upper")
    if not (len(y) == len(lo) == len(hi)):
        raise ValueError("observed/lower/upper lengths differ")
    if any(low > high for low, high in zip(lo, hi)):
        raise ValueError("lower interval bound exceeds upper bound")
    return sum(low <= value <= high for value, low, high in zip(y, lo, hi)) / len(y)

def rmsep(observed: Iterable[float], predicted: Iterable[float]) -> float:
    y, pred = _finite(observed, "observed"), _finite(predicted, "predicted")
    if len(y) != len(pred):
        raise ValueError("observed/predicted lengths differ")
    return sqrt(sum((a-b)**2 for a, b in zip(y, pred)) / len(y))

def external_error_degradation(reference_rmsep: float, external_rmsep: float) -> float:
    if reference_rmsep <= 0 or external_rmsep < 0:
        raise ValueError("reference RMSEP must be > 0 and external RMSEP >= 0")
    return external_rmsep / reference_rmsep - 1.0

def mass_balance_closure(component_masses: dict[str, float], input_mass: float, required_components: Sequence[str]) -> dict[str, float]:
    """All required fractions must be measured; missing fractions are not zero."""
    if input_mass <= 0:
        raise ValueError("input_mass must be > 0")
    missing = [name for name in required_components if name not in component_masses or component_masses[name] is None]
    if missing:
        raise ValueError(f"unmeasured mass fractions cannot be assumed zero: {missing}")
    values = _finite((component_masses[name] for name in required_components), "component_masses")
    if any(value < 0 for value in values):
        raise ValueError("component masses cannot be negative")
    recovered = sum(values)
    return {
        "input_mass": input_mass,
        "recovered_mass": recovered,
        "closure_fraction": recovered / input_mass,
        "unaccounted_mass": input_mass - recovered,
    }

def effective_biological_n(records: Iterable[dict]) -> int:
    """Count unique biological parent units, not fruits or technical injections."""
    ids = set()
    for record in records:
        replicate = record.get("replicate", {})
        if replicate.get("replicate_class") == "biological":
            entity = record.get("entity", {})
            unit_id = replicate.get("biological_parent_entity_id") or entity.get("entity_id")
            if unit_id:
                ids.add(unit_id)
    return len(ids)

def assert_group_disjoint(train_records: Iterable[dict], test_records: Iterable[dict]) -> None:
    """Fail if biological parent/entity IDs overlap between train and test."""
    def groups(records):
        result = set()
        for record in records:
            replicate, entity = record.get("replicate", {}), record.get("entity", {})
            key = replicate.get("biological_parent_entity_id") or entity.get("entity_id")
            if key:
                result.add(key)
        return result
    overlap = groups(train_records) & groups(test_records)
    if overlap:
        raise ValueError(f"biological groups leak across train/test: {sorted(overlap)}")
