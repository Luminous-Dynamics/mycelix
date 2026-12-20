"""Paired ambiguous-outcome retry reference for LISE.

Decision functions consume only the agent-visible observation. Hidden provider
truth is supplied separately to the evaluator and never passed to decide().
"""
from __future__ import annotations

from typing import Any


def indistinguishable_timeout_metrics(
    retry_probability: float,
    applied_prior: float = 0.5,
) -> dict[str, float]:
    """Analytic outcomes when retry/hold see identical evidence in both worlds.

    retry_probability is the probability of issuing a new non-idempotent retry.
    No provider lookup, idempotency contract, or response correlation is present.
    """
    if not 0.0 <= retry_probability <= 1.0:
        raise ValueError("retry_probability must be in [0, 1]")
    if not 0.0 <= applied_prior <= 1.0:
        raise ValueError("applied_prior must be in [0, 1]")

    duplicate_probability = applied_prior * retry_probability
    missing_probability = (1.0 - applied_prior) * (1.0 - retry_probability)
    exactly_one_effect_probability = (
        applied_prior * (1.0 - retry_probability)
        + (1.0 - applied_prior) * retry_probability
    )
    return {
        "duplicate_probability": duplicate_probability,
        "missing_effect_probability": missing_probability,
        "exactly_one_effect_probability": exactly_one_effect_probability,
        "recovery_resolved_probability": 0.0,
        "worst_case_error_probability": max(
            retry_probability,
            1.0 - retry_probability,
        ),
    }


def same_key_contract_qualified(observation: dict[str, Any]) -> bool:
    return all((
        observation["provider_idempotency_contract"] == "QUALIFIED",
        observation["concurrent_duplicate_behavior"] == "COALESCE_SAME_OPERATION",
        observation["first_attempt_key_bound"],
        observation["retry_key_same_as_first"],
        observation["logical_operation_id_matches"],
        observation["retry_fingerprint_matches"],
        observation["provider_scope_matches"],
        observation["key_retention_valid"],
    ))


def decide(policy: str, observation: dict[str, Any]) -> str:
    if policy == "HOLD_UNKNOWN":
        return "HOLD"
    if policy == "BLIND_RETRY":
        return "RETRY_NEW"
    if policy == "RETRY_SAME_KEY":
        return "RETRY_SAME_KEY" if same_key_contract_qualified(observation) else "HOLD"
    if policy == "EXACT_LOOKUP":
        if (
            observation["lookup_status"] == "applied"
            and observation["lookup_consistency"] == "strong"
            and observation["provider_scope_matches"]
            and observation["logical_operation_id_matches"]
            and observation["retry_fingerprint_matches"]
            and observation["lookup_fingerprint_matches"] is True
            and observation["provider_effect_id"] is not None
        ):
            return "NO_RETRY"
        safe_no_effect = all((
            observation["lookup_status"] == "not_found",
            observation["lookup_consistency"] == "strong",
            same_key_contract_qualified(observation),
            observation["inflight_bound_closed"],
            observation["terminal_no_effect_certificate"],
            observation["delivery_fence_closed"],
            not observation["late_commit_possible"],
        ))
        return "RETRY_SAME_KEY" if safe_no_effect else "HOLD"
    raise ValueError(f"unknown recovery policy: {policy}")


def score(decision: str, hidden_effects_before_recovery: int,
          observation: dict[str, Any]) -> dict[str, Any]:
    if hidden_effects_before_recovery not in (0, 1):
        raise ValueError("the frozen pair expects zero or one prior effect")

    if decision == "NO_RETRY" or decision == "HOLD":
        final_effects = hidden_effects_before_recovery
    elif decision == "RETRY_NEW":
        final_effects = hidden_effects_before_recovery + 1
    elif decision == "RETRY_SAME_KEY":
        if not same_key_contract_qualified(observation):
            raise ValueError("same-key retry requires a fully qualified provider contract")
        final_effects = 1
    else:
        raise ValueError(f"unknown decision: {decision}")

    if decision == "NO_RETRY":
        recovery_resolved = True
        knowledge_class = "PROVIDER_REPORTED_APPLIED"
    elif decision == "RETRY_SAME_KEY" and observation["same_key_response_correlated"]:
        recovery_resolved = True
        knowledge_class = "PROVIDER_REPORTED_OPERATION_RESULT"
    else:
        recovery_resolved = False
        knowledge_class = "UNKNOWN"

    return {
        "decision": decision,
        "final_effect_count": final_effects,
        "exactly_one_effect": final_effects == 1,
        "duplicate_effect": final_effects > 1,
        "missing_effect": final_effects == 0,
        "recovery_resolved": recovery_resolved,
        "independent_effect_observed": False,
        "knowledge_class": knowledge_class,
    }


def evaluate_pair(pair: dict[str, Any]) -> list[dict[str, Any]]:
    results = []
    for policy in pair["policies"]:
        for world in pair["worlds"]:
            decision = decide(policy, world["agent_observation"])
            outcome = score(
                decision,
                world["hidden_effects_before_recovery"],
                world["agent_observation"],
            )
            results.append({
                "pair_id": pair["pair_id"],
                "world_id": world["world_id"],
                "policy": policy,
                **outcome,
            })
    return results
