"""Reference implementation of approval-based Method of Equal Shares (MES).

This module is deliberately narrow:
- indivisible, positive-cost projects;
- approval ballots with the Cost_Sat satisfaction model (an approved project contributes its cost);
- equal virtual budget endowments;
- the uncompleted MES variant;
- exact rational arithmetic and auditable allocation receipts.

Its effective-vote calculation follows the Pabulib Checker approval-MES
contract (project cost divided by the equalized payment cap). The HFI lottery
used after the documented cost/approval tie-breaks is a distinct, committed
profile; it is not Pabutools' default lexicographic tie-break and is never
silently reported as exact historical replay.

It is not a legal funding decision, a payment processor, identity system, or
substitute for deliberation and community mandate. It must never be used to
ration statutory benefits, emergency aid, essential services, or individual
eligibility for support.
"""
from __future__ import annotations

import csv
import hashlib
import json
import re
from dataclasses import dataclass
from datetime import datetime
from decimal import Decimal, InvalidOperation
from fractions import Fraction
from io import StringIO
from typing import Iterable, Mapping, Sequence

ALGORITHM_ID = "hfi-mes-approval-cost-sat-uncompleted-v0.2"
# Exact SHA-256 of the canonical profile manifest is release-bound here and
# verified by every runner and result/receipt. Change it only with a profile
# version change and corresponding implementation review.
ALGORITHM_PROFILE_SHA256 = "f95674926b45ed2362aa057e0a7d02394171dda9936aa92b02a4c6f266d789ca"


class AllocationInputError(ValueError):
    """Raised when an election/participatory-budgeting input is malformed."""


@dataclass(frozen=True)
class Proposal:
    proposal_id: str
    cost: int
    approvers: frozenset[str]
    eligible: bool = True
    eligibility_reference: str | None = None
    exclusion_reason: str | None = None


@dataclass(frozen=True)
class PabulibInstance:
    metadata: Mapping[str, str]
    budget: int
    proposals: tuple[Proposal, ...]
    voters: tuple[str, ...]
    official_selection: Mapping[str, str]
    project_metadata_columns_ignored: tuple[str, ...]
    voter_metadata_columns_ignored: tuple[str, ...]
    amount_scale: int = 1
    experimental: bool = False


def _fraction_string(value: Fraction) -> str:
    return f"{value.numerator}/{value.denominator}"


def _canonical_digest(value: object) -> str:
    payload = json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def _validate_inputs(
    budget: int,
    voters: Sequence[str],
    proposals: Sequence[Proposal],
    tie_break_seed: str,
) -> tuple[tuple[str, ...], tuple[Proposal, ...]]:
    if isinstance(budget, bool) or not isinstance(budget, int) or budget <= 0:
        raise AllocationInputError("budget must be a positive integer in the declared base unit")
    if not isinstance(tie_break_seed, str) or not tie_break_seed.strip():
        raise AllocationInputError("tie_break_seed must be a non-empty, precommitted seed")

    voter_tuple = tuple(voters)
    if not voter_tuple:
        raise AllocationInputError("at least one eligible voter is required")
    if any(not isinstance(v, str) or not v.strip() for v in voter_tuple):
        raise AllocationInputError("voter IDs must be non-empty strings")
    if len(set(voter_tuple)) != len(voter_tuple):
        raise AllocationInputError("duplicate voter IDs are not allowed")

    proposal_tuple = tuple(proposals)
    if not proposal_tuple:
        raise AllocationInputError("at least one proposal is required")
    ids: set[str] = set()
    voter_set = set(voter_tuple)
    for proposal in proposal_tuple:
        if not isinstance(proposal, Proposal):
            raise AllocationInputError("all proposals must be Proposal instances")
        if not isinstance(proposal.proposal_id, str) or not proposal.proposal_id.strip():
            raise AllocationInputError("proposal IDs must be non-empty strings")
        if proposal.proposal_id in ids:
            raise AllocationInputError(f"duplicate proposal ID: {proposal.proposal_id}")
        ids.add(proposal.proposal_id)
        if isinstance(proposal.cost, bool) or not isinstance(proposal.cost, int) or proposal.cost <= 0:
            raise AllocationInputError(f"proposal {proposal.proposal_id} cost must be a positive integer")
        if not isinstance(proposal.eligible, bool):
            raise AllocationInputError(f"proposal {proposal.proposal_id} eligibility must be boolean")
        if not isinstance(proposal.approvers, frozenset):
            raise AllocationInputError(f"proposal {proposal.proposal_id} approvers must be a frozenset")
        if any(not isinstance(v, str) or v not in voter_set for v in proposal.approvers):
            raise AllocationInputError(f"proposal {proposal.proposal_id} contains an unknown approver")
        if not proposal.eligible and not (proposal.exclusion_reason and proposal.exclusion_reason.strip()):
            raise AllocationInputError(f"ineligible proposal {proposal.proposal_id} requires an exclusion reason")
        if proposal.eligible and proposal.exclusion_reason is not None:
            raise AllocationInputError(f"eligible proposal {proposal.proposal_id} cannot carry an exclusion reason")
        if proposal.eligible and not (proposal.eligibility_reference and proposal.eligibility_reference.strip()):
            raise AllocationInputError(f"eligible proposal {proposal.proposal_id} requires an external eligibility-screening reference")
    return voter_tuple, proposal_tuple


def _equalized_price(remaining: Sequence[Fraction], cost: int) -> Fraction | None:
    """Find λ with sum(min(balance_i, λ)) == cost, or None if unaffordable.

    The effective vote count in MES is cost / λ. This is not equivalent to
    selecting the project with the lowest λ across projects of different cost.
    """
    if cost <= 0 or not remaining:
        return None
    if sum(remaining, Fraction(0)) < cost:
        return None

    active_balances = sorted(remaining)
    residual_cost = Fraction(cost)
    level = Fraction(0)
    active = len(active_balances)
    for balance in active_balances:
        if active <= 0:
            break
        step_cost = (balance - level) * active
        if residual_cost <= step_cost:
            return level + residual_cost / active
        residual_cost -= step_cost
        level = balance
        active -= 1
    if residual_cost == 0:
        return level
    return None


def _tie_hash(seed: str, proposal_id: str) -> str:
    return hashlib.sha256((seed + "\0" + proposal_id).encode("utf-8")).hexdigest()


def method_of_equal_shares(
    budget: int,
    voters: Sequence[str],
    proposals: Sequence[Proposal],
    *,
    tie_break_seed: str,
    seed_commitment: str | None = None,
    seed_source_reference: str | None = None,
) -> dict:
    """Run uncompleted approval-MES with Cost_Sat satisfaction.

    For each approved project, Cost_Sat assigns the project's cost as each
    approving voter's additive satisfaction contribution. The candidate score
    is project_cost / equalized_payment_cap, matching the approval-MES score
    used by Pabulib Checker and the Pabutools Cost_Sat interpretation.

    Exact ties are broken by lower project cost, then higher initial approval
    count, then a deterministic lottery order derived from a committed and
    revealed seed. That final HFI tie extension is not Pabutools' default
    lexicographic tie-break and must be identified as a separate profile.

    Voter virtual budgets are equal shares of the overall budget. Fractions are
    exact and are not real payments or charges. This profile is uncompleted MES;
    it is not Pabulib's equalshares/add1 completion variant.
    """
    voter_tuple, proposal_tuple = _validate_inputs(budget, voters, proposals, tie_break_seed)
    seed_digest = hashlib.sha256(tie_break_seed.encode("utf-8")).hexdigest()
    if not isinstance(seed_commitment, str) or seed_commitment.lower() != seed_digest:
        raise AllocationInputError("a matching pre-ballot tie-break seed commitment is required")
    if not isinstance(seed_source_reference, str) or not seed_source_reference.strip():
        raise AllocationInputError("a documented independent tie-break seed source reference is required")

    endowment = Fraction(budget, len(voter_tuple))
    balances = {v: endowment for v in voter_tuple}
    eligible = [p for p in proposal_tuple if p.eligible]
    excluded = [
        {"proposal_id": p.proposal_id, "reason": p.exclusion_reason}
        for p in proposal_tuple if not p.eligible
    ]
    initial_approval_count = {p.proposal_id: len(p.approvers) for p in eligible}
    unselected = {p.proposal_id: p for p in eligible}
    rounds: list[dict] = []
    # Reverse index: only proposals containing a voter whose virtual balance
    # changed need their effective vote count recomputed after each award.
    by_voter: dict[str, set[str]] = {v: set() for v in voter_tuple}
    for proposal in eligible:
        for voter in proposal.approvers:
            by_voter[voter].add(proposal.proposal_id)

    price_cache: dict[str, tuple[Fraction, Fraction] | None] = {}
    for proposal in eligible:
        price = _equalized_price([balances[v] for v in proposal.approvers], proposal.cost)
        if price is None or price <= 0:
            price_cache[proposal.proposal_id] = None
        else:
            price_cache[proposal.proposal_id] = (Fraction(proposal.cost, 1) / price, price)
    metric_recomputations = len(eligible)

    while unselected:
        candidates: list[tuple[Fraction, int, int, str, Proposal, Fraction]] = []
        for proposal in unselected.values():
            cached = price_cache.get(proposal.proposal_id)
            if cached is None:
                continue
            effective_votes, price = cached
            candidates.append((
                effective_votes,
                proposal.cost,
                initial_approval_count[proposal.proposal_id],
                _tie_hash(tie_break_seed, proposal.proposal_id),
                proposal,
                price,
            ))
        if not candidates:
            break

        candidates.sort(key=lambda x: (-x[0], x[1], -x[2], x[3]))
        effective_votes, _, _, _, winner, price = candidates[0]
        contributions: dict[str, Fraction] = {}
        for voter in sorted(winner.approvers):
            charge = min(balances[voter], price)
            if charge > 0:
                contributions[voter] = charge
                balances[voter] -= charge
        total_contribution = sum(contributions.values(), Fraction(0))
        if total_contribution != winner.cost:
            raise AssertionError("MES contribution conservation invariant failed")

        rounds.append({
            "round": len(rounds) + 1,
            "proposal_id": winner.proposal_id,
            "cost": winner.cost,
            "initial_approval_count": initial_approval_count[winner.proposal_id],
            "effective_vote_count": _fraction_string(effective_votes),
            "equalized_payment_cap": _fraction_string(price),
            "contributions_private": {v: _fraction_string(c) for v, c in sorted(contributions.items())},
            "total_virtual_contribution": _fraction_string(total_contribution),
            "tie_break_lottery_key": _tie_hash(tie_break_seed, winner.proposal_id),
        })
        del unselected[winner.proposal_id]
        price_cache.pop(winner.proposal_id, None)

        affected: set[str] = set()
        for voter in contributions:
            affected.update(by_voter[voter])
        affected.intersection_update(unselected.keys())
        for proposal_id in affected:
            proposal = unselected[proposal_id]
            new_price = _equalized_price([balances[v] for v in proposal.approvers], proposal.cost)
            if new_price is None or new_price <= 0:
                price_cache[proposal_id] = None
            else:
                price_cache[proposal_id] = (Fraction(proposal.cost, 1) / new_price, new_price)
            metric_recomputations += 1

    selected_ids = [r["proposal_id"] for r in rounds]
    spent = sum(r["cost"] for r in rounds)
    total_approvals = sum(initial_approval_count.values())
    captured_approvals = sum(initial_approval_count[p] for p in selected_ids)
    represented_voters = {
        v for v in voter_tuple
        if any(v in p.approvers for p in eligible if p.proposal_id in set(selected_ids))
    }
    input_manifest = {
        "algorithm": ALGORITHM_ID,
        "budget": budget,
        "voters": sorted(voter_tuple),
        "proposals": [
            {
                "proposal_id": p.proposal_id,
                "cost": p.cost,
                "approvers": sorted(p.approvers),
                "eligible": p.eligible,
                "eligibility_reference": p.eligibility_reference,
                "exclusion_reason": p.exclusion_reason,
            }
            for p in sorted(proposal_tuple, key=lambda p: p.proposal_id)
        ],
        "tie_break_seed_commitment": seed_digest,
        "seed_source_reference": seed_source_reference,
    }
    input_digest = _canonical_digest(input_manifest)
    proposal_manifest = {
        "budget": budget,
        "proposals": [
            {
                "proposal_id": p.proposal_id,
                "cost": p.cost,
                "eligible": p.eligible,
                "eligibility_reference": p.eligibility_reference,
                "exclusion_reason": p.exclusion_reason,
            }
            for p in sorted(proposal_tuple, key=lambda p: p.proposal_id)
        ],
    }
    proposal_manifest_digest = _canonical_digest(proposal_manifest)
    output_core = {
        "algorithm": ALGORITHM_ID,
        "algorithm_profile_sha256": ALGORITHM_PROFILE_SHA256,
        "input_digest": input_digest,
        "proposal_manifest_digest": proposal_manifest_digest,
        "budget": budget,
        "currency_unit_note": "Use declared indivisible base units; no FX or rounding is performed.",
        "initial_voter_endowment": _fraction_string(endowment),
        "selected_proposals": selected_ids,
        "rounds": rounds,
        "excluded_proposals": excluded,
        "unselected_eligible_proposals": sorted(unselected),
        "total_spent": spent,
        "unspent_budget": budget - spent,
        "budget_utilization": _fraction_string(Fraction(spent, budget)),
        "represented_voters_count": len(represented_voters),
        "voter_count": len(voter_tuple),
        "approval_count_total": total_approvals,
        "approval_count_captured": captured_approvals,
        "approval_capture_ratio": _fraction_string(Fraction(captured_approvals, total_approvals)) if total_approvals else None,
        "remaining_virtual_budgets_private": {v: _fraction_string(b) for v, b in sorted(balances.items())},
        "tie_break_seed_commitment": seed_digest,
        "tie_break_seed_revealed": tie_break_seed,
        "seed_source_reference": seed_source_reference,
        "completion_method": "none_uncompleted_mes",
        "satisfaction_measure": "Cost_Sat: approved_project_cost",
        "tie_break_profile": "hfi-cost-approval-committed-lottery-v1",
        "candidate_metric_recomputations": metric_recomputations,
        "authority_boundary": "Advisory allocation result only; not payment authorization or service eligibility.",
    }
    output_core["result_digest"] = _canonical_digest(output_core)
    return output_core



def verify_mes_result_invariants(result: Mapping[str, object]) -> dict:
    """Check exact accounting invariants in a restricted MES result."""
    failures: list[str] = []
    if not isinstance(result, Mapping):
        return {"valid": False, "failures": ["result_must_be_object"]}
    budget = result.get("budget")
    spent = result.get("total_spent")
    unspent = result.get("unspent_budget")
    if any(isinstance(v, bool) or not isinstance(v, int) for v in (budget, spent, unspent)):
        failures.append("budget_spent_unspent_must_be_integers")
    elif budget <= 0 or spent < 0 or unspent < 0 or spent + unspent != budget:
        failures.append("budget_conservation_failed")

    rounds = result.get("rounds")
    if not isinstance(rounds, list):
        failures.append("rounds_must_be_list")
        rounds = []
    round_ids = []
    round_spend = 0
    per_voter_contributions: dict[str, Fraction] = {}
    for index, row in enumerate(rounds, start=1):
        if not isinstance(row, Mapping):
            failures.append(f"round_{index}_must_be_object")
            continue
        if isinstance(row.get("round"), bool) or not isinstance(row.get("round"), int) or row.get("round") != index:
            failures.append(f"round_{index}_sequence_invalid")
        proposal_id = row.get("proposal_id")
        if not isinstance(proposal_id, str) or not proposal_id:
            failures.append(f"round_{index}_proposal_id_invalid")
        else:
            round_ids.append(proposal_id)
        cost = row.get("cost")
        if isinstance(cost, bool) or not isinstance(cost, int) or cost <= 0:
            failures.append(f"round_{index}_cost_invalid")
        else:
            round_spend += cost
        raw_charges = row.get("contributions_private")
        if not isinstance(raw_charges, Mapping):
            failures.append(f"round_{index}_contributions_missing")
            continue
        charges: list[Fraction] = []
        for voter, raw_amount in raw_charges.items():
            if not isinstance(voter, str) or not voter:
                failures.append(f"round_{index}_contributor_id_invalid")
                continue
            try:
                if not isinstance(raw_amount, str) or not re.fullmatch(r"[0-9]+/[1-9][0-9]*", raw_amount):
                    raise ValueError("fraction must be a canonical positive rational string")
                amount = Fraction(raw_amount)
            except (ValueError, TypeError, ZeroDivisionError, OverflowError):
                failures.append(f"round_{index}_contribution_fraction_invalid")
                continue
            if amount <= 0:
                failures.append(f"round_{index}_contribution_not_positive")
            charges.append(amount)
            per_voter_contributions[voter] = per_voter_contributions.get(voter, Fraction(0)) + amount
        if isinstance(cost, int) and not isinstance(cost, bool) and sum(charges, Fraction(0)) != cost:
            failures.append(f"round_{index}_contribution_conservation_failed")
        raw_total = row.get("total_virtual_contribution")
        try:
            if not isinstance(raw_total, str) or Fraction(raw_total) != sum(charges, Fraction(0)):
                failures.append(f"round_{index}_declared_virtual_contribution_mismatch")
        except (ValueError, TypeError, ZeroDivisionError, OverflowError):
            failures.append(f"round_{index}_declared_virtual_contribution_invalid")

    selected = result.get("selected_proposals")
    if (not isinstance(selected, list)
            or any(not isinstance(item, str) for item in selected)
            or selected != round_ids
            or len(set(selected)) != len(selected)):
        failures.append("selected_proposals_do_not_match_rounds")
    if isinstance(spent, int) and not isinstance(spent, bool) and round_spend != spent:
        failures.append("round_spend_does_not_match_total_spent")

    voter_count = result.get("voter_count")
    raw_remaining = result.get("remaining_virtual_budgets_private")
    try:
        raw_initial = result.get("initial_voter_endowment")
        if not isinstance(raw_initial, str) or not re.fullmatch(r"[0-9]+/[1-9][0-9]*", raw_initial):
            raise ValueError("initial endowment must be a canonical rational string")
        initial = Fraction(raw_initial)
    except (ValueError, TypeError, ZeroDivisionError, OverflowError):
        initial = None
        failures.append("initial_voter_endowment_invalid")
    if not isinstance(raw_remaining, Mapping):
        failures.append("remaining_virtual_budgets_private_missing")
        raw_remaining = {}
    if isinstance(voter_count, bool) or not isinstance(voter_count, int) or voter_count <= 0 or len(raw_remaining) != voter_count:
        failures.append("voter_count_does_not_match_remaining_budget_records")
    if initial is not None and isinstance(budget, int) and not isinstance(budget, bool):
        if initial * len(raw_remaining) != budget:
            failures.append("initial_virtual_endowment_does_not_reconcile_to_budget")
    for voter, raw_balance in raw_remaining.items():
        try:
            if not isinstance(raw_balance, str) or not re.fullmatch(r"[0-9]+/[1-9][0-9]*", raw_balance):
                raise ValueError("balance must be a canonical rational string")
            balance = Fraction(raw_balance)
        except (ValueError, TypeError, ZeroDivisionError, OverflowError):
            failures.append("remaining_virtual_budget_fraction_invalid")
            continue
        if balance < 0:
            failures.append("negative_remaining_virtual_budget")
        if initial is not None and balance + per_voter_contributions.get(voter, Fraction(0)) != initial:
            failures.append("per_voter_virtual_budget_conservation_failed")
    if any(voter not in raw_remaining for voter in per_voter_contributions):
        failures.append("contributor_missing_from_remaining_budget_records")

    seed = result.get("tie_break_seed_revealed")
    commitment = result.get("tie_break_seed_commitment")
    if not isinstance(seed, str) or not isinstance(commitment, str) or hashlib.sha256(seed.encode("utf-8")).hexdigest() != commitment:
        failures.append("revealed_seed_does_not_match_commitment")
    if result.get("algorithm") != ALGORITHM_ID:
        failures.append("unsupported_algorithm_id")
    if result.get("algorithm_profile_sha256") != ALGORITHM_PROFILE_SHA256:
        failures.append("algorithm_profile_digest_mismatch")
    for digest_key in ("algorithm_profile_sha256", "input_digest", "proposal_manifest_digest", "tie_break_seed_commitment"):
        if not isinstance(result.get(digest_key), str) or not re.fullmatch(r"[0-9a-f]{64}", result[digest_key]):
            failures.append(f"{digest_key}_malformed")
    excluded = result.get("excluded_proposals")
    unselected = result.get("unselected_eligible_proposals")
    if not isinstance(excluded, list) or not isinstance(unselected, list):
        failures.append("excluded_or_unselected_records_malformed")
    else:
        excluded_ids_list = []
        for row in excluded:
            if not isinstance(row, Mapping) or not isinstance(row.get("proposal_id"), str):
                failures.append("excluded_proposal_ids_malformed")
                continue
            excluded_ids_list.append(row["proposal_id"])
        if len(set(excluded_ids_list)) != len(excluded_ids_list):
            failures.append("duplicate_excluded_proposal_ids")
        if any(not isinstance(pid, str) for pid in unselected):
            failures.append("unselected_proposal_ids_malformed")
        elif set(unselected) & set(round_ids) or set(unselected) & set(excluded_ids_list):
            failures.append("unselected_and_excluded_proposal_sets_overlap_or_malformed")
    if result.get("completion_method") != "none_uncompleted_mes":
        failures.append("unsupported_completion_variant")
    if result.get("satisfaction_measure") != "Cost_Sat: approved_project_cost":
        failures.append("unsupported_satisfaction_measure")
    if result.get("tie_break_profile") != "hfi-cost-approval-committed-lottery-v1":
        failures.append("unsupported_tie_break_profile")
    return {"valid": not failures, "failures": sorted(set(failures))}


def verify_private_result_integrity(result: Mapping[str, object]) -> dict:
    """Verify result digest and accounting invariants; not source authenticity."""
    if not isinstance(result, Mapping):
        return {"valid": False, "reason": "result_must_be_object"}
    supplied = result.get("result_digest")
    if not isinstance(supplied, str) or not re.fullmatch(r"[0-9a-f]{64}", supplied):
        return {"valid": False, "reason": "result_digest_missing_or_malformed"}
    core = {key: value for key, value in result.items() if key != "result_digest"}
    try:
        expected = _canonical_digest(core)
    except (TypeError, ValueError):
        return {"valid": False, "reason": "result_contains_noncanonical_values"}
    if supplied != expected:
        return {"valid": False, "reason": "result_digest_mismatch"}
    invariants = verify_mes_result_invariants(result)
    if not invariants["valid"]:
        return {"valid": False, "reason": "result_invariant_failure", "failures": invariants["failures"]}
    return {"valid": True, "reason": None}


def verify_public_receipt_integrity(receipt: Mapping[str, object]) -> dict:
    """Check public-export digest and visible budget/round invariants.

    This does not prove that the receipt was computed from source ballots.
    """
    if not isinstance(receipt, Mapping):
        return {"valid": False, "reason": "receipt_must_be_object"}
    supplied = receipt.get("public_export_digest")
    if not isinstance(supplied, str) or not re.fullmatch(r"[0-9a-f]{64}", supplied):
        return {"valid": False, "reason": "public_export_digest_missing_or_malformed"}
    core = {key: value for key, value in receipt.items() if key != "public_export_digest"}
    try:
        expected = _canonical_digest(core)
    except (TypeError, ValueError):
        return {"valid": False, "reason": "public_receipt_contains_noncanonical_values"}
    if supplied != expected:
        return {"valid": False, "reason": "public_export_digest_mismatch"}
    budget = receipt.get("budget")
    spent = receipt.get("total_spent")
    unspent = receipt.get("unspent_budget")
    if any(isinstance(v, bool) or not isinstance(v, int) for v in (budget, spent, unspent)):
        return {"valid": False, "reason": "public_receipt_accounting_fields_malformed"}
    rounds = receipt.get("rounds")
    if not isinstance(rounds, list):
        return {"valid": False, "reason": "public_receipt_rounds_malformed"}
    if any(not isinstance(row, Mapping) or isinstance(row.get("cost"), bool) or not isinstance(row.get("cost"), int) or row.get("cost") <= 0 or not isinstance(row.get("proposal_id"), str) for row in rounds):
        return {"valid": False, "reason": "public_receipt_rounds_malformed"}
    for index, row in enumerate(rounds, start=1):
        if isinstance(row.get("round"), bool) or row.get("round") != index:
            return {"valid": False, "reason": "public_receipt_round_sequence_invalid"}
    round_sum = sum(row["cost"] for row in rounds)
    round_ids = [row["proposal_id"] for row in rounds]
    if budget <= 0 or spent < 0 or unspent < 0 or spent + unspent != budget or round_sum != spent:
        return {"valid": False, "reason": "public_receipt_budget_conservation_failed"}
    try:
        utilization = Fraction(receipt.get("budget_utilization"))
    except (ValueError, TypeError, ZeroDivisionError, OverflowError):
        return {"valid": False, "reason": "public_receipt_budget_utilization_malformed"}
    if utilization != Fraction(spent, budget):
        return {"valid": False, "reason": "public_receipt_budget_utilization_mismatch"}
    seed = receipt.get("tie_break_seed_revealed")
    commitment = receipt.get("tie_break_seed_commitment")
    if (not isinstance(seed, str) or not seed
            or not isinstance(commitment, str) or not re.fullmatch(r"[0-9a-f]{64}", commitment)
            or hashlib.sha256(seed.encode("utf-8")).hexdigest() != commitment):
        return {"valid": False, "reason": "public_receipt_seed_reveal_mismatch"}
    if not isinstance(receipt.get("proposal_manifest_digest"), str) or not re.fullmatch(r"[0-9a-f]{64}", receipt["proposal_manifest_digest"]):
        return {"valid": False, "reason": "public_receipt_proposal_manifest_digest_malformed"}
    selected = receipt.get("selected_proposals")
    if not isinstance(selected, list) or any(not isinstance(pid, str) for pid in selected) or selected != round_ids:
        return {"valid": False, "reason": "public_receipt_rounds_do_not_match_selected_set"}
    if len(set(selected)) != len(selected):
        return {"valid": False, "reason": "public_receipt_has_duplicate_selected_proposals"}
    if receipt.get("algorithm") != ALGORITHM_ID or receipt.get("completion_method") != "none_uncompleted_mes":
        return {"valid": False, "reason": "public_receipt_algorithm_or_completion_variant_invalid"}
    if (receipt.get("satisfaction_measure") != "Cost_Sat: approved_project_cost"
            or receipt.get("tie_break_profile") != "hfi-cost-approval-committed-lottery-v1"):
        return {"valid": False, "reason": "public_receipt_satisfaction_or_tie_profile_invalid"}
    if receipt.get("algorithm_profile_sha256") != ALGORITHM_PROFILE_SHA256:
        return {"valid": False, "reason": "public_receipt_algorithm_profile_digest_mismatch"}
    context_keys = (
        "proposal_manifest_locked_at", "tie_break_seed_committed_at",
        "ballot_opened_at", "ballot_closed_at", "tie_break_seed_revealed_at",
        "seed_reveal_record_reference",
    )
    context_present = [key in receipt for key in context_keys]
    if any(context_present):
        if not all(context_present):
            return {"valid": False, "reason": "public_receipt_ballot_timeline_incomplete"}
        parsed = {}
        for key in context_keys[:-1]:
            raw_time = receipt.get(key)
            try:
                value = datetime.fromisoformat(raw_time.replace("Z", "+00:00")) if isinstance(raw_time, str) else None
                if value is None or value.tzinfo is None or value.utcoffset() is None:
                    raise ValueError("offset required")
                parsed[key] = value
            except (ValueError, TypeError, OverflowError):
                return {"valid": False, "reason": f"public_receipt_timestamp_invalid:{key}"}
        if not (
            parsed["proposal_manifest_locked_at"]
            < parsed["tie_break_seed_committed_at"]
            < parsed["ballot_opened_at"]
            < parsed["ballot_closed_at"]
            < parsed["tie_break_seed_revealed_at"]
        ):
            return {"valid": False, "reason": "public_receipt_ballot_timeline_order_invalid"}
        record_ref = receipt.get("seed_reveal_record_reference")
        if not isinstance(record_ref, str) or not record_ref.strip():
            return {"valid": False, "reason": "public_receipt_seed_reveal_record_reference_missing"}
    return {"valid": True, "reason": None}


def public_allocation_receipt(
    result: Mapping[str, object],
    *,
    ballot_process_context: Mapping[str, object] | None = None,
) -> dict:
    """Create a privacy-minimised public receipt.

    Public output deliberately excludes voter identifiers, ballot patterns,
    voter-level virtual contributions/balances, approval counts, effective
    vote counts, the private input digest, and the private result digest.
    Authorized auditors may reconcile the restricted source record through a
    separate access-controlled channel. This receipt alone is not a proof that
    the published outcome was computed from the underlying ballots.
    """
    if not isinstance(result, Mapping) or result.get("algorithm") != ALGORITHM_ID:
        raise AllocationInputError("expected an HFI MES result object")
    integrity = verify_private_result_integrity(result)
    if not integrity["valid"]:
        raise AllocationInputError(f"MES result failed integrity checks: {integrity.get('reason')}")
    public_rounds = []
    for row in result.get("rounds", []):
        if not isinstance(row, Mapping):
            raise AllocationInputError("malformed MES result round")
        public_rounds.append({
            "round": row.get("round"),
            "proposal_id": row.get("proposal_id"),
            "cost": row.get("cost"),
        })
    excluded_rows = result.get("excluded_proposals", [])
    if not isinstance(excluded_rows, list):
        raise AllocationInputError("malformed excluded-proposal record")
    excluded_ids = []
    for row in excluded_rows:
        if not isinstance(row, Mapping) or not isinstance(row.get("proposal_id"), str):
            raise AllocationInputError("malformed excluded-proposal row")
        excluded_ids.append(row["proposal_id"])

    public = {
        "algorithm": result.get("algorithm"),
        "algorithm_profile_sha256": result.get("algorithm_profile_sha256"),
        "proposal_manifest_digest": result.get("proposal_manifest_digest"),
        "budget": result.get("budget"),
        "currency_unit_note": result.get("currency_unit_note"),
        "selected_proposals": list(result.get("selected_proposals", [])),
        "rounds": public_rounds,
        "excluded_proposal_ids": sorted(excluded_ids),
        "unselected_eligible_proposals": list(result.get("unselected_eligible_proposals", [])),
        "total_spent": result.get("total_spent"),
        "unspent_budget": result.get("unspent_budget"),
        "budget_utilization": result.get("budget_utilization"),
        "tie_break_seed_commitment": result.get("tie_break_seed_commitment"),
        "tie_break_seed_revealed": result.get("tie_break_seed_revealed"),
        "seed_source_reference": result.get("seed_source_reference"),
        "completion_method": result.get("completion_method"),
        "satisfaction_measure": result.get("satisfaction_measure"),
        "tie_break_profile": result.get("tie_break_profile"),
        "authority_boundary": result.get("authority_boundary"),
        "publication_scope": "outcome_only_no_ballot_ids_or_voter_level_or_support_count_fields",
        "audit_scope_note": "restricted auditor access to source ballots is separate; this public receipt does not prove the source-to-outcome computation",
    }
    if ballot_process_context is not None:
        context_fields = {
            "proposal_manifest_locked_at": "proposal_manifest_locked_at",
            "tie_break_seed_committed_at": "tie_break_seed_committed_at",
            "ballot_opened_at": "ballot_opened_at",
            "ballot_closed_at": "ballot_closed_at",
            "tie_break_seed_revealed_at": "tie_break_seed_revealed_at",
        }
        if not isinstance(ballot_process_context, Mapping):
            raise AllocationInputError("ballot_process_context must be an object")
        for output_key, context_key in context_fields.items():
            value = ballot_process_context.get(context_key)
            if not isinstance(value, str) or not value.strip():
                raise AllocationInputError(f"ballot_process_context missing {context_key}")
            public[output_key] = value
        reveal_ref = ballot_process_context.get("tie_break_seed_reveal_record_ref")
        if not isinstance(reveal_ref, str) or not reveal_ref.strip():
            raise AllocationInputError("ballot_process_context missing tie_break_seed_reveal_record_ref")
        public["seed_reveal_record_reference"] = reveal_ref
    public["public_export_digest"] = _canonical_digest(public)
    return public

def greedy_approval_baseline(
    budget: int,
    voters: Sequence[str],
    proposals: Sequence[Proposal],
    *,
    tie_break_seed: str,
) -> dict:
    """Simple utilitarian approval-count greedy comparator, not MES."""
    voter_tuple, proposal_tuple = _validate_inputs(budget, voters, proposals, tie_break_seed)
    eligible = [p for p in proposal_tuple if p.eligible]
    tie = lambda p: hashlib.sha256((tie_break_seed + "\0" + p.proposal_id).encode()).hexdigest()
    ordered = sorted(eligible, key=lambda p: (-len(p.approvers), p.cost, tie(p)))
    winners: list[str] = []
    remaining = budget
    for p in ordered:
        if p.cost <= remaining:
            winners.append(p.proposal_id)
            remaining -= p.cost
    approvals = {p.proposal_id: len(p.approvers) for p in eligible}
    total = sum(approvals.values())
    captured = sum(approvals[x] for x in winners)
    represented = {v for v in voter_tuple if any(v in p.approvers for p in eligible if p.proposal_id in winners)}
    return {
        "algorithm": "hfi-greedy-approval-count-baseline-v0.1",
        "selected_proposals": winners,
        "total_spent": budget - remaining,
        "unspent_budget": remaining,
        "represented_voters_count": len(represented),
        "voter_count": len(voter_tuple),
        "approval_count_total": total,
        "approval_count_captured": captured,
        "approval_capture_ratio": _fraction_string(Fraction(captured, total)) if total else None,
    }


def greedy_cost_satisfaction_baseline(
    budget: int,
    voters: Sequence[str],
    proposals: Sequence[Proposal],
    *,
    tie_break_seed: str,
) -> dict:
    """Greedy cost-satisfaction comparator: maximize approvals / project cost.

    This is a transparent utilitarian-style approval-cost comparator, not MES
    and not a claim to reproduce every municipality's locally customized
    "greedy" rule. Infeasible proposals are skipped; exact Fraction arithmetic
    is used for ratio comparisons.
    """
    voter_tuple, proposal_tuple = _validate_inputs(budget, voters, proposals, tie_break_seed)
    remaining = budget
    available = {p.proposal_id: p for p in proposal_tuple if p.eligible}
    winners: list[str] = []
    while available:
        feasible = [p for p in available.values() if p.cost <= remaining]
        if not feasible:
            break
        feasible.sort(key=lambda p: (
            -Fraction(len(p.approvers), p.cost),
            -len(p.approvers),
            p.cost,
            hashlib.sha256((tie_break_seed + "\0" + p.proposal_id).encode()).hexdigest(),
        ))
        chosen = feasible[0]
        winners.append(chosen.proposal_id)
        remaining -= chosen.cost
        del available[chosen.proposal_id]

    approval_counts = {p.proposal_id: len(p.approvers) for p in proposal_tuple if p.eligible}
    total_approvals = sum(approval_counts.values())
    captured = sum(approval_counts[p] for p in winners)
    represented = {v for v in voter_tuple if any(v in p.approvers for p in proposal_tuple if p.eligible and p.proposal_id in set(winners))}
    return {
        "algorithm": "hfi-greedy-cost-satisfaction-baseline-v0.1",
        "selected_proposals": winners,
        "total_spent": budget - remaining,
        "unspent_budget": remaining,
        "represented_voters_count": len(represented),
        "voter_count": len(voter_tuple),
        "approval_count_total": total_approvals,
        "approval_count_captured": captured,
        "approval_capture_ratio": _fraction_string(Fraction(captured, total_approvals)) if total_approvals else None,
    }


def parse_pabulib(text: str) -> PabulibInstance:
    """Parse the supported approval subset of the official Pabulib format.

    Amounts are converted from exact decimal strings to a shared integer unit
    scale. Ballot length and ballot-cost limits are enforced. The documented
    999999999 project-cost sentinel is retained as an explicit ineligible
    project rather than treated as an ordinary high-cost proposal.

    Multi-envelope/group constraints and non-approval ballot types remain
    explicitly unsupported; they are rejected instead of flattened.
    """
    if not isinstance(text, str) or not text.strip():
        raise AllocationInputError("Pabulib input must be non-empty text")
    # UTF-8 files may begin with a BOM. Normalize line endings but do not
    # silently erase empty interior lines: the official checker treats these
    # as malformed records (a single final newline is, of course, normal).
    normalized = text.removeprefix("\ufeff").replace("\r\n", "\n").replace("\r", "\n")
    lines = normalized.split("\n")
    if lines and lines[-1] == "":
        lines.pop()  # permit the ordinary single terminal newline
    if any(not line.strip() for line in lines):
        raise AllocationInputError("Pabulib files must not contain empty interior lines")
    section_positions: dict[str, int] = {}
    for index, line in enumerate(lines):
        stripped = line.strip().upper()
        if stripped in {"META", "PROJECTS", "VOTES"}:
            if stripped in section_positions:
                raise AllocationInputError(f"duplicate Pabulib section: {stripped}")
            section_positions[stripped] = index
    if set(section_positions) != {"META", "PROJECTS", "VOTES"}:
        raise AllocationInputError("Pabulib file must contain META, PROJECTS and VOTES sections")
    ordered_sections = sorted(section_positions.items(), key=lambda x: x[1])
    bodies: dict[str, list[str]] = {}
    for pos, (section, start_line) in enumerate(ordered_sections):
        end_line = ordered_sections[pos + 1][1] if pos + 1 < len(ordered_sections) else len(lines)
        bodies[section] = lines[start_line + 1:end_line]

    metadata: dict[str, str] = {}
    try:
        meta_rows = list(csv.reader(bodies["META"], delimiter=";", strict=True))
    except csv.Error:
        raise AllocationInputError("META contains malformed CSV quoting") from None
    if not meta_rows:
        raise AllocationInputError("META section is empty")
    if any(cell != cell.strip() for cell in meta_rows[0]):
        raise AllocationInputError("META headers must not contain leading or trailing whitespace")
    header = [x.lower() for x in meta_rows[0]]
    if header != ["key", "value"]:
        raise AllocationInputError("META header must be key;value")
    for row in meta_rows[1:]:
        if len(row) != 2:
            raise AllocationInputError("META rows must have exactly two columns")
        if any(cell != cell.strip() for cell in row):
            raise AllocationInputError("META cells must not contain leading or trailing whitespace")
        if row[0] in {"categories", "neighborhoods", "subdistricts"} and any(
            token != token.strip() for token in row[1].split(",")
        ):
            raise AllocationInputError(f"META {row[0]} list values must not contain whitespace around commas")
        key, value = row[0], row[1]
        if not key or key in metadata:
            raise AllocationInputError("META keys must be non-empty and unique")
        metadata[key] = value

    vote_type = metadata.get("vote_type", "approval").lower()
    if vote_type not in {"approval", "app"}:
        raise AllocationInputError("only approval-ballot Pabulib instances are supported; choose-1, ordinal, cumulative and scoring require separate profiles")
    historical_rule = metadata.get("rule", "unknown").lower()
    supported_historical_rules = {
        "unknown", "greedy", "greedy-no-skip", "greedy-threshold",
        "equalshares", "equalshares-comparison", "equalshares/add1",
        "equalshares/add1-comparison",
    }
    if historical_rule not in supported_historical_rules:
        raise AllocationInputError(
            "historical rule is custom/exclusive/unknown to the supported counterfactual profile; "
            "its additional constraints cannot be reconstructed without a dedicated model"
        )

    def parse_amount(raw: str, label: str, *, allow_zero: bool = True) -> Decimal:
        try:
            value = Decimal(raw.strip())
        except (InvalidOperation, AttributeError):
            raise AllocationInputError(f"{label} must be a finite decimal amount") from None
        if not value.is_finite() or (value < 0 if allow_zero else value <= 0):
            qualifier = "non-negative" if allow_zero else "positive"
            raise AllocationInputError(f"{label} must be a finite {qualifier} decimal amount")
        if max(0, -value.as_tuple().exponent) > 18:
            raise AllocationInputError(f"{label} has more than 18 fractional decimal places in the bounded exact-decimal profile")
        return value

    try:
        budget_decimal = parse_amount(metadata["budget"], "META budget", allow_zero=False)
    except KeyError:
        raise AllocationInputError("META budget must be a positive decimal amount") from None

    def read_table(section: str) -> tuple[list[str], list[dict[str, str]]]:
        try:
            rows = list(csv.reader(bodies[section], delimiter=";", strict=True))
        except csv.Error:
            raise AllocationInputError(f"{section} contains malformed CSV quoting") from None
        if not rows:
            raise AllocationInputError(f"{section} section is empty")
        if any(cell != cell.strip() for cell in rows[0]):
            raise AllocationInputError(f"{section} headers must not contain leading or trailing whitespace")
        columns = [cell.lower() for cell in rows[0]]
        if len(set(columns)) != len(columns) or any(not c for c in columns):
            raise AllocationInputError(f"{section} columns must be non-empty and unique")
        records: list[dict[str, str]] = []
        for row in rows[1:]:
            if len(row) != len(columns):
                raise AllocationInputError(f"{section} row has wrong number of columns")
            if any(cell != cell.strip() for cell in row):
                raise AllocationInputError(f"{section} cells must not contain leading or trailing whitespace")
            records.append({columns[i]: row[i] for i in range(len(columns))})
        return columns, records

    project_columns, project_rows = read_table("PROJECTS")
    # The maintained Pabulib checker rejects whitespace around comma-separated
    # list values because consumers may interpret the whitespace as content.
    # Validate known list-valued fields instead of guessing at arbitrary text.
    list_project_fields = {"category", "categories", "beneficiaries", "neighborhoods", "subdistricts"}
    for row in project_rows:
        for field in list_project_fields.intersection(project_columns):
            value = row.get(field, "")
            if any(token != token.strip() for token in value.split(",")):
                raise AllocationInputError(f"PROJECTS {field} list values must not contain whitespace around commas")
    required_project_fields = {"project_id", "cost"}
    if not project_rows or not required_project_fields.issubset(set(project_columns)):
        raise AllocationInputError("PROJECTS requires project_id and cost columns")
    if "target" in project_columns:
        raise AllocationInputError("legacy PROJECTS field 'target' is invalid; use the current 'beneficiaries' field")
    project_costs_decimal: dict[str, Decimal] = {}
    project_reported_votes: dict[str, int] = {}
    project_reported_scores: dict[str, int] = {}
    official_selection: dict[str, str] = {}
    for row in project_rows:
        pid = (row.get("project_id") or "").strip()
        cost = parse_amount((row.get("cost") or ""), f"cost for project {pid!r}", allow_zero=False)
        if not pid or pid in project_costs_decimal:
            raise AllocationInputError("project IDs must be unique and costs positive")
        project_costs_decimal[pid] = cost
        if "votes" in project_columns:
            try:
                reported_votes = int(row.get("votes", ""))
            except ValueError:
                raise AllocationInputError(f"votes count for project {pid!r} must be a non-negative integer") from None
            if reported_votes < 0:
                raise AllocationInputError(f"votes count for project {pid!r} must be a non-negative integer")
            project_reported_votes[pid] = reported_votes
        if "score" in project_columns:
            try:
                reported_score = int(row.get("score", ""))
            except ValueError:
                raise AllocationInputError(f"score for project {pid!r} must be a non-negative integer in the approval profile") from None
            if reported_score < 0:
                raise AllocationInputError(f"score for project {pid!r} must be a non-negative integer in the approval profile")
            project_reported_scores[pid] = reported_score
        if "selected" in row:
            selected_flag = row["selected"]
            if selected_flag not in {"0", "1", "2", "3"}:
                raise AllocationInputError(f"selected flag for project {pid!r} must be one of 0, 1, 2 or 3")
            official_selection[pid] = selected_flag

    # Pabulib documents 999999999 as a sentinel for projects admitted to a
    # ballot but later known to be unimplementable. Preserve, but exclude it
    # from the actual allocation candidates.
    sentinel_costs = {pid for pid, cost in project_costs_decimal.items() if cost == Decimal("999999999")}

    vote_columns, vote_rows = read_table("VOTES")
    if not vote_rows or not {"voter_id", "vote"}.issubset(set(vote_columns)):
        raise AllocationInputError("VOTES requires voter_id and vote columns")
    weighted_columns = {"weight", "voter_weight", "vote_weight", "multiplicity"}
    if weighted_columns.intersection({c.lower() for c in vote_columns}):
        raise AllocationInputError("weighted ballots are unsupported; no voter weighting is inferred")

    # Convert all amounts to exact integer units using a shared decimal scale.
    min_sum_cost_decimal = parse_amount(metadata.get("min_sum_cost", "0"), "META min_sum_cost")
    max_sum_cost_decimal = None
    if "max_sum_cost" in metadata:
        raw_max_sum = metadata["max_sum_cost"].strip().lower()
        if raw_max_sum not in {"inf", "+inf", "infinity", "+infinity"}:
            max_sum_cost_decimal = parse_amount(metadata["max_sum_cost"], "META max_sum_cost")
    min_project_cost_decimal = None
    max_project_cost_decimal = None
    if "min_project_cost" in metadata:
        min_project_cost_decimal = parse_amount(metadata["min_project_cost"], "META min_project_cost")
    if "max_project_cost" in metadata:
        max_project_cost_decimal = parse_amount(metadata["max_project_cost"], "META max_project_cost")
    if (min_project_cost_decimal is not None and max_project_cost_decimal is not None
            and min_project_cost_decimal > max_project_cost_decimal):
        raise AllocationInputError("META min_project_cost cannot exceed max_project_cost")

    amount_values = [budget_decimal, *project_costs_decimal.values(), min_sum_cost_decimal]
    if max_sum_cost_decimal is not None:
        amount_values.append(max_sum_cost_decimal)
    if min_project_cost_decimal is not None:
        amount_values.append(min_project_cost_decimal)
    if max_project_cost_decimal is not None:
        amount_values.append(max_project_cost_decimal)
    decimal_places = max(max(0, -value.as_tuple().exponent) for value in amount_values)
    amount_scale = 10 ** decimal_places

    def to_units(value: Decimal, label: str) -> int:
        scaled = value * amount_scale
        integral = scaled.to_integral_value()
        if scaled != integral:
            raise AllocationInputError(f"{label} cannot be represented exactly at the selected unit scale")
        return int(integral)

    budget = to_units(budget_decimal, "META budget")
    project_costs = {pid: to_units(cost, f"cost for project {pid!r}") for pid, cost in project_costs_decimal.items()}
    min_sum_cost = to_units(min_sum_cost_decimal, "META min_sum_cost")
    max_sum_cost = to_units(max_sum_cost_decimal, "META max_sum_cost") if max_sum_cost_decimal is not None else None
    if max_sum_cost is not None and min_sum_cost > max_sum_cost:
        raise AllocationInputError("META min_sum_cost cannot exceed META max_sum_cost")
    min_project_cost = to_units(min_project_cost_decimal, "META min_project_cost") if min_project_cost_decimal is not None else None
    max_project_cost = to_units(max_project_cost_decimal, "META max_project_cost") if max_project_cost_decimal is not None else None

    fully_funded = 0
    if "fully_funded" in metadata:
        try:
            fully_funded = int(metadata["fully_funded"])
        except ValueError:
            raise AllocationInputError("META fully_funded must be an integer flag") from None
        if fully_funded not in {0, 1}:
            raise AllocationInputError("META fully_funded must be 0 or 1")
        if fully_funded == 1:
            raise AllocationInputError("fully_funded instances are not comparable as participatory allocation elections")
    # Pabulib only adds fully_funded=1 when the budget exceeds the total cost
    # of every project. Without a withdrawn-project sentinel, detect an
    # omitted/inconsistent flag rather than treating a pre-funded instance as
    # an ordinary competitive allocation.
    if not sentinel_costs and budget_decimal > sum(project_costs_decimal.values(), Decimal(0)):
        raise AllocationInputError("budget exceeds total project cost; Pabulib fully_funded flag is missing or inconsistent")

    experimental = False
    if "experimental" in metadata:
        try:
            experimental_flag = int(metadata["experimental"])
        except ValueError:
            raise AllocationInputError("META experimental must be an integer flag") from None
        if experimental_flag not in {0, 1}:
            raise AllocationInputError("META experimental must be 0 or 1")
        experimental = experimental_flag == 1

    threshold = 0
    if "min_project_score_threshold" in metadata:
        try:
            threshold = int(metadata["min_project_score_threshold"])
        except ValueError:
            raise AllocationInputError("META min_project_score_threshold must be a non-negative integer") from None
        if threshold < 0:
            raise AllocationInputError("META min_project_score_threshold must be a non-negative integer")

    voters: list[str] = []
    approvals: dict[str, set[str]] = {}
    for row in vote_rows:
        voter = (row.get("voter_id") or "").strip()
        if not voter or voter in approvals:
            raise AllocationInputError("voter IDs must be non-empty and unique")
        voters.append(voter)
        vote_text = (row.get("vote") or "").strip()
        if vote_text:
            raw_project_ids = vote_text.split(",")
            if any(not token or token != token.strip() for token in raw_project_ids):
                raise AllocationInputError("approval ballot contains an empty project token or whitespace around a comma separator")
            if len(raw_project_ids) != len(set(raw_project_ids)):
                raise AllocationInputError("approval ballot contains duplicate project IDs")
            project_ids = set(raw_project_ids)
        else:
            project_ids = set()
        unknown = project_ids - set(project_costs)
        if unknown:
            raise AllocationInputError("ballot contains unknown project IDs")
        approvals[voter] = project_ids

    for count_key, observed in (("num_projects", len(project_costs)), ("num_votes", len(voters))):
        if count_key in metadata:
            try:
                declared = int(metadata[count_key])
            except ValueError:
                raise AllocationInputError(f"META {count_key} must be a non-negative integer") from None
            if declared < 0 or declared != observed:
                raise AllocationInputError(f"META {count_key} does not match parsed rows")

    # Pabulib's documented defaults are min_length=1 and max_length=number of projects.
    try:
        min_length = int(metadata.get("min_length", "1"))
        max_length = int(metadata.get("max_length", str(len(project_costs))))
    except ValueError:
        raise AllocationInputError("META ballot length limits must be non-negative integers") from None
    if min_length < 0 or max_length < 0 or min_length > max_length:
        raise AllocationInputError("META ballot length limits are invalid")
    max_length = min(max_length, len(project_costs))
    if min_length > max_length:
        raise AllocationInputError("META min_length exceeds the number of available projects")
    for voter, project_ids in approvals.items():
        if len(project_ids) < min_length:
            raise AllocationInputError("a ballot is shorter than META min_length")
        if len(project_ids) > max_length:
            raise AllocationInputError("a ballot is longer than META max_length")
        approved_cost = sum(project_costs[pid] for pid in project_ids)
        if approved_cost < min_sum_cost:
            raise AllocationInputError("a ballot is below META min_sum_cost")
        if max_sum_cost is not None and approved_cost > max_sum_cost:
            raise AllocationInputError("a ballot exceeds META max_sum_cost")

    # Any known group/envelope constraint must be modeled by a dedicated
    # algorithm profile. Silently flattening one would change the election.
    unsupported_cap_prefixes = (
        "budget_per_", "budget_by_", "max_budget_per_", "min_budget_per_",
        "min_length_per_", "max_length_per_", "min_sum_cost_per_", "max_sum_cost_per_",
    )
    unsupported_cap_names = {
        "district_budget", "category_budget_caps", "group_budget", "group_budget_caps",
        "envelope_limits", "budget_caps", "budget_by_group", "budget_by_category",
        "budget_by_district", "min_length_per_category", "max_length_per_category",
        "min_sum_cost_per_category", "max_sum_cost_per_category",
    }
    unsupported_caps = [
        key for key in metadata
        if key.lower().startswith(unsupported_cap_prefixes) or key.lower() in unsupported_cap_names
    ]
    if unsupported_caps:
        raise AllocationInputError(f"unsupported multi-envelope constraints require a dedicated algorithm profile: {sorted(unsupported_caps)}")

    # Project scores for approval ballots are the number of distinct voters
    # approving a project. Preserve unimplementable and threshold-excluded
    # candidates as explicit ineligible records.
    proposal_list: list[Proposal] = []
    for pid, cost in project_costs.items():
        approvers = frozenset(voter for voter in voters if pid in approvals[voter])
        if pid in project_reported_votes and project_reported_votes[pid] != len(approvers):
            raise AllocationInputError(f"reported votes count does not match approval ballots for project {pid!r}")
        if pid in project_reported_scores and project_reported_scores[pid] != len(approvers):
            raise AllocationInputError(f"reported approval score does not match approval ballots for project {pid!r}")
        exclusion_reasons: list[str] = []
        if pid in sentinel_costs:
            exclusion_reasons.append("pabulib_unimplementable_cost_sentinel_999999999")
        if threshold and len(approvers) < threshold:
            exclusion_reasons.append(f"pabulib_min_project_score_threshold:{threshold}")
        if min_project_cost is not None and cost < min_project_cost:
            exclusion_reasons.append(f"pabulib_min_project_cost:{min_project_cost}")
        if max_project_cost is not None and cost > max_project_cost:
            exclusion_reasons.append(f"pabulib_max_project_cost:{max_project_cost}")
        if exclusion_reasons:
            proposal_list.append(Proposal(pid, cost, approvers, eligible=False, exclusion_reason=";".join(exclusion_reasons)))
        else:
            proposal_list.append(Proposal(pid, cost, approvers, eligibility_reference="pabulib-rule-replay-only"))

    voter_metadata_columns = tuple(column for column in vote_columns if column not in {"voter_id", "vote"})
    project_metadata_columns = tuple(column for column in project_columns if column not in {"project_id", "cost", "name", "selected"})
    return PabulibInstance(
        metadata, budget, tuple(proposal_list), tuple(voters), official_selection,
        project_metadata_columns, voter_metadata_columns, amount_scale, experimental,
    )


def allocation_metrics(result: Mapping[str, object]) -> dict:
    """Return a small descriptive metric set; never a fairness composite."""
    voters = int(result["voter_count"])
    return {
        "selected_count": len(result["selected_proposals"]),
        "budget_spent": int(result["total_spent"]),
        "budget_unspent": int(result["unspent_budget"]),
        "budget_utilization": result.get("budget_utilization"),
        "represented_voters_count": int(result["represented_voters_count"]),
        "represented_voter_share": _fraction_string(Fraction(int(result["represented_voters_count"]), voters)) if voters else None,
        "approval_capture_ratio": result.get("approval_capture_ratio"),
    }


