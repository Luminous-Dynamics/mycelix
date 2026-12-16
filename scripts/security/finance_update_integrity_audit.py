#!/usr/bin/env python3
"""Static regression audit for Finance staking update-integrity boundaries.

This checks source invariants and mirrored-tree parity. It is not a formal
proof, a Holochain runtime test, or a substitute for adversarial review.
"""
from __future__ import annotations

import hashlib
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
INTEGRITY = (
    ROOT / "mycelix-finance/zomes/staking/integrity/src/lib.rs",
    ROOT / "mycelix-workspace/mycelix-finance/zomes/staking/integrity/src/lib.rs",
)
COORDINATOR = (
    ROOT / "mycelix-finance/zomes/staking/coordinator/src/lib.rs",
    ROOT / "mycelix-workspace/mycelix-finance/zomes/staking/coordinator/src/lib.rs",
)


def read(path: Path) -> str:
    if not path.is_file():
        raise RuntimeError(f"missing source: {path.relative_to(ROOT)}")
    return path.read_text(encoding="utf-8")


def rust_function(source: str, name: str) -> str:
    # Rust top-level functions close with a column-zero brace.
    match = re.search(rf"(?ms)^(?:pub )?fn {re.escape(name)}\\b.*?^\\}}", source)
    if not match:
        raise RuntimeError(f"missing top-level function: {name}")
    return match.group(0)


def audit(integrity: str, coordinator: str) -> list[str]:
    validator = rust_function(integrity, "validate_update_stake")
    policy = rust_function(integrity, "validate_stake_update_terms")
    mycel = rust_function(coordinator, "update_stake_mycel")
    requirements = {
        "predecessor lookup propagates failure":
            "must_get_valid_record(action.original_action_address.clone())?" in validator,
        "predecessor has the expected entry type":
            ".to_app_option::<CollateralStake>()" in validator,
        "decode failures propagate":
            ".map_err(|e|" in validator and "Failed to decode original CollateralStake predecessor" in validator,
        "wrong predecessor types reject":
            ".ok_or_else(||" in validator and "is not a CollateralStake entry" in validator,
        "predecessor action author reaches policy":
            "original_record.action().author()" in validator,
        "update action author reaches policy":
            "&action.author" in validator,
        "fail-open predecessor fallback is absent":
            "if let Ok(original_record) = must_get_valid_record" not in validator
            and "if let Ok(Some(original))" not in validator,
        "owner-controlled transitions are enumerated":
            "(StakeStatus::Active, StakeStatus::Active)" in policy
            and "(StakeStatus::Active, StakeStatus::Unbonding)" in policy
            and "(StakeStatus::Unbonding, StakeStatus::Withdrawn)" in policy,
        "owner-controlled updates bind original author":
            "owner_controlled && original_author != update_author" in policy,
        "stake identity fields are immutable":
            "original.id != updated.id" in policy
            and "original.staker_did != updated.staker_did" in policy
            and "original.staked_at != updated.staked_at" in policy,
        "generic updates cannot rewrite reward accounting":
            "original.pending_rewards != updated.pending_rewards" in policy
            and "original.last_reward_claim != updated.last_reward_claim" in policy,
        "collateral is immutable except explicit terminalization":
            "original.sap_amount != updated.sap_amount" in policy
            and "updated.sap_amount != 0" in policy,
        "unbonding period is 21 days":
            "STAKE_UNBONDING_PERIOD_MICROS: i64 = 21 * 24 * 60 * 60 * 1_000_000" in integrity,
        "unbonding deadline is enforced":
            "deadline.as_micros() < minimum_deadline" in policy
            and "STAKE_UNBONDING_PERIOD_MICROS - STAKE_UNBONDING_CLOCK_TOLERANCE_MICROS" in policy,
        "withdrawal waits for predecessor deadline":
            "update_timestamp.as_micros() < deadline.as_micros()" in policy,
        "unbonding can be slashed or jailed":
            "(StakeStatus::Unbonding, StakeStatus::Slashed)" in integrity
            and "(StakeStatus::Unbonding, StakeStatus::Jailed)" in integrity,
        "MYCEL refresh is caller-bound":
            "verify_caller_is_did(&stake.staker_did)?;" in mycel,
    }
    return [name for name, passed in requirements.items() if not passed]


def main() -> int:
    try:
        integrity_a, integrity_b = (read(path) for path in INTEGRITY)
        coordinator_a, coordinator_b = (read(path) for path in COORDINATOR)
        if integrity_a != integrity_b:
            raise RuntimeError("standalone and canonical integrity files are not byte-identical")
        if coordinator_a != coordinator_b:
            raise RuntimeError("standalone and canonical coordinator files are not byte-identical")

        failures = audit(integrity_a, coordinator_a)

        # Negative controls: the audit must fail when either core guarantee is removed.
        missing_predecessor = integrity_a.replace(
            "must_get_valid_record(action.original_action_address.clone())?",
            "must_get_valid_record(action.original_action_address.clone())", 1,
        )
        if not audit(missing_predecessor, coordinator_a):
            failures.append("negative control did not detect swallowed predecessor error")

        missing_author = integrity_a.replace(
            "owner_controlled && original_author != update_author", "false", 1,
        )
        author_failures = audit(missing_author, coordinator_a)
        if "owner-controlled updates bind original author" not in author_failures:
            failures.append("negative control did not detect removed author binding")

        if failures:
            print("FINANCE_UPDATE_INTEGRITY_AUDIT")
            print("status=failed")
            for failure in failures:
                print(f"failure={failure}")
            return 1

        print("FINANCE_UPDATE_INTEGRITY_AUDIT")
        print("status=static-audit-passed")
        print("scope=staking-predecessor-and-owner-update")
        print("negative_controls=2-of-2-detected")
        print(f"integrity_sha256={hashlib.sha256(integrity_a.encode()).hexdigest()}")
        print(f"coordinator_sha256={hashlib.sha256(coordinator_a.encode()).hexdigest()}")
        print("claim_ceiling=static-source-shape-only;not-formal-proof;not-runtime-evidence")
        return 0
    except (OSError, RuntimeError, ValueError) as error:
        print("FINANCE_UPDATE_INTEGRITY_AUDIT")
        print("status=failed")
        print(f"failure={error}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
