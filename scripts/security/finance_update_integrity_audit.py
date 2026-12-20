#!/usr/bin/env python3
"""Fail-closed static audit for Finance stake-update integrity hardening.

This script checks source-shape invariants on the exact checked-out Git commit.
It is not a Rust parser, compiler, Lean proof, model checker, or conductor test.
Its PASS means only that expected source patterns are present and mirrored files
are byte-identical. Cargo and SweetConductor remain separate required gates.
"""
from __future__ import annotations

import hashlib
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

PAIRS = (
    (
        "mycelix-finance/zomes/staking/integrity/src/lib.rs",
        "mycelix-workspace/mycelix-finance/zomes/staking/integrity/src/lib.rs",
    ),
    (
        "mycelix-finance/zomes/staking/coordinator/src/lib.rs",
        "mycelix-workspace/mycelix-finance/zomes/staking/coordinator/src/lib.rs",
    ),
    (
        "mycelix-finance/tests/staking_test.rs",
        "mycelix-workspace/mycelix-finance/tests/staking_test.rs",
    ),
)


class AuditFailure(RuntimeError):
    pass


def require(condition: bool, message: str) -> None:
    if not condition:
        raise AuditFailure(message)


def read(relative: str) -> str:
    path = ROOT / relative
    require(path.is_file(), f"required source file missing: {relative}")
    return path.read_text(encoding="utf-8")


def section(source: str, start: str, end: str, label: str) -> str:
    i = source.find(start)
    require(i >= 0, f"{label}: start marker missing: {start}")
    j = source.find(end, i + len(start))
    require(j >= 0, f"{label}: end marker missing: {end}")
    return source[i:j]


def check_integrity(relative: str) -> dict[str, str]:
    source = read(relative)
    update = section(
        source,
        "fn validate_update_stake(",
        "/// Validate slashing event",
        relative + " validate_update_stake",
    )
    for token in (
        "must_get_valid_record(action.original_action_address.clone())?",
        ".to_app_option::<CollateralStake>()",
        ".map_err(|e|",
        ".ok_or_else(||",
        "original_record.action().author()",
        "&action.author",
        "&action.timestamp",
        "validate_stake_update_terms(",
    ):
        require(token in update, f"{relative}: missing fail-closed predecessor token: {token}")
    require(
        "if let Ok(original_record)" not in update,
        f"{relative}: predecessor lookup still swallows errors",
    )
    require(
        "if let Ok(Some(original))" not in update,
        f"{relative}: predecessor decode still swallows errors",
    )

    helper = section(
        source,
        "fn validate_stake_update_terms(",
        "/// Resolve the exact valid predecessor",
        relative + " validate_stake_update_terms",
    )
    for token in (
        "original_author != update_author",
        "original.id != updated.id",
        "original.staker_did != updated.staker_did",
        "original.staked_at != updated.staked_at",
        "original.pending_rewards != updated.pending_rewards",
        "original.last_reward_claim != updated.last_reward_claim",
        "STAKE_UNBONDING_PERIOD_MICROS",
        "STAKE_UNBONDING_CLOCK_TOLERANCE_MICROS",
        "deadline.as_micros() < minimum_deadline",
        "update_timestamp.as_micros() < deadline.as_micros()",
        "updated.sap_amount != 0",
    ):
        require(token in helper, f"{relative}: missing stake transition invariant: {token}")

    require(
        "StakeStatus::Unbonding, StakeStatus::Slashed" in source,
        f"{relative}: Unbonding -> Slashed not represented in the transition enum",
    )
    require(
        "StakeStatus::Unbonding, StakeStatus::Jailed" in source,
        f"{relative}: Unbonding -> Jailed not represented in the transition enum",
    )

    return {
        "source_sha256": hashlib.sha256(source.encode("utf-8")).hexdigest(),
        "update_section_sha256": hashlib.sha256(update.encode("utf-8")).hexdigest(),
        "transition_helper_sha256": hashlib.sha256(helper.encode("utf-8")).hexdigest(),
    }


def check_coordinator(relative: str) -> dict[str, str]:
    source = read(relative)
    method = section(
        source,
        "pub fn update_stake_mycel(",
        "#[derive(Serialize, Deserialize, Debug)]",
        relative + " update_stake_mycel",
    )
    find_stake = method.find("find_stake_by_id(&input.stake_id)?")
    owner_check = method.find("verify_caller_is_did(&stake.staker_did)?")
    refresh = method.find("fetch_verified_mycel_score(&stake.staker_did)?")
    update = method.find("update_entry(")
    require(find_stake >= 0, f"{relative}: stake lookup missing")
    require(owner_check > find_stake, f"{relative}: caller ownership check missing or before stake lookup")
    require(refresh > owner_check, f"{relative}: score refresh occurs before caller authorization")
    require(update > owner_check, f"{relative}: update_entry occurs before caller authorization")
    return {
        "source_sha256": hashlib.sha256(source.encode("utf-8")).hexdigest(),
        "guarded_method_sha256": hashlib.sha256(method.encode("utf-8")).hexdigest(),
    }


def check_sweetconductor_test(relative: str) -> dict[str, str]:
    source = read(relative)
    marker = "async fn test_update_mycel_rejects_non_staker()"
    i = source.find(marker)
    require(i >= 0, f"{relative}: cross-agent SweetConductor test missing")
    test = source[max(0, i - 160):i + 6000]
    require("#[ignore]" in test, f"{relative}: SweetConductor test is not explicitly marked ignored")
    require("call_fallible(" in test, f"{relative}: negative test does not use call_fallible")
    require("update_stake_mycel" in test, f"{relative}: wrong zome function under test")
    require("non-owner must not refresh another agent's stake" in test,
            f"{relative}: expected authorization assertion missing")
    return {
        "source_sha256": hashlib.sha256(source.encode("utf-8")).hexdigest(),
        "regression_test_sha256": hashlib.sha256(test.encode("utf-8")).hexdigest(),
    }


def main() -> int:
    for left, right in PAIRS:
        left_bytes = (ROOT / left).read_bytes()
        right_bytes = (ROOT / right).read_bytes()
        require(left_bytes == right_bytes, f"mirrored Finance files differ: {left} != {right}")

    integrity_reports = [check_integrity(PAIRS[0][i]) for i in range(2)]
    coordinator_reports = [check_coordinator(PAIRS[1][i]) for i in range(2)]
    test_reports = [check_sweetconductor_test(PAIRS[2][i]) for i in range(2)]

    require(integrity_reports[0] == integrity_reports[1],
            "integrity audit results differ between mirrored Finance trees")
    require(coordinator_reports[0] == coordinator_reports[1],
            "coordinator audit results differ between mirrored Finance trees")
    require(test_reports[0] == test_reports[1],
            "SweetConductor test differs between mirrored Finance trees")

    print(
        "FINANCE_UPDATE_INTEGRITY_AUDIT\tstatus=PASS"
        "\tpredecessor=fail-closed"
        "\towner_binding=present"
        "\tunbonding=checked"
        "\tmirrors=identical"
        "\tcheck_type=static-source-shape-only"
    )
    print(
        "NOT_ESTABLISHED\tRust type correctness, runtime semantics, "
        "HDI validation behavior, governance slashing authorization, "
        "SweetConductor execution, or production security"
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except AuditFailure as exc:
        print(f"FINANCE_UPDATE_INTEGRITY_AUDIT\tstatus=FAIL\treason={exc}", file=sys.stderr)
        raise SystemExit(1)
