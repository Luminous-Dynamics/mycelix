#!/usr/bin/env python3
"""Static, fail-closed audit for cross-hApp finance payment recovery semantics.

This audit is intentionally narrow: it checks the source invariants for the
Indeterminate payment-state change, ensures the two tracked finance trees do
not diverge, and checks that the SDK exposes only a read-only lookup method.
It is not a proof of runtime behavior; Cargo and SDK tests remain required.
"""
from __future__ import annotations

from pathlib import Path
import re
import sys


ROOT = Path(__file__).resolve().parents[2]
FINANCE = ROOT / "mycelix-finance"
WORKSPACE_FINANCE = ROOT / "mycelix-workspace" / "mycelix-finance"


def require(condition: bool, message: str) -> None:
    if not condition:
        raise SystemExit(f"FINANCE_UPDATE_INTEGRITY_AUDIT_FAILED: {message}")


def read(path: Path) -> str:
    require(path.is_file(), f"required source file missing: {path.relative_to(ROOT)}")
    return path.read_text(encoding="utf-8")


def main() -> int:
    mirrored_paths = (
        Path("zomes/bridge/coordinator/src/lib.rs"),
        Path("zomes/bridge/integrity/src/lib.rs"),
        Path("tests/bridge_test.rs"),
        Path("docs/COLLATERAL_API.md"),
        Path("docs/CROSS_HAPP_PAYMENT_RECOVERY.md"),
    )
    for relative in mirrored_paths:
        left = read(FINANCE / relative)
        right = read(WORKSPACE_FINANCE / relative)
        require(
            left == right,
            f"tracked finance copies diverge: {relative.as_posix()}",
        )

    coordinator = read(FINANCE / "zomes/bridge/coordinator/src/lib.rs")
    integrity = read(FINANCE / "zomes/bridge/integrity/src/lib.rs")
    tests = read(FINANCE / "tests/bridge_test.rs")
    sdk_types = read(ROOT / "mycelix-workspace/sdk-ts/src/clients/finance/types.ts")
    sdk_bridge = read(ROOT / "mycelix-workspace/sdk-ts/src/clients/finance/bridge.ts")
    sdk_barrel = read(ROOT / "mycelix-workspace/sdk-ts/src/clients/finance/index.ts")
    sdk_tests = read(
        ROOT / "mycelix-workspace/sdk-ts/src/clients/finance/__tests__/finance.test.ts"
    )

    enum_match = re.search(r"pub enum PaymentStatus\s*\{(?P<body>.*?)\}", integrity, re.S)
    require(enum_match is not None, "PaymentStatus enum not found")
    for variant in ("Pending", "Processing", "Indeterminate", "Completed", "Failed"):
        require(
            re.search(rf"\b{variant}\b", enum_match.group("body")) is not None,
            f"PaymentStatus missing {variant}",
        )

    transition_start = integrity.find("let valid_transition = matches!(")
    transition_end = integrity.find("if !valid_transition", transition_start)
    require(transition_start >= 0 and transition_end > transition_start, "payment transition matrix not found")
    transitions = integrity[transition_start:transition_end]
    require(
        "(PaymentStatus::Processing, PaymentStatus::Indeterminate)" in transitions,
        "Processing -> Indeterminate transition missing",
    )
    require(
        "(PaymentStatus::Indeterminate, PaymentStatus::Completed)" not in transitions
        and "(PaymentStatus::Indeterminate, PaymentStatus::Failed)" not in transitions,
        "Indeterminate must not have an unproven terminal transition",
    )

    timestamp_start = integrity.find("match &updated.status")
    timestamp_end = integrity.find("fn validate_update_cross_happ_payment", timestamp_start)
    require(timestamp_start >= 0 and timestamp_end > timestamp_start, "payment timestamp rules not found")
    timestamp_rules = integrity[timestamp_start:timestamp_end]
    require(
        "PaymentStatus::Pending | PaymentStatus::Processing | PaymentStatus::Indeterminate" in timestamp_rules,
        "Indeterminate must not require/accept a completion timestamp",
    )

    processing_match = coordinator.find("match payment.status")
    transfer_start = coordinator.find("match transfer_result", processing_match)
    transfer_end = coordinator.find("let completed_at = sys_time()?", transfer_start)
    require(
        processing_match >= 0 and transfer_start > processing_match and transfer_end > transfer_start,
        "process_payment status/transfer branches not found",
    )
    retry_gate = coordinator[processing_match:transfer_start]
    transfer_branches = coordinator[transfer_start:transfer_end]
    require(
        "PaymentStatus::Indeterminate =>" in retry_gate,
        "process_payment must block retries for Indeterminate",
    )
    require(
        transfer_branches.count("PaymentStatus::Indeterminate") == 2,
        "both unexpected and error transfer outcomes must persist Indeterminate",
    )
    require(
        "PaymentStatus::Failed" not in transfer_branches,
        "ambiguous transfer errors must not be written as Failed",
    )
    require(
        transfer_branches.count("None,") >= 2,
        "Indeterminate update must omit completed_at",
    )
    require(
        "Could not persist Indeterminate payment marker; Processing remains fail-closed" in transfer_branches,
        "failed status update must preserve the fail-closed Processing fallback",
    )

    reference_lookup = coordinator.find("fn find_payment_by_reference")
    reference_lookup_end = coordinator.find("fn ensure_same_payment_terms", reference_lookup)
    require(
        reference_lookup >= 0 and reference_lookup_end > reference_lookup
        and "follow_update_chain(root)" in coordinator[reference_lookup:reference_lookup_end],
        "stable payment reference lookup must follow the latest update chain",
    )
    require(
        "pub fn verify_payment_status(input: VerifyPaymentStatusInput)" in coordinator,
        "read-only payment status extern missing",
    )

    require(
        "export type CrossHappPaymentStatus" in sdk_types
        and "| 'Indeterminate'" in sdk_types,
        "SDK cross-hApp payment status union missing Indeterminate",
    )
    require(
        "status: CrossHappPaymentStatus;" in sdk_types,
        "CrossHappPayment must not reuse the unrelated loan PaymentStatus union",
    )
    verify_method = sdk_bridge.find("async verifyPaymentStatus(")
    verify_method_end = sdk_bridge.find("async getPaymentHistory(", verify_method)
    require(
        verify_method >= 0 and verify_method_end > verify_method,
        "SDK verifyPaymentStatus method missing",
    )
    verify_body = sdk_bridge[verify_method:verify_method_end]
    require(
        "'verify_payment_status'" in verify_body
        and "callZome<" in verify_body
        and "callZomeOnce" not in verify_body,
        "SDK status lookup must remain read-only",
    )
    require(
        "CrossHappPaymentStatus" in sdk_barrel and "VerifyPaymentStatusInput" in sdk_barrel,
        "SDK finance type barrel exports missing",
    )

    required_integrity_tests = (
        "test_payment_allows_processing_to_indeterminate_without_completion_time",
        "test_payment_rejects_indeterminate_to_completed_without_reconciliation",
        "test_payment_rejects_indeterminate_to_failed_without_reconciliation",
        "test_payment_rejects_pending_to_indeterminate",
    )
    for test_name in required_integrity_tests:
        require(test_name in integrity, f"Rust integrity regression test missing: {test_name}")
    require(
        "test_ambiguous_transfer_failure_is_indeterminate_and_non_retryable" in tests,
        "Rust bridge integration regression test missing",
    )
    require(
        "verifyPaymentStatus reads and preserves an Indeterminate payment" in sdk_tests
        and "verifyPaymentStatus returns null for an unknown reference" in sdk_tests,
        "SDK read-only lookup regression tests missing",
    )

    print("FINANCE_UPDATE_INTEGRITY_AUDIT_PASS")
    print(f"mirrored_finance_files={len(mirrored_paths)}")
    print("status_transition=Processing->Indeterminate only")
    print("indeterminate_terminal_promotion=blocked")
    print("ambiguous_transfer_error_retry=blocked")
    print("sdk_status_lookup=read-only")
    return 0


if __name__ == "__main__":
    sys.exit(main())
