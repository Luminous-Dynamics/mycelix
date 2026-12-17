from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from interleaving_explorer import State, explore, invariant_violations, successors  # noqa: E402


class ProviderFencingInterleavingTests(unittest.TestCase):
    def test_bounded_state_space_is_fully_exhausted(self) -> None:
        result = explore()
        self.assertEqual(result["status"], "EXHAUSTED")
        self.assertEqual(result["states"], 42)
        self.assertEqual(result["transitions"], 49)
        self.assertEqual(result["max_depth"], 11)
        self.assertEqual(result["violations"], [])

    def test_no_new_generation_request_while_ack_pending(self) -> None:
        state = State(
            provider_generation=1,
            authority_ack_generation=1,
            pending_generation=2,
        )
        labels = {label for label, _ in successors(state)}
        self.assertNotIn("request_next_generation", labels)
        self.assertIn("provider_apply_generation", labels)

    def test_provider_applied_but_ack_lost_blocks_capability_issue(self) -> None:
        state = State(
            provider_generation=2,
            authority_ack_generation=1,
            pending_generation=2,
        )
        labels = {label for label, _ in successors(state)}
        self.assertNotIn("issue_current_generation_capability", labels)
        self.assertIn("read_only_reconcile_provider_generation", labels)

    def test_stale_generation_capability_is_not_enabled_after_provider_advance(self) -> None:
        state = State(
            provider_generation=2,
            authority_ack_generation=2,
            pending_generation=None,
        )
        labels = {label for label, _ in successors(state)}
        self.assertNotIn("dispatch_old-cap", labels)

    def test_exact_retry_does_not_add_second_effect(self) -> None:
        state = State(
            provider_generation=1,
            authority_ack_generation=1,
            pending_generation=None,
            effects=frozenset({("old-op", "old-fp", 1)}),
        )
        labels = {label for label, _ in successors(state)}
        self.assertNotIn("dispatch_old-cap", labels)

    def test_invariants_hold_for_initial_state(self) -> None:
        self.assertEqual(invariant_violations(State()), [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
