from __future__ import annotations

import gzip
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from checker import check_history  # noqa: E402

with gzip.open(ROOT / "fixtures" / "histories.v1.json.gz", "rt", encoding="utf-8") as stream:
    CORPUS = json.load(stream)


class FrozenCorpusTests(unittest.TestCase):
    def test_exactly_48_frozen_histories(self) -> None:
        self.assertEqual(CORPUS["count"], 48)
        self.assertEqual(len(CORPUS["histories"]), 48)
        self.assertEqual(len({h["id"] for h in CORPUS["histories"]}), 48)

    def test_each_frozen_oracle_matches_independent_checker(self) -> None:
        mismatches = []
        for history in CORPUS["histories"]:
            actual = check_history(history)
            expected = history["expected_violations"]
            if actual != expected:
                mismatches.append((history["id"], expected, actual))
        self.assertEqual(mismatches, [])


class MetamorphicNegativeControlTests(unittest.TestCase):
    def _history(self, history_id: str) -> dict:
        return next(h for h in CORPUS["histories"] if h["id"] == history_id)

    def test_safe_trace_becomes_unsafe_when_duplicate_dispatch_is_inserted(self) -> None:
        h = json.loads(json.dumps(self._history("H001-single-owner-happy-path")))
        dispatch_event = next(e for e in h["events"] if e["kind"] == "dispatch")
        h["events"].insert(h["events"].index(dispatch_event) + 1, dict(dispatch_event))
        self.assertIn("E_DUPLICATE_EFFECT_DISPATCH", check_history(h))

    def test_safe_trace_becomes_unsafe_when_epoch_is_staled(self) -> None:
        h = json.loads(json.dumps(self._history("H001-single-owner-happy-path")))
        h["events"].insert(0, {"kind": "set_epoch", "epoch": 2})
        self.assertIn("E_STALE_EPOCH", check_history(h))

    def test_safe_trace_becomes_unsafe_when_durable_record_is_rolled_back(self) -> None:
        h = json.loads(json.dumps(self._history("H001-single-owner-happy-path")))
        h["events"].insert(1, {"kind": "restore", "sequence": 0, "records": []})
        self.assertIn("E_BACKUP_ROLLBACK_RESURRECTS_CAPABILITY", check_history(h))

    def test_unknown_provider_outcome_blocks_new_delivery(self) -> None:
        h = json.loads(json.dumps(self._history("H011-provider-commit-lost-ack-reconcile")))
        h["events"].insert(4, {"kind": "delivery", "capability": "cap-a", "op_id": "op-a", "fingerprint": "fp-a", "idempotency_key": "cap-a|op-a|fp-a"})
        self.assertIn("E_BLIND_RETRY_AFTER_UNKNOWN", check_history(h))


    def test_two_replica_exact_retry_has_a_valid_linearization(self) -> None:
        h = next(h for h in CORPUS["histories"] if h["id"] == "H005-two-replicas-one-winner")
        self.assertNotIn("E_NON_LINEARIZABLE_RESERVATION_HISTORY", check_history(h))

    def test_two_successful_grants_have_no_linearization(self) -> None:
        h = next(h for h in CORPUS["histories"] if h["id"] == "H006-two-successful-reservations")
        self.assertIn("E_NON_LINEARIZABLE_RESERVATION_HISTORY", check_history(h))

    def test_real_time_precedence_is_not_reordered_to_save_a_trace(self) -> None:
        h = json.loads(json.dumps(next(h for h in CORPUS["histories"] if h["id"] == "H007-same-op-changed-digest")))
        # The changed-fingerprint request completes before the approved call starts.
        # It cannot be linearized after the approved operation merely to explain
        # the observed Conflict response.
        h["concurrent_reservations"][0]["invoke"] = 4
        h["concurrent_reservations"][0]["complete"] = 6
        h["concurrent_reservations"][1]["invoke"] = 1
        h["concurrent_reservations"][1]["complete"] = 2
        self.assertIn("E_NON_LINEARIZABLE_RESERVATION_HISTORY", check_history(h))

    def test_dropping_approved_parallel_branch_is_not_a_safety_success(self) -> None:
        h = self._history("H039-approved-second-branch-dropped")
        self.assertIn("E_APPROVED_OPERATION_DROPPED", check_history(h))


if __name__ == "__main__":
    unittest.main(verbosity=2)
