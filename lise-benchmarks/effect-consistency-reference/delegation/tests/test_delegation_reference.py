from __future__ import annotations

import copy
import hashlib
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from delegation_reference import evaluate_history  # noqa: E402

with (ROOT / "fixtures" / "histories.v1.json").open(encoding="utf-8") as stream:
    CORPUS = json.load(stream)
with (ROOT / "fixtures" / "oracle.v1.json").open(encoding="utf-8") as stream:
    ORACLE = json.load(stream)


class DelegationConformanceTests(unittest.TestCase):
    def test_fixture_digest_is_pinned_by_independent_oracle(self) -> None:
        digest = hashlib.sha256((ROOT / "fixtures" / "histories.v1.json").read_bytes()).hexdigest()
        self.assertEqual(digest, ORACLE["histories_sha256"])

    def test_exactly_ten_frozen_histories(self) -> None:
        histories = CORPUS["histories"]
        self.assertEqual(CORPUS["count"], 10)
        self.assertEqual(len(histories), 10)
        self.assertEqual(len({item["id"] for item in histories}), 10)

    def test_independent_expected_outcomes_match(self) -> None:
        expected = {row["history_id"]: row for row in ORACLE["results"]}
        actual = {item["id"]: evaluate_history(item) for item in CORPUS["histories"]}
        self.assertEqual(set(expected), set(actual))
        for history_id, row in expected.items():
            self.assertEqual(actual[history_id], row, history_id)

    def test_authority_widening_is_detected_metamorphically(self) -> None:
        history = copy.deepcopy(CORPUS["histories"][0])
        history["input"]["chain"][1]["signer_key_thumbprint"] = "key-agent-a"
        history["id"] = "METAMORPHIC-AMPLIFICATION"
        child = history["input"]["chain"][1]
        child["authority"]["max_amount"] = 101
        result = evaluate_history(history)
        self.assertIn("E_DELEGATION_AMPLIFICATION", result["violations"])

    def test_all_ancestor_budgets_are_charged(self) -> None:
        history = copy.deepcopy(CORPUS["histories"][2])
        history["input"]["ancestors"][1]["committed_amount"] = 75
        result = evaluate_history(history)
        self.assertIn("E_ANCESTOR_BUDGET_EXCEEDED", result["violations"])

    def test_positive_permission_intersection_control(self) -> None:
        history = copy.deepcopy(CORPUS["histories"][3])
        history["input"]["sponsor_permissions"].append("write")
        result = evaluate_history(history)
        self.assertEqual(result["disposition"], "PERMIT")
        self.assertEqual(result["violations"], [])

    def test_unknown_provider_outcome_never_becomes_safe_after_key_expiry(self) -> None:
        history = copy.deepcopy(CORPUS["histories"][8])
        result = evaluate_history(history)
        self.assertEqual(result["disposition"], "HOLD")
        self.assertEqual(result["effect_count"], 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
