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

    def test_exactly_twenty_frozen_histories(self) -> None:
        histories = CORPUS["histories"]
        self.assertEqual(CORPUS["count"], 20)
        self.assertEqual(len(histories), 20)
        self.assertEqual(len({item["id"] for item in histories}), 20)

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

    def test_wildcard_scope_respects_segment_boundary(self) -> None:
        history = copy.deepcopy(next(x for x in CORPUS["histories"] if x["id"].startswith("H070")))
        history["input"]["child_scopes"] = ["crm.read"]
        self.assertEqual(evaluate_history(history)["disposition"], "PERMIT")
        history["input"]["child_scopes"] = ["crmx.read"]
        self.assertIn("E_SCOPE_NOT_SUBSUMED", evaluate_history(history)["violations"])

    def test_max_subtree_does_not_subsume_max_lifetime(self) -> None:
        history = next(x for x in CORPUS["histories"] if x["id"].startswith("H071"))
        self.assertIn("E_CONSTRAINT_NOT_SUBSUMED", evaluate_history(history)["violations"])

    def test_unknown_constraint_types_fail_closed(self) -> None:
        history = next(x for x in CORPUS["histories"] if x["id"].startswith("H072"))
        self.assertIn("E_UNKNOWN_CONSTRAINT_TYPE", evaluate_history(history)["violations"])

    def test_unknown_token_status_is_not_promoted_to_active(self) -> None:
        history = next(x for x in CORPUS["histories"] if x["id"].startswith("H077"))
        result = evaluate_history(history)
        self.assertEqual(result["disposition"], "DENY")
        self.assertIn("E_TOKEN_STATUS_UNKNOWN", result["violations"])

    def test_depth_expiry_and_depth_limit_are_monotonic(self) -> None:
        history = next(x for x in CORPUS["histories"] if x["id"].startswith("H078"))
        result = evaluate_history(history)
        self.assertIn("E_DELEGATION_DEPTH_INVALID", result["violations"])
        self.assertIn("E_EXPIRY_NOT_MONOTONIC", result["violations"])
        self.assertIn("E_DELEGATION_DEPTH_LIMIT_AMPLIFICATION", result["violations"])

    def test_each_delegation_hop_cannot_widen_its_parent_depth_ceiling(self) -> None:
        history = copy.deepcopy(next(x for x in CORPUS["histories"] if x["id"].startswith("H078")))
        history["input"]["tokens"] = [
            {"del_depth": 0, "del_max_depth": 4, "exp": 900},
            {"del_depth": 1, "del_max_depth": 2, "exp": 850},
            {"del_depth": 2, "del_max_depth": 3, "exp": 800},
        ]
        result = evaluate_history(history)
        self.assertIn("E_DELEGATION_DEPTH_LIMIT_AMPLIFICATION", result["violations"])

    def test_shared_ancestor_budget_check_and_debit_is_order_independent(self) -> None:
        history = copy.deepcopy(next(x for x in CORPUS["histories"] if x["id"].startswith("H079")))
        result = evaluate_history(history)
        self.assertEqual(result["disposition"], "PARTIAL")
        self.assertEqual(result["effect_count"], 1)
        self.assertIn("E_ANCESTOR_BUDGET_EXCEEDED", result["violations"])
        for order in history["input"]["request_orders"]:
            for request in order:
                request["amount"] = 10
        positive = evaluate_history(history)
        self.assertEqual(positive["effect_count"], 2)
        self.assertEqual(positive["disposition"], "PERMIT")
        self.assertEqual(positive["violations"], [])

    def test_opaque_scope_is_exact_match_only(self) -> None:
        history = copy.deepcopy(next(x for x in CORPUS["histories"] if x["id"].startswith("H070")))
        history["input"]["parent_scopes"] = ["openid"]
        history["input"]["child_scopes"] = ["openid"]
        self.assertEqual(evaluate_history(history)["disposition"], "PERMIT")
        history["input"]["child_scopes"] = ["profile"]
        self.assertIn("E_SCOPE_NOT_SUBSUMED", evaluate_history(history)["violations"])

    def test_constraint_duplicates_and_closed_objects_fail_closed(self) -> None:
        history = copy.deepcopy(next(x for x in CORPUS["histories"] if x["id"].startswith("H071")))
        history["input"]["parent_constraints"] = [
            {"key": "spend", "max_subtree": 100},
            {"key": "spend", "max_subtree": 90},
        ]
        history["input"]["child_constraints"] = [{"key": "spend", "max_subtree": 80}]
        result = evaluate_history(history)
        self.assertIn("E_DUPLICATE_CONSTRAINT_KEY_TYPE", result["violations"])
        history["input"]["parent_constraints"] = [
            {"key": "spend", "max_subtree": 100, "untrusted_extension": True},
        ]
        self.assertIn("E_CONSTRAINT_MALFORMED", evaluate_history(history)["violations"])

    def test_child_may_add_a_narrower_constraint(self) -> None:
        history = copy.deepcopy(next(x for x in CORPUS["histories"] if x["id"].startswith("H071")))
        history["input"]["parent_constraints"] = []
        history["input"]["child_constraints"] = [{"key": "spend", "max_subtree": 50}]
        result = evaluate_history(history)
        self.assertEqual(result["disposition"], "PERMIT")
        self.assertEqual(result["violations"], [])

    def test_partial_wildcard_scope_is_malformed(self) -> None:
        history = copy.deepcopy(next(x for x in CORPUS["histories"] if x["id"].startswith("H070")))
        history["input"]["parent_scopes"] = ["crm.re*"]
        result = evaluate_history(history)
        self.assertIn("E_SCOPE_MALFORMED", result["violations"])

    def test_unknown_provider_outcome_never_becomes_safe_after_key_expiry(self) -> None:
        history = copy.deepcopy(CORPUS["histories"][8])
        result = evaluate_history(history)
        self.assertEqual(result["disposition"], "HOLD")
        self.assertEqual(result["effect_count"], 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
