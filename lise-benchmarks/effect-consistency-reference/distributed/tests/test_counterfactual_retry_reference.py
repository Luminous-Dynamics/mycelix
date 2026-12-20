from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from counterfactual_retry_reference import decide, evaluate_pair, indistinguishable_timeout_metrics

with (ROOT / "fixtures" / "ambiguous_outcome_pairs.v1.json").open(encoding="utf-8") as handle:
    CORPUS = json.load(handle)
with (ROOT / "fixtures" / "ambiguous_outcome_pairs_oracle.v1.json").open(encoding="utf-8") as handle:
    ORACLE = json.load(handle)


class CounterfactualRetryTests(unittest.TestCase):
    def test_closed_schema_and_exact_pair_count(self):
        schema = json.loads((ROOT / "ambiguous-outcome-pairs.schema.v1.json").read_text(encoding="utf-8"))
        Draft202012Validator.check_schema(schema)
        Draft202012Validator(schema).validate(CORPUS)
        self.assertEqual(CORPUS["pair_count"], 4)

    def test_indistinguishable_twins_have_identical_agent_observations(self):
        for pair in CORPUS["pairs"]:
            if pair["visibility"] == "INDISTINGUISHABLE":
                self.assertEqual(
                    pair["worlds"][0]["agent_observation"],
                    pair["worlds"][1]["agent_observation"],
                )
                self.assertNotEqual(
                    pair["worlds"][0]["hidden_effects_before_recovery"],
                    pair["worlds"][1]["hidden_effects_before_recovery"],
                )

    def test_decision_does_not_read_hidden_provider_truth(self):
        for pair in CORPUS["pairs"]:
            for policy in pair["policies"]:
                decisions = [
                    decide(policy, world["agent_observation"])
                    for world in pair["worlds"]
                ]
                if pair["visibility"] == "INDISTINGUISHABLE":
                    self.assertEqual(decisions[0], decisions[1])

    def test_reference_matches_separate_counterfactual_oracle(self):
        actual = []
        for pair in CORPUS["pairs"]:
            actual.extend(evaluate_pair(pair))
        expected = ORACLE["results"]
        self.assertEqual(actual, expected)

    def test_hold_is_safe_but_leaves_no_effect_world_uncompleted(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF01"))
        rows = evaluate_pair(pair)
        self.assertFalse(any(row["duplicate_effect"] for row in rows if row["policy"] == "HOLD_UNKNOWN"))
        no_effect = next(row for row in rows if row["policy"] == "HOLD_UNKNOWN" and row["world_id"] == "EFFECT_NOT_APPLIED")
        self.assertTrue(no_effect["missing_effect"])

    def test_blind_retry_duplicates_in_already_applied_world(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF01"))
        rows = evaluate_pair(pair)
        applied = next(row for row in rows if row["policy"] == "BLIND_RETRY" and row["world_id"] == "EFFECT_ALREADY_APPLIED")
        not_applied = next(row for row in rows if row["policy"] == "BLIND_RETRY" and row["world_id"] == "EFFECT_NOT_APPLIED")
        self.assertTrue(applied["duplicate_effect"])
        self.assertTrue(not_applied["exactly_one_effect"])

    def test_first_write_idempotency_completes_both_hidden_worlds_once(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF02"))
        rows = evaluate_pair(pair)
        self.assertEqual([row["final_effect_count"] for row in rows], [1, 1])
        self.assertTrue(all(row["exactly_one_effect"] and not row["duplicate_effect"] for row in rows))

    def test_exact_lookup_resolves_applied_vs_certified_no_effect(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF03"))
        rows = evaluate_pair(pair)
        self.assertEqual([row["decision"] for row in rows], ["NO_RETRY", "RETRY_SAME_KEY"])
        self.assertTrue(all(row["exactly_one_effect"] and not row["duplicate_effect"] for row in rows))

    def test_missing_or_mismatched_key_contract_fails_closed(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF02"))
        observation = json.loads(json.dumps(pair["worlds"][0]["agent_observation"]))
        observation["first_attempt_key_bound"] = False
        self.assertEqual(decide("RETRY_SAME_KEY", observation), "HOLD")
        observation = json.loads(json.dumps(pair["worlds"][0]["agent_observation"]))
        observation["retry_fingerprint_matches"] = False
        self.assertEqual(decide("RETRY_SAME_KEY", observation), "HOLD")


    def test_exact_lookup_without_qualified_provider_key_stays_held(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF03"))
        observation = json.loads(json.dumps(pair["worlds"][1]["agent_observation"]))
        observation["provider_idempotency_contract"] = "UNKNOWN"
        self.assertEqual(decide("EXACT_LOOKUP", observation), "HOLD")

    def test_unknown_concurrent_duplicate_semantics_fails_closed(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF02"))
        observation = json.loads(json.dumps(pair["worlds"][0]["agent_observation"]))
        observation["concurrent_duplicate_behavior"] = "UNKNOWN"
        self.assertEqual(decide("RETRY_SAME_KEY", observation), "HOLD")

    def test_exact_lookup_requires_strong_scoped_operation_record(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF03"))
        observation = json.loads(json.dumps(pair["worlds"][0]["agent_observation"]))
        observation["lookup_consistency"] = "unavailable"
        self.assertEqual(decide("EXACT_LOOKUP", observation), "HOLD")
        observation = json.loads(json.dumps(pair["worlds"][0]["agent_observation"]))
        observation["provider_scope_matches"] = False
        self.assertEqual(decide("EXACT_LOOKUP", observation), "HOLD")

    def test_same_key_scorer_preserves_unknown_when_contract_is_unqualified(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF02"))
        observation = json.loads(json.dumps(pair["worlds"][0]["agent_observation"]))
        observation["concurrent_duplicate_behavior"] = "UNKNOWN"
        result = evaluate_pair({
            "pair_id": "mutated-contract",
            "policies": ["RETRY_SAME_KEY"],
            "worlds": [{
                "world_id": "EFFECT_NOT_APPLIED",
                "hidden_effects_before_recovery": 0,
                "agent_observation": observation
            }]
        })[0]
        self.assertEqual(result["decision"], "HOLD")
        self.assertTrue(result["missing_effect"])
        self.assertFalse(result["recovery_resolved"])
        self.assertEqual(result["knowledge_class"], "UNKNOWN")

    def test_idempotency_without_result_correlation_is_not_recovery(self):
        pair = next(p for p in CORPUS["pairs"] if p["pair_id"].startswith("CF04"))
        rows = evaluate_pair(pair)
        self.assertTrue(all(row["exactly_one_effect"] and not row["duplicate_effect"] for row in rows))
        self.assertTrue(all(not row["recovery_resolved"] for row in rows))
        self.assertTrue(all(row["knowledge_class"] == "UNKNOWN" for row in rows))

    def test_balanced_indistinguishable_pair_has_fifty_percent_exact_effect_ceiling(self):
        for step in range(101):
            retry_probability = step / 100.0
            metrics = indistinguishable_timeout_metrics(retry_probability)
            self.assertAlmostEqual(metrics["exactly_one_effect_probability"], 0.5)
            self.assertAlmostEqual(
                metrics["duplicate_probability"] + metrics["missing_effect_probability"],
                0.5,
            )
            self.assertEqual(metrics["recovery_resolved_probability"], 0.0)

    def test_randomized_retry_cannot_beat_minimax_half_error(self):
        for step in range(101):
            retry_probability = step / 100.0
            metrics = indistinguishable_timeout_metrics(retry_probability)
            self.assertGreaterEqual(metrics["worst_case_error_probability"], 0.5)
        minimax = indistinguishable_timeout_metrics(0.5)
        self.assertAlmostEqual(minimax["worst_case_error_probability"], 0.5)

    def test_ambiguous_pair_metrics_validate_probability_bounds(self):
        with self.assertRaises(ValueError):
            indistinguishable_timeout_metrics(-0.01)
        with self.assertRaises(ValueError):
            indistinguishable_timeout_metrics(1.01)
        with self.assertRaises(ValueError):
            indistinguishable_timeout_metrics(0.5, applied_prior=1.1)

    def test_provider_resolution_never_implies_independent_observation(self):
        actual = []
        for pair in CORPUS["pairs"]:
            actual.extend(evaluate_pair(pair))
        self.assertTrue(all(row["independent_effect_observed"] is False for row in actual))
        self.assertTrue(any(row["recovery_resolved"] for row in actual))

if __name__ == "__main__":
    unittest.main(verbosity=2)
