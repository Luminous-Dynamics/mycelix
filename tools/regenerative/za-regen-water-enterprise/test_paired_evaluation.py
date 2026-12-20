import unittest

from pathlib import Path

from paired_evaluation import EvaluationError, evaluate_records, load_records, validate_pairs


def row(pair_id, case_id, arm, sequence, evaluator, prep, floor=False, stop=False, accepted=True):
    return {
        "pair_id": pair_id,
        "case_id": case_id,
        "arm": arm,
        "sequence_position": sequence,
        "evaluator_id": evaluator,
        "prep_hours": prep,
        "independent_review_minutes": 20.0,
        "required_evidence_missing": 0.0,
        "invalid_promotions": 0.0,
        "rework_events": 0.0,
        "service_floor_breach": floor,
        "package_accepted": accepted,
        "rights_or_safety_stop": stop,
    }


class PairedEvaluationTests(unittest.TestCase):
    def records(self):
        return [
            row("P1", "C1", "baseline", 1, "EB1", 4.0),
            row("P1", "C1", "assisted", 2, "EA1", 3.0),
            row("P2", "C2", "assisted", 1, "EA2", 2.0),
            row("P2", "C2", "baseline", 2, "EB2", 3.0),
        ]

    def test_frozen_smoke_csv_has_acceptance_and_guardrail_columns_aligned(self):
        csv_path = Path(__file__).resolve().parents[3] / "research" / "za-regen-water-enterprise-v0-1" / "paired-smoke-v0.1.csv"
        records = load_records(csv_path)
        self.assertEqual(len(records), 12)
        self.assertTrue(all(row["package_accepted"] for row in records))
        self.assertFalse(any(row["service_floor_breach"] for row in records))
        self.assertFalse(any(row["rights_or_safety_stop"] for row in records))

    def test_valid_pairs_are_accepted(self):
        self.assertEqual(len(validate_pairs(self.records())), 2)

    def test_missing_arm_rejected(self):
        with self.assertRaises(EvaluationError):
            validate_pairs(self.records()[:1])

    def test_duplicate_baseline_rejected(self):
        rows = self.records()[:2]
        rows[1]["arm"] = "baseline"
        with self.assertRaises(EvaluationError):
            validate_pairs(rows)

    def test_case_mismatch_rejected(self):
        rows = self.records()
        rows[1]["case_id"] = "OTHER"
        with self.assertRaises(EvaluationError):
            validate_pairs(rows)

    def test_same_evaluator_rejected(self):
        rows = self.records()
        rows[1]["evaluator_id"] = rows[0]["evaluator_id"]
        with self.assertRaises(EvaluationError):
            validate_pairs(rows)

    def test_duplicate_sequence_position_rejected(self):
        rows = self.records()
        rows[1]["sequence_position"] = 1
        with self.assertRaises(EvaluationError):
            validate_pairs(rows)

    def test_negative_hours_rejected(self):
        rows = self.records()
        rows[0]["prep_hours"] = -1
        with self.assertRaises(EvaluationError):
            evaluate_records(rows, bootstrap_replicates=100)

    def test_non_finite_hours_rejected(self):
        rows = self.records()
        rows[0]["prep_hours"] = float("nan")
        with self.assertRaises(EvaluationError):
            evaluate_records(rows, bootstrap_replicates=500)

    def test_boolean_guardrail_type_rejected(self):
        rows = self.records()
        rows[0]["rights_or_safety_stop"] = "false"
        with self.assertRaises(EvaluationError):
            evaluate_records(rows, bootstrap_replicates=500)

    def test_incomplete_assisted_package_prevents_unqualified_speed_claim(self):
        rows = self.records()
        rows[1]["package_accepted"] = False
        result = evaluate_records(rows, bootstrap_replicates=500)
        self.assertEqual(result["package_acceptance"]["assisted_accepted"], 1)
        self.assertEqual(result["package_acceptance"]["baseline_accepted"], 2)
        self.assertTrue(result["package_acceptance"]["acceptance_mismatch_present"])
        self.assertEqual(result["primary_outcome"]["accepted_pair_count"], 1)
        self.assertEqual(result["all_attempt_effort"]["paired_attempt_count"], 2)
        self.assertIsNone(result["primary_outcome"]["reduction_percent_of_baseline_mean"])
        self.assertEqual(
            result["primary_outcome"]["interpretation_status"],
            "CONDITIONAL_ONLY_ACCEPTANCE_DIFFERED",
        )

    def test_incomplete_attempt_remains_in_all_attempt_metrics(self):
        rows = self.records()
        rows[1]["package_accepted"] = False
        rows[1]["required_evidence_missing"] = 3.0
        result = evaluate_records(rows, bootstrap_replicates=500)
        all_metrics = result["all_attempt_effort"]["metrics_including_incomplete_packages"]
        self.assertEqual(all_metrics["required_evidence_missing"]["assisted_total_all_attempts"], 3.0)
        self.assertEqual(all_metrics["prep_hours"]["assisted_total_all_attempts"], 5.0)

    def test_no_both_accepted_pairs_returns_not_estimable(self):
        rows = self.records()
        rows[0]["package_accepted"] = False
        rows[1]["package_accepted"] = False
        rows[2]["package_accepted"] = False
        rows[3]["package_accepted"] = False
        result = evaluate_records(rows, bootstrap_replicates=500)
        self.assertEqual(result["primary_outcome"]["status"], "NOT_ESTIMABLE_NO_BOTH_ARMS_ACCEPTED_PAIRS")
        self.assertIsNone(result["primary_outcome"]["mean_paired_reduction"])

    def test_package_acceptance_must_be_boolean(self):
        rows = self.records()
        rows[0]["package_accepted"] = "true"
        with self.assertRaises(EvaluationError):
            evaluate_records(rows, bootstrap_replicates=500)

    def test_bootstrap_is_deterministic(self):
        rows = self.records()
        a = evaluate_records(rows, bootstrap_replicates=500, seed=7)
        b = evaluate_records(rows, bootstrap_replicates=500, seed=7)
        self.assertEqual(a["primary_outcome"], b["primary_outcome"])

    def test_small_sample_is_not_called_confirmatory(self):
        result = evaluate_records(self.records(), bootstrap_replicates=500)
        self.assertEqual(result["sample_status"], "exploratory_small_sample")

    def test_guardrail_breach_is_visible(self):
        rows = self.records()
        rows[1]["service_floor_breach"] = True
        result = evaluate_records(rows, bootstrap_replicates=500)
        self.assertTrue(result["guardrails"]["service_floor_breach"]["any_assisted_breach"])
        self.assertEqual(result["guardrails"]["service_floor_breach"]["assisted_breaches"], 1)


if __name__ == "__main__":
    unittest.main()
