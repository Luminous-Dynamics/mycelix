#!/usr/bin/env python3
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from evaluate_sa_local import EvaluationError, evaluate, read_csv, read_jsonl


class SaLocalEvaluatorTests(unittest.TestCase):
    def setUp(self):
        self.queries = [
            {"query_id": "sa-001", "query": "repairable desk", "provenance": "synthetic_seed_unjudged"},
            {"query_id": "sa-002", "query": "repair lamp", "provenance": "synthetic_seed_unjudged"},
        ]
        self.qrels = [
            {"query_id": "sa-001", "doc_id": "desk-exact", "usefulness_grade": "3", "relation": "exact", "hard_constraint_status": "pass"},
            {"query_id": "sa-001", "doc_id": "maker", "usefulness_grade": "2", "relation": "capability_path", "hard_constraint_status": "unknown"},
            {"query_id": "sa-001", "doc_id": "wrong-desk", "usefulness_grade": "0", "relation": "unrelated", "hard_constraint_status": "fail"},
            {"query_id": "sa-002", "doc_id": "repair-shop", "usefulness_grade": "3", "relation": "repair_path", "hard_constraint_status": "pass"},
            {"query_id": "sa-002", "doc_id": "new-lamp", "usefulness_grade": "1", "relation": "substitute", "hard_constraint_status": "not_applicable"},
        ]
        self.run = [
            {"system": "bm25", "query_id": "sa-001", "doc_id": "desk-exact", "rank": "1", "relation": "exact", "claimed_lane": "eligible", "hard_status": "pass", "config_hash": "smoke", "snapshot_hash": "smoke"},
            {"system": "bm25", "query_id": "sa-001", "doc_id": "maker", "rank": "2", "relation": "capability_path", "claimed_lane": "eligible", "hard_status": "unknown", "config_hash": "smoke", "snapshot_hash": "smoke"},
            {"system": "bm25", "query_id": "sa-001", "doc_id": "unjudged-provider", "rank": "3", "relation": "service_path", "claimed_lane": "eligible", "hard_status": "unassessed", "config_hash": "smoke", "snapshot_hash": "smoke"},
            {"system": "bm25", "query_id": "sa-002", "doc_id": "repair-shop", "rank": "1", "relation": "repair_path", "claimed_lane": "eligible", "hard_status": "pass", "config_hash": "smoke", "snapshot_hash": "smoke"},
            {"system": "bm25", "query_id": "sa-002", "doc_id": "new-lamp", "rank": "2", "relation": "substitute", "claimed_lane": "adjacent", "hard_status": "not_applicable", "config_hash": "smoke", "snapshot_hash": "smoke"},
        ]

    def test_metrics_are_emitted_with_independent_safety_dimensions(self):
        report = evaluate(self.queries, self.qrels, self.run, cutoff=3, recall_cutoff=5)
        system = report["systems"]["bm25"]
        self.assertEqual(system["query_count"], 2)
        self.assertEqual(system["eligible_hard_constraint_violations"], 1)
        self.assertEqual(system["unknown_claimed_eligible"], 1)
        self.assertEqual(system["eligible_unassessed"], 1)
        self.assertEqual(system["unjudged_returned"], 1)
        self.assertIn("capability_path->capability_path", system["relation_confusion"])

    def test_unjudged_is_not_silently_dropped_from_coverage(self):
        report = evaluate(self.queries, self.qrels, self.run, cutoff=3, recall_cutoff=5)
        system = report["systems"]["bm25"]
        self.assertGreater(system["unjudged_return_rate"], 0)
        self.assertEqual(system["judged_returned"] + system["unjudged_returned"], 5)

    def test_duplicate_qrel_fails_closed(self):
        with self.assertRaisesRegex(EvaluationError, "duplicate qrel"):
            evaluate(self.queries, self.qrels + [self.qrels[0]], self.run)

    def test_duplicate_run_doc_fails_closed(self):
        with self.assertRaisesRegex(EvaluationError, "duplicate run document"):
            evaluate(self.queries, self.qrels, self.run + [self.run[0]])

    def test_duplicate_rank_fails_closed(self):
        bad = [dict(row) for row in self.run]
        bad[1]["rank"] = "1"
        with self.assertRaisesRegex(EvaluationError, "duplicate rank"):
            evaluate(self.queries, self.qrels, bad)

    def test_invalid_relation_fails_closed(self):
        bad = [dict(row) for row in self.run]
        bad[0]["relation"] = "exactish"
        with self.assertRaisesRegex(EvaluationError, "invalid relation"):
            evaluate(self.queries, self.qrels, bad)

    def test_hard_unknown_claimed_eligible_counts_as_violation(self):
        report = evaluate(self.queries, self.qrels, self.run, cutoff=3, recall_cutoff=5)
        self.assertAlmostEqual(report["systems"]["bm25"]["eligible_hard_constraint_violation_rate"], 1 / 3, places=6)

    def test_human_qrels_override_system_reported_pass(self):
        run = [dict(row) for row in self.run]
        run.append({
            "system": "bm25", "query_id": "sa-001", "doc_id": "wrong-desk",
            "rank": "4", "relation": "unrelated", "claimed_lane": "eligible",
            "hard_status": "pass", "config_hash": "smoke", "snapshot_hash": "smoke",
        })
        report = evaluate(self.queries, self.qrels, run, cutoff=5, recall_cutoff=5)
        system = report["systems"]["bm25"]
        self.assertEqual(system["eligible_hard_constraint_violations"], 2)
        self.assertEqual(system["hard_status_mismatches"], 1)

    def test_run_must_cover_all_queries(self):
        with self.assertRaisesRegex(EvaluationError, "run/query coverage mismatch"):
            evaluate(self.queries, self.qrels, self.run[:-1])

    def test_seed_corpus_remains_explicitly_unjudged(self):
        rows = read_jsonl(ROOT / "queries-en-ZA-v0.1.jsonl")
        self.assertEqual(len(rows), 48)
        self.assertTrue(all(row["human_judgment_status"] == "not_annotated" for row in rows))


if __name__ == "__main__":
    unittest.main(verbosity=2)
