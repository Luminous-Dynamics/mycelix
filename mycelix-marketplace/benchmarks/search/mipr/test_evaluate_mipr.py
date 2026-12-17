import unittest

from evaluate_mipr import EvaluationError, evaluate, leaf_category


class MiprEvaluatorTests(unittest.TestCase):
    def setUp(self):
        self.queries = [{"idx": "1"}, {"idx": "2"}]
        self.corpus = [
            {"item_id": "p1", "treecate_full_path": "home-chair"},
            {"item_id": "p2", "treecate_full_path": "home-table"},
            {"item_id": "p3", "treecate_full_path": "home-chair"},
            {"item_id": "p4", "treecate_full_path": "tools-drill"},
            {"item_id": "p5", "treecate_full_path": "tools-bit"},
            {"item_id": "p6", "treecate_full_path": "food-tea"},
        ]
        self.qrels = [
            {"idx": "1", "items": [
                {"item_id": "p1", "final_grade": "L1"},
                {"item_id": "p2", "final_grade": "L1"},
                {"item_id": "p3", "final_grade": "L2"},
                {"item_id": "p4", "final_grade": "N1"},
                {"item_id": "p5", "final_grade": "N2"},
            ]},
            {"idx": "2", "items": [
                {"item_id": "p6", "final_grade": "L1"},
            ]},
        ]
        self.run = [
            {"qid": "1", "ranked": [
                {"did": "p1", "score": 0.9},
                {"did": "p4", "score": 0.8},
                {"did": "p2", "score": 0.7},
                {"did": "p3", "score": 0.6},
                {"did": "p5", "score": 0.5},
            ]},
            {"qid": "2", "ranked": [{"did": "p6", "score": 0.5}]},
        ]

    def test_official_grade_mapping_and_metrics(self):
        result = evaluate(self.queries, self.corpus, self.qrels, self.run, k=2)
        self.assertEqual(result["query_count"], 2)
        self.assertAlmostEqual(result["R-L1@k"], 75.0)
        self.assertAlmostEqual(result["Hit-L1@1"], 100.0)
        self.assertAlmostEqual(result["Hit-L1@k"], 100.0)
        self.assertAlmostEqual(result["SC-R-L1@k"], 75.0)
        self.assertAlmostEqual(result["N1_fraction_of_judged_results@k"], 33.3333)
        self.assertAlmostEqual(result["judged_coverage@k"], 100.0)

    def test_unjudged_results_are_zero_gain_but_not_hidden(self):
        run = [
            {"qid": "1", "ranked": [{"did": "p6"}]},
            {"qid": "2", "ranked": [{"did": "p6"}]},
        ]
        result = evaluate(self.queries, self.corpus, self.qrels, run, k=1)
        self.assertEqual(result["unjudged_returned_results@k"], 1)
        self.assertEqual(result["unjudged_return_rate@k"], 50.0)
        self.assertEqual(result["judged_coverage@k"], 50.0)

    def test_unknown_corpus_id_fails(self):
        run = [
            {"qid": "1", "ranked": [{"did": "missing"}]},
            {"qid": "2", "ranked": [{"did": "p6"}]},
        ]
        with self.assertRaises(EvaluationError):
            evaluate(self.queries, self.corpus, self.qrels, run)

    def test_duplicate_run_query_fails(self):
        run = self.run + [self.run[0]]
        with self.assertRaises(EvaluationError):
            evaluate(self.queries, self.corpus, self.qrels, run)

    def test_duplicate_result_id_fails(self):
        run = [
            {"qid": "1", "ranked": [{"did": "p1"}, {"did": "p1"}]},
            {"qid": "2", "ranked": [{"did": "p6"}]},
        ]
        with self.assertRaises(EvaluationError):
            evaluate(self.queries, self.corpus, self.qrels, run)

    def test_missing_query_run_fails(self):
        with self.assertRaises(EvaluationError):
            evaluate(self.queries, self.corpus, self.qrels, self.run[:1])

    def test_query_qrel_coverage_mismatch_fails(self):
        with self.assertRaises(EvaluationError):
            evaluate(self.queries, self.corpus, self.qrels[:1], self.run)

    def test_qrels_reject_unknown_grade(self):
        qrels = [dict(self.qrels[0]), self.qrels[1]]
        qrels[0] = {"idx": "1", "items": [{"item_id": "p1", "final_grade": "L3"}]}
        with self.assertRaises(EvaluationError):
            evaluate(self.queries, self.corpus, qrels, self.run)

    def test_rank_order_must_be_descending_when_scores_present(self):
        run = [
            {"qid": "1", "ranked": [{"did": "p1", "score": 0.2}, {"did": "p2", "score": 0.9}]},
            {"qid": "2", "ranked": [{"did": "p6", "score": 0.1}]},
        ]
        with self.assertRaises(EvaluationError):
            evaluate(self.queries, self.corpus, self.qrels, run)

    def test_partial_scores_with_unscored_prefix_fail(self):
        run = [
            {"qid": "1", "ranked": [{"did": "p1"}, {"did": "p2", "score": 0.8}]},
            {"qid": "2", "ranked": [{"did": "p6"}]},
        ]
        with self.assertRaisesRegex(EvaluationError, "scores must be present on every result or none"):
            evaluate(self.queries, self.corpus, self.qrels, run)

    def test_partial_scores_with_unscored_suffix_fail(self):
        run = [
            {"qid": "1", "ranked": [{"did": "p1", "score": 0.9}, {"did": "p2"}]},
            {"qid": "2", "ranked": [{"did": "p6"}]},
        ]
        with self.assertRaisesRegex(EvaluationError, "scores must be present on every result or none"):
            evaluate(self.queries, self.corpus, self.qrels, run)

    def test_leaf_category_extraction(self):
        self.assertEqual(leaf_category("家清-环境清洁-清洁剂-除垢剂"), "除垢剂")

    def test_multi_solution_subset_is_reported_separately(self):
        result = evaluate(self.queries, self.corpus, self.qrels, self.run, k=10)
        self.assertEqual(result["SC-R-L1@k_multi_solution"], 100.0)


if __name__ == "__main__":
    unittest.main()
