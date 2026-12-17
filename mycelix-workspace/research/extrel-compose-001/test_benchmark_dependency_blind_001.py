from __future__ import annotations

import copy
import unittest

from benchmark_dependency_blind_001 import AXIS_RELATIONS, RANDOM_CASES, build_corpus, score_corpus


class BlindDependencyBenchmarkTests(unittest.TestCase):
    def test_corpus_is_deterministic(self):
        a=build_corpus()
        b=build_corpus()
        self.assertEqual(a,b)

    def test_oracle_labels_are_not_embedded_in_predictor_input(self):
        cases,labels=build_corpus()
        self.assertEqual(len(cases),RANDOM_CASES+4)
        self.assertEqual(len(labels),RANDOM_CASES+4)
        for case in cases:
            self.assertNotIn("latent_shared_cause",case["input"])
            self.assertNotIn("shared_cause_ids",case["input"])

    def test_visible_dependency_detection_is_complete_in_generated_suite(self):
        cases,labels=build_corpus()
        report,_=score_corpus(cases,labels)
        self.assertEqual(report["metrics"]["visible_shared_detection_recall"],1.0)

    def test_hidden_common_causes_are_not_cleared_without_review_attestations(self):
        cases,labels=build_corpus()
        report,_=score_corpus(cases,labels)
        m=report["metrics"]
        self.assertGreater(m["factual_false_complete_claim_axes"],0)
        self.assertEqual(m["false_complete_clear_rate"],0.0)
        self.assertEqual(m["hidden_common_cause_abstention_rate"],1.0)

    def test_incomplete_hidden_common_cause_is_abstained(self):
        cases,labels=build_corpus()
        report,_=score_corpus(cases,labels)
        self.assertGreater(report["metrics"]["hidden_true_shared_abstained"],0)

    def test_identity_collisions_are_scored_as_false_overlap(self):
        cases,labels=build_corpus()
        report,_=score_corpus(cases,labels)
        self.assertGreater(report["metrics"]["false_declared_overlap_axes"],0)

    def test_twins_have_identical_inputs_opposite_truth_and_identical_predictions(self):
        cases,labels=build_corpus()
        report,_=score_corpus(cases,labels)
        self.assertEqual(len(report["twin_results"]),2)
        for pair in report["twin_results"]:
            self.assertTrue(pair["observed_inputs_identical"])
            self.assertTrue(pair["latent_truth_opposite"])
            self.assertTrue(pair["predictions_identical"])

    def test_scorer_rejects_oracle_label_mismatch(self):
        cases,labels=build_corpus()
        labels=copy.deepcopy(labels)
        labels.pop()
        with self.assertRaisesRegex(ValueError,"one-to-one ID mapping"):
            score_corpus(cases,labels)

    def test_all_dependency_axes_are_scored(self):
        cases,labels=build_corpus()
        report,rows=score_corpus(cases,labels)
        self.assertEqual(report["axis_check_count"],len(cases)*len(AXIS_RELATIONS))
        self.assertEqual(len(rows),report["axis_check_count"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
