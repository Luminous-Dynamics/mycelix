import unittest
from benchmarks.decision_metrics import (
    top_k_enrichment, selection_gain, selection_regret, interval_coverage,
    rmsep, external_error_degradation, mass_balance_closure,
    effective_biological_n, assert_group_disjoint,
    top_k_enrichment_at_threshold, mean_interval_width, cluster_bootstrap_mean_ci, value_of_information,
)

class DecisionMetricTests(unittest.TestCase):
    def test_top_k_enrichment(self):
        outcomes = {"a": 10, "b": 9, "c": 8, "d": 2, "e": 1, "f": 0}
        result = top_k_enrichment(["a", "b", "c", "d", "e", "f"], outcomes, 3)
        self.assertAlmostEqual(result["selected_hit_rate"], 1.0)
        self.assertGreater(result["enrichment"], 1.0)

    def test_selection_gain_and_regret(self):
        pool = [1, 2, 3, 4]
        self.assertAlmostEqual(selection_gain([3, 4], pool), 1.0)
        self.assertAlmostEqual(selection_regret([3, 4], pool), 0.0)
        self.assertAlmostEqual(selection_regret([1, 2], pool), 2.0)

    def test_interval_coverage(self):
        self.assertAlmostEqual(interval_coverage([1, 2, 3], [0, 2.1, 2], [1.5, 2.5, 4]), 2/3)

    def test_rmsep_and_external_transfer(self):
        self.assertAlmostEqual(rmsep([1, 2], [1, 4]), 2**0.5)
        self.assertAlmostEqual(external_error_degradation(0.5, 0.6), 0.2)

    def test_mass_balance_requires_all_fractions(self):
        with self.assertRaises(ValueError):
            mass_balance_closure({"pulp": 60, "seed": None}, 100, ["pulp", "seed"])
        result = mass_balance_closure(
            {"pulp": 60, "seed": 25, "shell": 10, "rejects": 5},
            100, ["pulp", "seed", "shell", "rejects"]
        )
        self.assertAlmostEqual(result["closure_fraction"], 1.0)

    def test_technical_replicates_do_not_inflate_biological_n(self):
        records = [
            {"entity": {"entity_id": "fruit-1"}, "replicate": {"replicate_class": "biological", "biological_parent_entity_id": "tree-1"}},
            {"entity": {"entity_id": "fruit-2"}, "replicate": {"replicate_class": "biological", "biological_parent_entity_id": "tree-1"}},
            {"entity": {"entity_id": "fruit-3"}, "replicate": {"replicate_class": "biological", "biological_parent_entity_id": "tree-2"}},
            {"entity": {"entity_id": "extract-1"}, "replicate": {"replicate_class": "technical", "biological_parent_entity_id": "tree-1"}},
            {"entity": {"entity_id": "injection-1"}, "replicate": {"replicate_class": "technical", "biological_parent_entity_id": "tree-1"}},
        ]
        self.assertEqual(effective_biological_n(records), 2)

    def test_group_split_guard_rejects_tree_leakage(self):
        train = [{"entity": {"entity_id": "fruit-a"}, "replicate": {"biological_parent_entity_id": "tree-1"}}]
        test = [{"entity": {"entity_id": "fruit-b"}, "replicate": {"biological_parent_entity_id": "tree-1"}}]
        with self.assertRaises(ValueError):
            assert_group_disjoint(train, test)

    def test_group_split_guard_accepts_disjoint_trees(self):
        train = [{"entity": {"entity_id": "fruit-a"}, "replicate": {"biological_parent_entity_id": "tree-1"}}]
        test = [{"entity": {"entity_id": "fruit-b"}, "replicate": {"biological_parent_entity_id": "tree-2"}}]
        assert_group_disjoint(train, test)


    def test_fixed_threshold_enrichment(self):
        outcomes = {"a": 10, "b": 9, "c": 8, "d": 2, "e": 1, "f": 0}
        result = top_k_enrichment_at_threshold(["a", "b", "c", "d", "e", "f"], outcomes, 3, 8)
        self.assertAlmostEqual(result["selected_hit_rate"], 1.0)
        self.assertAlmostEqual(result["enrichment"], 2.0)

    def test_interval_width_reports_sharpness(self):
        self.assertAlmostEqual(mean_interval_width([0, 1], [2, 4]), 2.5)

    def test_cluster_bootstrap_uses_independent_block_differences(self):
        first = cluster_bootstrap_mean_ci([1.0, 2.0, 3.0], n_boot=500, seed=7)
        second = cluster_bootstrap_mean_ci([1.0, 2.0, 3.0], n_boot=500, seed=7)
        self.assertEqual(first, second)
        self.assertEqual(first["cluster_count"], 3)
        self.assertLessEqual(first["ci_lower"], first["mean_difference"])
        self.assertGreaterEqual(first["ci_upper"], first["mean_difference"])

    def test_value_of_information_retains_negative_net_value(self):
        result = value_of_information(100, 95, 10)
        self.assertEqual(result["net_value"], -5)
        self.assertEqual(result["avoided_loss_per_cost"], 0.5)

if __name__ == "__main__":
    unittest.main()
