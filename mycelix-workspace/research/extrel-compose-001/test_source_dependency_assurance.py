from __future__ import annotations

import copy
import hashlib
import json
import random
import unittest
from pathlib import Path

from source_dependency_assurance import (
    AXIS_RELATIONS,
    GraphValidationError,
    assess_graph,
    load_fixture,
    review_scope_digest,
    validate_graph,
)

FIXTURE = Path(__file__).with_name("SOURCE_DEPENDENCY_FIXTURE_001.json")


def minimal_doc() -> dict:
    axes = list(AXIS_RELATIONS)
    coverage = {
        axis: {
            "state": "complete",
            "review_ref": f"review:{axis}",
            "reviewer_ref": "reviewer:test",
            "checked_at": "2026-12-17T12:00:00Z",
            "scope_manifest_ref": f"manifest:{axis}",
            "scope_manifest_digest": "sha256:" + hashlib.sha256(f"manifest:{axis}".encode()).hexdigest(),
            "review_method_ref": "method:dependency-inventory-v1",
        }
        for axis in axes
    }
    return {
        "profile_id": "test-profile",
        "schema_version": "0.2.0",
        "fixture_class": "synthetic_reference_only",
        "nodes": [
            {"id": "left", "kind": "evidence_artifact"},
            {"id": "right", "kind": "evidence_artifact"},
            {"id": "shared", "kind": "dependency"},
            {"id": "left-mid", "kind": "transform"},
            {"id": "right-mid", "kind": "transform"},
        ],
        "edges": [],
        "coverage": coverage,
        "comparisons": [{"id": "c1", "left": "left", "right": "right"}],
    }


class SourceDependencyAssuranceTests(unittest.TestCase):
    def test_fixture_is_explicitly_synthetic(self):
        doc = load_fixture(FIXTURE)
        self.assertEqual(doc["fixture_class"], "synthetic_reference_only")

    def test_fixture_is_valid(self):
        validate_graph(load_fixture(FIXTURE))

    def test_fixture_detects_common_raw_sample_transitively(self):
        result = assess_graph(load_fixture(FIXTURE))
        comp = result["comparisons"][0]
        lineage = comp["axes"]["observation_lineage"]
        self.assertEqual(lineage["state"], "declared_shared_dependency")
        self.assertEqual(lineage["shared_dependency_nodes"], ["raw-water-sample-17"])

    def test_fixture_detects_shared_instrument_calibration_and_operator(self):
        result = assess_graph(load_fixture(FIXTURE))
        comp = result["comparisons"][0]
        measurement = comp["axes"]["measurement_process"]
        self.assertEqual(measurement["state"], "declared_shared_dependency")
        self.assertEqual(
            measurement["shared_dependency_nodes"],
            ["calibration-2026-11", "operator-9", "sensor-4"],
        )

    def test_fixture_does_not_claim_independence(self):
        result = assess_graph(load_fixture(FIXTURE))
        for comparison in result["comparisons"]:
            self.assertEqual(
                comparison["independence_conclusion"],
                "not_established_by_this_profile",
            )

    def test_fixture_preserves_unknown_axes_even_when_other_axis_has_overlap(self):
        result = assess_graph(load_fixture(FIXTURE))
        comp = result["comparisons"][0]
        self.assertIn("chain_of_custody", comp["unknown_axes"])
        self.assertIn("analysis_process", comp["unknown_axes"])
        self.assertIn("governance_influence", comp["unknown_axes"])
        self.assertEqual(comp["overall"], "shared_dependencies_detected_other_axes_unknown")

    def _trusted_review_context(self, doc):
        return {record["review_ref"]: review_scope_digest(doc, axis)
                for axis, record in doc["coverage"].items() if record.get("state") == "complete"}

    def test_complete_review_metadata_without_external_verification_abstains(self):
        doc = minimal_doc()
        result = assess_graph(doc)["comparisons"][0]["axes"]["observation_lineage"]
        self.assertEqual(result["state"], "unverified_complete_claim")
        self.assertEqual(result["review_verification"], "external_verification_not_supplied")

    def test_verified_scope_binding_allows_scoped_no_declared_overlap(self):
        doc = minimal_doc()
        result = assess_graph(doc, self._trusted_review_context(doc))["comparisons"][0]
        self.assertEqual(result["overall"], "no_declared_shared_dependency_in_reviewed_scope")
        self.assertEqual(result["axes"]["observation_lineage"]["review_verification"], "verified_scope_binding_from_external_context")

    def test_review_attestation_does_not_replay_after_scope_mutation(self):
        doc = minimal_doc()
        trusted = self._trusted_review_context(doc)
        doc["nodes"][0]["owner"] = "tampered-owner"
        axis = assess_graph(doc, trusted)["comparisons"][0]["axes"]["observation_lineage"]
        self.assertEqual(axis["state"], "unverified_complete_claim")
        self.assertEqual(axis["review_verification"], "scope_digest_mismatch")

    def test_review_digest_changes_when_manifest_digest_changes(self):
        doc = minimal_doc()
        before = review_scope_digest(doc, "observation_lineage")
        doc["coverage"]["observation_lineage"]["scope_manifest_digest"] = "sha256:" + "b" * 64
        self.assertNotEqual(before, review_scope_digest(doc, "observation_lineage"))

    def test_review_scope_digest_is_input_order_invariant(self):
        doc = minimal_doc()
        before = review_scope_digest(doc, "observation_lineage")
        doc["nodes"].reverse()
        doc["comparisons"].reverse()
        self.assertEqual(before, review_scope_digest(doc, "observation_lineage"))

    def test_complete_coverage_requires_scope_manifest_and_method(self):
        doc = minimal_doc()
        del doc["coverage"]["analysis_process"]["review_method_ref"]
        with self.assertRaisesRegex(GraphValidationError, "review_method_ref"):
            validate_graph(doc)

    def test_incomplete_inventory_produces_unknown_not_independence(self):
        doc = minimal_doc()
        doc["coverage"]["measurement_process"] = {"state": "incomplete"}
        result = assess_graph(doc)["comparisons"][0]
        self.assertEqual(result["axes"]["measurement_process"]["state"], "unknown_or_incomplete")
        self.assertEqual(result["overall"], "unknown_or_incomplete")

    def test_explicit_unresolved_dependency_produces_unknown(self):
        doc = minimal_doc()
        doc["coverage"]["analysis_process"] = {"state": "incomplete"}
        doc["unresolved_dependencies"] = [
            {"axis": "analysis_process", "reference": "unknown:analyst-chain"}
        ]
        result = assess_graph(doc)["comparisons"][0]
        axis = result["axes"]["analysis_process"]
        self.assertEqual(axis["state"], "unknown_or_incomplete")
        self.assertEqual(axis["unresolved_references"], ["unknown:analyst-chain"])

    def test_known_shared_dependency_survives_incomplete_inventory(self):
        doc = minimal_doc()
        doc["coverage"]["measurement_process"] = {"state": "incomplete"}
        doc["edges"] = [
            {"from": "left", "to": "shared", "axis": "measurement_process", "relation": "same_instrument"},
            {"from": "right", "to": "shared", "axis": "measurement_process", "relation": "same_instrument"},
        ]
        axis = assess_graph(doc)["comparisons"][0]["axes"]["measurement_process"]
        self.assertEqual(axis["state"], "declared_shared_dependency")
        self.assertEqual(axis["shared_dependency_nodes"], ["shared"])

    def test_disputed_inventory_produces_unknown_when_no_overlap_is_declared(self):
        doc = minimal_doc()
        doc["coverage"]["governance_influence"] = {"state": "disputed"}
        result = assess_graph(doc)["comparisons"][0]
        self.assertEqual(result["axes"]["governance_influence"]["state"], "unknown_or_incomplete")

    def test_same_observer_or_owner_is_not_used_as_an_independence_shortcut(self):
        doc = minimal_doc()
        doc["nodes"][0]["owner"] = "institution-X"
        doc["nodes"][1]["owner"] = "institution-Y"
        result = assess_graph(doc)["comparisons"][0]
        self.assertEqual(result["independence_conclusion"], "not_established_by_this_profile")

    def test_lineage_paths_are_transitive_within_same_axis(self):
        doc = minimal_doc()
        doc["edges"] = [
            {"from": "left", "to": "left-mid", "axis": "observation_lineage", "relation": "derived_from"},
            {"from": "left-mid", "to": "shared", "axis": "observation_lineage", "relation": "uses_raw_observation"},
            {"from": "right", "to": "right-mid", "axis": "observation_lineage", "relation": "derived_from"},
            {"from": "right-mid", "to": "shared", "axis": "observation_lineage", "relation": "uses_raw_observation"},
        ]
        axis = assess_graph(doc)["comparisons"][0]["axes"]["observation_lineage"]
        self.assertEqual(axis["shared_dependency_nodes"], ["shared"])

    def test_dependency_paths_do_not_cross_axes(self):
        doc = minimal_doc()
        doc["edges"] = [
            {"from": "left", "to": "shared", "axis": "observation_lineage", "relation": "derived_from"},
            {"from": "right", "to": "shared", "axis": "measurement_process", "relation": "same_instrument"},
        ]
        result = assess_graph(doc, self._trusted_review_context(doc))["comparisons"][0]
        self.assertEqual(result["axes"]["observation_lineage"]["state"], "no_declared_shared_dependency_in_reviewed_scope")
        self.assertEqual(result["axes"]["measurement_process"]["state"], "no_declared_shared_dependency_in_reviewed_scope")

    def test_unknown_relation_for_axis_is_rejected(self):
        doc = minimal_doc()
        doc["edges"] = [
            {"from": "left", "to": "shared", "axis": "measurement_process", "relation": "derived_from"}
        ]
        with self.assertRaisesRegex(GraphValidationError, "not allowed on axis"):
            validate_graph(doc)

    def test_unknown_node_reference_is_rejected(self):
        doc = minimal_doc()
        doc["edges"] = [
            {"from": "left", "to": "missing", "axis": "observation_lineage", "relation": "derived_from"}
        ]
        with self.assertRaisesRegex(GraphValidationError, "unknown node"):
            validate_graph(doc)

    def test_duplicate_node_ids_are_rejected(self):
        doc = minimal_doc()
        doc["nodes"].append({"id": "left", "kind": "duplicate"})
        with self.assertRaisesRegex(GraphValidationError, "duplicate node"):
            validate_graph(doc)

    def test_duplicate_edges_are_rejected(self):
        doc = minimal_doc()
        edge = {"from": "left", "to": "shared", "axis": "observation_lineage", "relation": "derived_from"}
        doc["edges"] = [edge, copy.deepcopy(edge)]
        with self.assertRaisesRegex(GraphValidationError, "duplicate dependency edge"):
            validate_graph(doc)

    def test_dependency_cycle_is_rejected(self):
        doc = minimal_doc()
        doc["edges"] = [
            {"from": "left", "to": "left-mid", "axis": "observation_lineage", "relation": "derived_from"},
            {"from": "left-mid", "to": "left", "axis": "observation_lineage", "relation": "uses_raw_observation"},
        ]
        with self.assertRaisesRegex(GraphValidationError, "dependency cycle"):
            validate_graph(doc)

    def test_complete_coverage_requires_timezone_aware_timestamp(self):
        doc = minimal_doc()
        doc["coverage"]["analysis_process"]["checked_at"] = "2026-12-17T12:00:00"
        with self.assertRaisesRegex(GraphValidationError, "ISO-8601 datetime"):
            validate_graph(doc)

    def test_complete_coverage_requires_review_metadata(self):
        doc = minimal_doc()
        doc["coverage"]["analysis_process"] = {"state": "complete"}
        with self.assertRaisesRegex(GraphValidationError, "review_ref"):
            validate_graph(doc)

    def test_complete_coverage_cannot_hide_unresolved_refs(self):
        doc = minimal_doc()
        doc["unresolved_dependencies"] = [
            {"axis": "analysis_process", "reference": "unknown:lineage"}
        ]
        with self.assertRaisesRegex(GraphValidationError, "cannot be complete"):
            validate_graph(doc)

    def test_comparison_must_reference_distinct_known_nodes(self):
        doc = minimal_doc()
        doc["comparisons"][0]["right"] = "left"
        with self.assertRaisesRegex(GraphValidationError, "distinct nodes"):
            validate_graph(doc)

    def test_duplicate_comparison_ids_are_rejected(self):
        doc = minimal_doc()
        doc["comparisons"].append({"id": "c1", "left": "left", "right": "shared"})
        with self.assertRaisesRegex(GraphValidationError, "duplicate comparison id"):
            validate_graph(doc)

    def test_input_permutation_does_not_change_assessment(self):
        doc = load_fixture(FIXTURE)
        baseline = assess_graph(doc)
        randomizer = random.Random(20261217)
        for _ in range(100):
            variant = copy.deepcopy(doc)
            randomizer.shuffle(variant["nodes"])
            randomizer.shuffle(variant["edges"])
            randomizer.shuffle(variant["comparisons"])
            self.assertEqual(assess_graph(variant), baseline)

    def test_additional_unconnected_node_does_not_change_assessment(self):
        doc = load_fixture(FIXTURE)
        baseline = assess_graph(doc)
        doc["nodes"].append({"id": "irrelevant-node", "kind": "unused_artifact"})
        self.assertEqual(assess_graph(doc), baseline)

    def test_coverage_must_enumerate_all_axes(self):
        doc = minimal_doc()
        del doc["coverage"]["analysis_process"]
        with self.assertRaisesRegex(GraphValidationError, "every dependency axis"):
            validate_graph(doc)

    def test_unresolved_axis_must_be_known(self):
        doc = minimal_doc()
        doc["unresolved_dependencies"] = [
            {"axis": "unclassified", "reference": "unknown:lineage"}
        ]
        with self.assertRaisesRegex(GraphValidationError, "unknown unresolved dependency axis"):
            validate_graph(doc)


    def test_long_dependency_chain_does_not_hit_python_recursion_limit(self):
        doc = minimal_doc()
        depth = 1500
        dependency_ids = [f"chain-{index}" for index in range(depth)]
        doc["nodes"].extend({"id": node_id, "kind": "dependency"} for node_id in dependency_ids)
        chain = ["left", *dependency_ids]
        doc["edges"] = [
            {
                "from": source,
                "to": target,
                "axis": "observation_lineage",
                "relation": "derived_from",
            }
            for source, target in zip(chain, chain[1:])
        ]
        validate_graph(doc)

    def test_long_dependency_chain_cycle_is_rejected_without_recursion(self):
        doc = minimal_doc()
        depth = 1500
        dependency_ids = [f"chain-{index}" for index in range(depth)]
        doc["nodes"].extend({"id": node_id, "kind": "dependency"} for node_id in dependency_ids)
        chain = ["left", *dependency_ids]
        doc["edges"] = [
            {
                "from": source,
                "to": target,
                "axis": "observation_lineage",
                "relation": "derived_from",
            }
            for source, target in zip(chain, chain[1:])
        ]
        doc["edges"].append({
            "from": dependency_ids[-1],
            "to": "left",
            "axis": "observation_lineage",
            "relation": "uses_raw_observation",
        })
        with self.assertRaisesRegex(GraphValidationError, "dependency cycle"):
            validate_graph(doc)

if __name__ == "__main__":
    unittest.main(verbosity=2)
