from __future__ import annotations

import copy
import unittest

from validate_ercc_pba_eight_value_crosswalk import (
    load_json,
    validate_evaluation,
    validate_manifest,
)


class CrosswalkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.manifest = load_json("ERCC_PBA_EIGHT_VALUE_CROSSWALK_V0_1.json")
        cls.manifest_schema = load_json("ERCC_PBA_EIGHT_VALUE_CROSSWALK_V0_1.schema.json")
        cls.evaluation_schema = load_json("ERCC_PBA_EIGHT_VALUE_EVALUATION_V0_1.schema.json")
        cls.example = load_json("ERCC_PBA_EIGHT_VALUE_EVALUATION_V0_1.example.json")

    def test_manifest_validates(self) -> None:
        validate_manifest(self.manifest, self.manifest_schema)

    def test_exact_eight_values(self) -> None:
        self.assertEqual({v["value_id"] for v in self.manifest["value_lenses"]}, {
            "autonomy", "dignity", "participation", "equity",
            "transparency", "sustainability", "knowledge", "solidarity",
        })

    def test_all_27_existing_scenarios_are_mapped_once(self) -> None:
        ids = [s["scenario_id"] for s in self.manifest["scenario_bindings"]]
        self.assertEqual(len(ids), 27)
        self.assertEqual(len(set(ids)), 27)

    def test_every_value_has_obligations(self) -> None:
        self.assertTrue(all(v["obligations"] for v in self.manifest["value_lenses"]))

    def test_evaluation_example_validates(self) -> None:
        validate_evaluation(self.example, self.evaluation_schema, self.manifest)

    def test_person_is_not_a_valid_evaluation_subject(self) -> None:
        record = copy.deepcopy(self.example)
        record["subject"]["kind"] = "person"
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_aggregate_score_is_rejected(self) -> None:
        record = copy.deepcopy(self.example)
        record["overall_score"] = 0.95
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_missing_value_lens_is_rejected(self) -> None:
        record = copy.deepcopy(self.example)
        record["findings"] = [f for f in record["findings"] if f["value_id"] != "equity"]
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_satisfied_without_evidence_is_rejected(self) -> None:
        record = copy.deepcopy(self.example)
        finding = next(f for f in record["findings"] if f["value_id"] == "autonomy")
        finding["evidence_refs"] = []
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_unknown_without_reason_is_rejected(self) -> None:
        record = copy.deepcopy(self.example)
        finding = next(f for f in record["findings"] if f["value_id"] == "dignity")
        finding.pop("unknown_reason")
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_contested_without_challenge_is_rejected(self) -> None:
        record = copy.deepcopy(self.example)
        finding = next(f for f in record["findings"] if f["value_id"] == "equity")
        finding.pop("challenge_ref")
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_not_applicable_without_external_review_is_rejected(self) -> None:
        record = copy.deepcopy(self.example)
        finding = next(f for f in record["findings"] if f["value_id"] == "sustainability")
        finding.pop("not_applicable")
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_unknown_obligation_reference_is_rejected(self) -> None:
        record = copy.deepcopy(self.example)
        finding = next(f for f in record["findings"] if f["value_id"] == "autonomy")
        finding["obligation_id"] = "DIG-99"
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_noncompensatory_finding_is_preserved(self) -> None:
        record = copy.deepcopy(self.example)
        solidarity = next(f for f in record["findings"] if f["value_id"] == "solidarity")
        self.assertEqual(solidarity["disposition"], "VIOLATED")
        autonomy = next(f for f in record["findings"] if f["value_id"] == "autonomy")
        self.assertEqual(autonomy["disposition"], "SATISFIED")
        # The record retains both findings; it never averages them into one score.
        self.assertNotIn("overall_score", record)

    def test_primary_value_must_list_its_scenario(self) -> None:
        manifest = copy.deepcopy(self.manifest)
        scenario_id = manifest["scenario_bindings"][0]["scenario_id"]
        primary = manifest["scenario_bindings"][0]["primary_value"]
        lens = next(v for v in manifest["value_lenses"] if v["value_id"] == primary)
        lens["scenario_ids"].remove(scenario_id)
        with self.assertRaises(ValueError):
            validate_manifest(manifest, self.manifest_schema)

    def test_duplicate_obligation_finding_is_rejected(self) -> None:
        record = copy.deepcopy(self.example)
        record["findings"].append(copy.deepcopy(record["findings"][0]))
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_not_applicable_metadata_on_satisfied_finding_is_rejected(self) -> None:
        record = copy.deepcopy(self.example)
        finding = next(f for f in record["findings"] if f["value_id"] == "autonomy")
        finding["not_applicable"] = {"rationale": "not really", "review_ref": "synthetic://review"}
        with self.assertRaises(ValueError):
            validate_evaluation(record, self.evaluation_schema, self.manifest)

    def test_primary_value_not_duplicated_as_secondary(self) -> None:
        manifest = copy.deepcopy(self.manifest)
        manifest["scenario_bindings"][0]["secondary_values"].append(manifest["scenario_bindings"][0]["primary_value"])
        with self.assertRaises(ValueError):
            validate_manifest(manifest, self.manifest_schema)


if __name__ == "__main__":
    unittest.main(verbosity=2)
