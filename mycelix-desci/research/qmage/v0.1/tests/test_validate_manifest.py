import copy, json, tempfile, unittest
from pathlib import Path
from tools.validate_manifest import ROOT, semantic_errors, validate_document

SCHEMA = json.loads((ROOT / "manifest.schema.json").read_text())
FIXTURE = json.loads((ROOT / "fixtures/schema-only-incomplete.json").read_text())

class ManifestContractTests(unittest.TestCase):
    def test_schema_only_fixture_is_valid_but_incomplete(self):
        self.assertEqual(validate_document(FIXTURE, SCHEMA), [])
        self.assertEqual(FIXTURE["disposition"], "incomplete")

    def test_not_run_cannot_be_promoted_to_complete(self):
        doc = copy.deepcopy(FIXTURE); doc["disposition"] = "complete"
        self.assertTrue(any("disposition mismatch" in e for e in validate_document(doc, SCHEMA)))

    def test_float_q_cannot_claim_rational_coordinates(self):
        doc = copy.deepcopy(FIXTURE)
        point = doc["symmetry"]["q_points"][0]
        point["rationality_basis"] = "float_input_no_rationality_claim"
        self.assertTrue(any("must not supply rational coordinates" in e for e in semantic_errors(doc)))

    def test_exact_q_must_match_float_coordinate(self):
        doc = copy.deepcopy(FIXTURE)
        doc["symmetry"]["q_points"][0]["rational_coordinates"] = ["1/4", "1/3", "0/1"]
        self.assertTrue(any("do not match coordinates" in e for e in semantic_errors(doc)))

    def test_split_leakage_is_rejected(self):
        doc = copy.deepcopy(FIXTURE)
        doc["provenance"]["dataset_split"]["train_ids"] = ["same-sample"]
        doc["provenance"]["dataset_split"]["test_ids"] = ["same-sample"]
        self.assertTrue(any("dataset split leakage" in e for e in semantic_errors(doc)))

    def test_artifact_path_escape_is_rejected(self):
        doc = copy.deepcopy(FIXTURE)
        doc["artifacts"] = [{"artifact_id":"a","relative_path":"../escape","sha256":"0"*64}]
        with tempfile.TemporaryDirectory() as tmp:
            self.assertTrue(any("escapes artifact root" in e for e in semantic_errors(doc, Path(tmp))))

    def test_required_category_cannot_be_omitted(self):
        doc = copy.deepcopy(FIXTURE)
        doc["scope"]["required_evaluation_categories"].append("phonon")
        self.assertTrue(any("frozen evaluation policy requires category 'phonon'" in e for e in semantic_errors(doc)))

    def test_nonpass_requires_reason(self):
        doc = copy.deepcopy(FIXTURE)
        doc["evaluations"][0]["reason"] = ""
        self.assertTrue(any("non-pass status requires" in e for e in semantic_errors(doc)))

if __name__ == "__main__": unittest.main()
