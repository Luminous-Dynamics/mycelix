import copy
import json
import unittest
from pathlib import Path
import jsonschema

from tools.validate_manifest import ManifestError, validate, validate_review_record


class LegalBenchManifestTests(unittest.TestCase):
    def setUp(self):
        root=Path(__file__).resolve().parents[1]
        self.manifest=json.loads((root/"fixtures"/"legal-bench-task-shells-v0.1.json").read_text())
        self.schema=json.loads((root/"schemas"/"legal-bench-task-manifest-v0.1.schema.json").read_text())
        self.review_schema=json.loads((root/"schemas"/"legal-bench-review-v0.1.schema.json").read_text())

    def test_draft_2020_12_schema_valid(self):
        jsonschema.Draft202012Validator.check_schema(self.schema)

    def test_reviewer_schema_is_valid_draft_2020_12(self):
        jsonschema.Draft202012Validator.check_schema(self.review_schema)

    def test_shell_manifest_matches_schema(self):
        errors=list(jsonschema.Draft202012Validator(self.schema).iter_errors(self.manifest))
        self.assertEqual(errors,[])

    def test_twelve_synthetic_shells_pass(self):
        self.assertEqual(validate(self.manifest),12)

    def test_real_prompt_text_not_admitted(self):
        bad=copy.deepcopy(self.manifest)
        bad["tasks"][0]["prompt_text_included"]=True
        with self.assertRaises(ManifestError):
            validate(bad)

    def test_adjudicated_labels_not_fabricated(self):
        bad=copy.deepcopy(self.manifest)
        bad["tasks"][0]["expert_review_state"]="COMPLETE"
        with self.assertRaises(ManifestError):
            validate(bad)

    def test_hidden_holdout_not_exposed_in_public_fixture(self):
        bad=copy.deepcopy(self.manifest)
        bad["tasks"][0]["partition"]="HOLDOUT"
        with self.assertRaises(ManifestError):
            validate(bad)

    def test_unknown_source_ref_rejected(self):
        bad=copy.deepcopy(self.manifest)
        bad["tasks"][0]["source_refs"]=["urn:mycelix:synthetic-legal-source:missing"]
        with self.assertRaises(ManifestError):
            validate(bad)

    def test_missing_source_permission_digest_rejected(self):
        bad=copy.deepcopy(self.manifest)
        bad["source_permissions"][0]["terms_sha256"]="0"*64
        with self.assertRaises(ManifestError):
            validate(bad)

    def test_weighted_composite_cannot_be_enabled(self):
        bad=copy.deepcopy(self.manifest)
        bad["evaluation_lanes"]["operations"]["weighted_composite_forbidden"]=False
        with self.assertRaises(ManifestError):
            validate(bad)

    def test_model_grader_requires_heldout_calibration(self):
        bad=copy.deepcopy(self.manifest)
        bad["evaluation_lanes"]["expert_quality"]["model_grader_requires_heldout_calibration"]=False
        with self.assertRaises(ManifestError):
            validate(bad)

    def test_human_review_remains_primary(self):
        bad=copy.deepcopy(self.manifest)
        bad["evaluation_lanes"]["expert_quality"]["human_labels_primary"]=False
        with self.assertRaises(ManifestError):
            validate(bad)


    def review_record(self):
        return {
            "review_id":"REVIEW-SYNTH-001","task_id":"LEGAL-QUAL-001",
            "reviewer_pseudonym":"reviewer-pseudo:alpha-001",
            "qualification_reference":"urn:mycelix:reviewer-qualification:synth-001",
            "jurisdiction_expertise":["ZA"],"candidate_a":"blind-A","candidate_b":"blind-B",
            "hard_gate_a":"PASS","hard_gate_b":"PASS","eligible_for_preference":True,
            "usable_a":"YES","complete_a":"UNSURE","usable_b":"YES","complete_b":"YES",
            "preferred_candidate":"B",
            "attribute_ratings":{"reasoning":4,"accuracy":5,"completeness":4,"task_fit":4,"counterauthority":5,"clarity":4},
            "conflict_disclosed":True,"rubric_version":"rubric-v0.1","reviewed_at":"2026-12-18T08:00:00Z"
        }

    def test_reviewer_record_schema_accepts_valid_pair(self):
        jsonschema.Draft202012Validator(self.review_schema).validate(self.review_record())

    def test_reviewer_record_semantics_accept_valid_pair(self):
        validate_review_record(self.review_record())

    def test_failed_gate_is_schema_invalid_for_preference(self):
        record=self.review_record()
        record["hard_gate_a"]="FAIL"
        record["eligible_for_preference"]=True
        with self.assertRaises(jsonschema.ValidationError):
            jsonschema.Draft202012Validator(self.review_schema).validate(record)

    def test_failed_gate_is_semantically_ineligible(self):
        record=self.review_record()
        record["hard_gate_a"]="FAIL"
        record["eligible_for_preference"]=False
        record["preferred_candidate"]="NOT_RANKED_GATE_FAILURE"
        validate_review_record(record)

    def test_indeterminate_gate_cannot_be_ranked(self):
        record=self.review_record()
        record["hard_gate_b"]="INDETERMINATE"
        with self.assertRaises(jsonschema.ValidationError):
            jsonschema.Draft202012Validator(self.review_schema).validate(record)

    def test_passing_pair_must_be_preference_eligible(self):
        record=self.review_record()
        record["eligible_for_preference"]=False
        with self.assertRaises(ManifestError):
            validate_review_record(record)

    def test_pseudonym_required(self):
        record=self.review_record()
        record["reviewer_pseudonym"]="Jane Doe"
        with self.assertRaises(ManifestError):
            validate_review_record(record)

    def test_qualification_reference_must_be_opaque(self):
        record=self.review_record()
        record["qualification_reference"]="person-name@example.org"
        with self.assertRaises(ManifestError):
            validate_review_record(record)

    def test_candidate_ids_must_differ(self):
        record=self.review_record()
        record["candidate_b"]=record["candidate_a"]
        with self.assertRaises(ManifestError):
            validate_review_record(record)

    def test_review_time_requires_timezone(self):
        record=self.review_record()
        record["reviewed_at"]="2026-12-18T08:00:00"
        with self.assertRaises(ManifestError):
            validate_review_record(record)

    def test_boolean_cannot_be_used_as_numeric_score(self):
        record=self.review_record()
        record["attribute_ratings"]["accuracy"]=True
        with self.assertRaises(ManifestError):
            validate_review_record(record)

    def test_score_out_of_range_rejected(self):
        record=self.review_record()
        record["attribute_ratings"]["clarity"]=6
        with self.assertRaises(ManifestError):
            validate_review_record(record)

    def test_duplicate_task_id_rejected(self):
        bad=copy.deepcopy(self.manifest)
        bad["tasks"][1]["task_id"]=bad["tasks"][0]["task_id"]
        with self.assertRaises(ManifestError):
            validate(bad)


if __name__=="__main__":
    unittest.main()
