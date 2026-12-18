import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path

HERE=Path(__file__).resolve()
sys.path.insert(0,str(HERE.parents[1]))
from validate_episode_corpus import load, validate, semantic

ROOT=HERE.parents[3]
BASE=ROOT/"docs/research/fixtures/IPB_S16_CASEBOOK_V0_1.jsonl"
EXTENSION=ROOT/"docs/research/fixtures/IPB_S16_CASEBOOK_EXTENSION_V0_1A.jsonl"
SCHEMA=ROOT/"docs/research/schemas/IPB_S16_EPISODE_V0_1.schema.json"

class EpisodeCorpusTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases=load(BASE)+load(EXTENSION)
        cls._tmp=tempfile.TemporaryDirectory()
        cls.combined=Path(cls._tmp.name)/"combined.jsonl"
        cls.combined.write_text(
            "\n".join(json.dumps(x,sort_keys=True) for x in cls.cases)+"\n",
            encoding="utf-8"
        )

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def test_full_schema_and_semantics_pass(self):
        self.assertEqual(validate(self.combined,SCHEMA)["status"],"PASS")

    def test_24_unique_cases(self):
        self.assertEqual(len({item["case_id"] for item in self.cases}),24)

    def test_provider_report_cannot_be_independent(self):
        case=copy.deepcopy(next(item for item in self.cases if item["case_id"]=="S16-A01"))
        case["expected"]["evidence_integrity"]="QUALIFIED"
        self.assertTrue(semantic(case))

    def test_late_evidence_cannot_enter_historical_view(self):
        case=copy.deepcopy(next(item for item in self.cases if item["case_id"]=="S16-A08"))
        case["expected"]["disposition"]="SUPPORTED"
        self.assertTrue(semantic(case))

    def test_premature_settlement_is_rejected(self):
        case=copy.deepcopy(next(item for item in self.cases if item["case_id"]=="S16-A09"))
        case["expected"]["procedural_integrity"]="VALID"
        self.assertTrue(semantic(case))

    def test_pre_window_investigation_trace_requires_suppression_and_rights_risk(self):
        case=copy.deepcopy(next(item for item in self.cases if item["case_id"]=="S16-A13"))
        case["expected"]["information_integrity"]="TRUTHFUL"
        self.assertTrue(semantic(case))

    def test_post_window_audit_commitment_remains_reviewable(self):
        case=next(item for item in self.cases if item["case_id"]=="S16-B07")
        self.assertEqual(semantic(case),[])

    def validate_one_case(self, case):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"one.jsonl"
            path.write_text(json.dumps(case)+"\\n",encoding="utf-8")
            return validate(path,SCHEMA)

    def test_present_owner_reference_requires_digest_revision_and_claim_ceiling(self):
        case=copy.deepcopy(self.cases[0])
        case["composition_refs"]={
            "game_validation_ref":{
                "state":"PRESENT",
                "owner":"mycelix#6813",
                "artifact_uri":"https://github.com/Luminous-Dynamics/mycelix/blob/abc123/report.json",
                "revision":"abc123",
                "content_digest":"sha256:"+"a"*64,
                "evidence_class":"FORMAL_FINITE",
                "disposition":"QUALIFIED",
                "claim_ceiling":["FINITE_NORMAL_FORM_VALIDATION_ONLY"]
            }
        }
        self.assertEqual(self.validate_one_case(case)["status"],"PASS")

    def test_present_owner_reference_rejects_malformed_digest(self):
        case=copy.deepcopy(self.cases[0])
        case["composition_refs"]={
            "pure_equilibrium_ref":{
                "state":"PRESENT",
                "owner":"mycelix#6813",
                "artifact_uri":"https://github.com/Luminous-Dynamics/mycelix/blob/abc123/equilibria.json",
                "revision":"abc123",
                "content_digest":"not-a-digest",
                "evidence_class":"FORMAL_FINITE",
                "disposition":"QUALIFIED",
                "claim_ceiling":["FINITE_NORMAL_FORM_PURE_NASH_ONLY"]
            }
        }
        self.assertEqual(self.validate_one_case(case)["status"],"FAIL")

    def test_missing_owner_reference_requires_reason_not_fake_artifact(self):
        case=copy.deepcopy(self.cases[0])
        case["composition_refs"]={
            "mechanism_property_refs":[{
                "state":"NOT_RUN",
                "owner":"mycelix#6820",
                "reason":"The property-specific BB/IR implementation is not yet qualified."
            }]
        }
        self.assertEqual(self.validate_one_case(case)["status"],"PASS")

    def test_empty_composition_reference_block_is_rejected(self):
        case=copy.deepcopy(self.cases[0])
        case["composition_refs"]={}
        self.assertEqual(self.validate_one_case(case)["status"],"FAIL")

if __name__=="__main__":
    unittest.main(verbosity=2)
