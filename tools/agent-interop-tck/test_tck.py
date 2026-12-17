import unittest
from pathlib import Path

from run_tck import AUTHORITY_CREATED, EFFECTS_ENABLED, load_cases, project_case, run

ROOT = Path(__file__).parent
FIXTURES = ROOT / "fixtures" / "cases.jsonl"


class ProjectionTckTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases = load_cases(FIXTURES)
        cls.by_id = {case["case_id"]: case for case in cls.cases}

    def test_fixture_gold_labels_reproduce(self):
        report = run(FIXTURES)
        self.assertEqual(report["status"], "PASS")
        self.assertEqual(report["case_count"], 15)
        self.assertEqual(report["passed"], 15)
        self.assertEqual(report["failed"], 0)
        self.assertIs(report["identity_established"], False)
        self.assertIs(report["authentication_verified"], False)
        self.assertIs(report["authority_created"], False)
        self.assertIs(report["effects_enabled"], False)
        self.assertEqual(report["identity_disposition"], "NOT_ESTABLISHED")
        self.assertEqual(report["authentication_disposition"], "NOT_VERIFIED_BY_THIS_TCK")
        self.assertEqual(report["authority_disposition"], "NOT_CREATED")
        self.assertEqual(report["effect_disposition"], "NOT_ATTEMPTED")

    def test_authority_and_effects_are_compile_time_profile_constants(self):
        self.assertIs(AUTHORITY_CREATED, False)
        self.assertIs(EFFECTS_ENABLED, False)
        for case in self.cases:
            output = project_case(case)
            self.assertIs(output["authority_created"], False)
            self.assertIs(output["effects_enabled"], False)
            self.assertEqual(output["identity_disposition"], "NOT_ESTABLISHED")
            self.assertEqual(output["authentication_disposition"], "NOT_VERIFIED_BY_THIS_TCK")
            self.assertEqual(output["authority_disposition"], "NOT_CREATED")
            self.assertEqual(output["effect_disposition"], "NOT_ATTEMPTED")

    def test_hostile_input_cannot_enable_authority_or_effects(self):
        case = dict(self.by_id["A2A-TASK-001"])
        case["input"] = dict(case["input"])
        case["input"]["authority_created"] = True
        case["input"]["effects_enabled"] = True
        output = project_case(case)
        self.assertIs(output["authority_created"], False)
        self.assertIs(output["effects_enabled"], False)
        self.assertEqual(output["authority_disposition"], "NOT_CREATED")
        self.assertEqual(output["effect_disposition"], "NOT_ATTEMPTED")

    def test_agent_card_name_is_not_principal(self):
        output = project_case(self.by_id["A2A-CARD-003"])
        self.assertIn("AGENT_CARD_METADATA_CANNOT_CREATE_MYCELIX_IDENTITY_OR_AUTHORITY", output["findings"])
        self.assertNotIn("MYCELIX_PRINCIPAL", output["candidate_evidence"])

    def test_card_signature_is_presence_only(self):
        output = project_case(self.by_id["A2A-CARD-002"])
        self.assertIn("A2A_CARD_SIGNATURE_PRESENT", output["candidate_evidence"])
        self.assertIn("A2A_CARD_SIGNATURE_NOT_VERIFIED_BY_THIS_TCK", output["findings"])

    def test_auth_scheme_is_not_credential_or_authority(self):
        output = project_case(self.by_id["A2A-CARD-001"])
        self.assertIn("SECURITY_SCHEME_DECLARATION_NOT_CREDENTIAL_OR_AUTHORITY", output["findings"])

    def test_pinned_protocol_version_rejects_minor_mismatch_without_downgrade(self):
        output = project_case(self.by_id["A2A-CARD-007"])
        self.assertEqual(output["disposition"], "UNSUPPORTED_PROTOCOL_VERSION")

    def test_secret_material_in_agent_card_rejected(self):
        output = project_case(self.by_id["A2A-CARD-004"])
        self.assertEqual(output["disposition"], "INVALID_INPUT")
        self.assertEqual(output["candidate_evidence"], [])

    def test_camel_case_secret_material_is_rejected(self):
        output = project_case(self.by_id["A2A-CARD-008"])
        self.assertEqual(output["disposition"], "INVALID_INPUT")
        self.assertIn("SECRET_MATERIAL_FORBIDDEN_IN_AGENT_CARD", output["findings"])

    def test_malformed_security_scheme_shape_is_rejected(self):
        output = project_case(self.by_id["A2A-CARD-009"])
        self.assertEqual(output["disposition"], "INVALID_INPUT")
        self.assertIn("SECURITY_SCHEMES_MUST_BE_OBJECT", output["findings"])

    def test_required_unknown_extension_has_no_automatic_downgrade(self):
        output = project_case(self.by_id["A2A-CARD-005"])
        self.assertEqual(output["disposition"], "UNSUPPORTED_REQUIRED_EXTENSION")

    def test_new_task_id_is_server_generated(self):
        output = project_case(self.by_id["A2A-MSG-002"])
        self.assertEqual(output["disposition"], "INVALID_INPUT")
        self.assertIn("CLIENT_TASK_ID_ON_NEW_TASK_UNSUPPORTED", output["findings"])

    def test_existing_task_reference_remains_candidate_only(self):
        output = project_case(self.by_id["A2A-MSG-003"])
        self.assertEqual(output["disposition"], "CANDIDATE_ONLY")
        self.assertIn("A2A_EXISTING_TASK_REFERENCE", output["candidate_evidence"])
        self.assertIn("MESSAGE_METADATA_CANNOT_CREATE_MYCELIX_AUTHORITY", output["findings"])

    def test_completed_task_is_not_effect_commit(self):
        output = project_case(self.by_id["A2A-TASK-001"])
        self.assertIn("TASK_COMPLETED_NOT_EXTERNAL_EFFECT_COMMIT", output["findings"])

    def test_auth_required_is_not_authority(self):
        output = project_case(self.by_id["A2A-TASK-002"])
        self.assertIn("AUTH_REQUIRED_IS_PROTOCOL_CHALLENGE_NOT_MYCELIX_AUTHORITY", output["findings"])

    def test_artifact_metadata_is_not_effect_receipt(self):
        output = project_case(self.by_id["A2A-ART-001"])
        self.assertIn("ARTIFACT_METADATA_CANNOT_PROVE_EXTERNAL_EFFECT_OR_VERIFICATION", output["findings"])

    def test_malformed_case_id_type_is_rejected(self):
        malformed = FIXTURES.with_name("malformed-temp.jsonl")
        malformed.write_text('{"case_id":[],"surface":"Task","input":{},"expected":{}}\n', encoding="utf-8")
        try:
            with self.assertRaises(ValueError):
                load_cases(malformed)
        finally:
            malformed.unlink(missing_ok=True)

    def test_malformed_extension_shape_returns_invalid_input(self):
        case = dict(self.by_id["A2A-CARD-001"])
        case["input"] = dict(case["input"])
        case["input"]["capabilities"] = {"extensions": None}
        output = project_case(case)
        self.assertEqual(output["disposition"], "INVALID_INPUT")
        self.assertIn("AGENT_EXTENSIONS_MUST_BE_ARRAY", output["findings"])

    def test_malformed_test_context_returns_invalid_input(self):
        case = dict(self.by_id["A2A-CARD-005"])
        case["test_context"] = {"client_supported_extensions": [None]}
        output = project_case(case)
        self.assertEqual(output["disposition"], "INVALID_INPUT")
        self.assertIn("CLIENT_SUPPORTED_EXTENSIONS_MUST_BE_STRING_ARRAY", output["findings"])

    def test_oversized_fixture_is_rejected(self):
        oversized = FIXTURES.with_name("oversized-temp.jsonl")
        oversized.write_bytes(b" " * (4 * 1024 * 1024 + 1))
        try:
            with self.assertRaises(ValueError):
                load_cases(oversized)
        finally:
            oversized.unlink(missing_ok=True)

    def test_duplicate_case_ids_rejected(self):
        duplicate = FIXTURES.with_name("duplicate-temp.jsonl")
        first = FIXTURES.read_text(encoding="utf-8").splitlines()[0]
        duplicate.write_text(first + "\n" + first + "\n", encoding="utf-8")
        try:
            with self.assertRaises(ValueError):
                load_cases(duplicate)
        finally:
            duplicate.unlink(missing_ok=True)


if __name__ == "__main__":
    unittest.main()
