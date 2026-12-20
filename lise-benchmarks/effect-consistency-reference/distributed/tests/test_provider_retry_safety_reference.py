from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from provider_retry_safety_reference import evaluate

with (ROOT / "fixtures" / "provider_retry_safety_histories.v1.json").open(encoding="utf-8") as handle:
    CORPUS = json.load(handle)
with (ROOT / "fixtures" / "provider_retry_safety_oracle.v1.json").open(encoding="utf-8") as handle:
    ORACLE = json.load(handle)


class ProviderRetrySafetyTests(unittest.TestCase):
    def test_closed_schema_and_exact_corpus_count(self):
        schema = json.loads((ROOT / "provider-retry-safety-schema.v1.json").read_text(encoding="utf-8"))
        Draft202012Validator.check_schema(schema)
        Draft202012Validator(schema).validate(CORPUS)
        self.assertEqual(CORPUS["count"], 10)
        self.assertEqual(len(CORPUS["histories"]), 10)

    def test_schema_rejects_unrecognized_authority_or_lookup_field(self):
        schema = json.loads((ROOT / "provider-retry-safety-schema.v1.json").read_text(encoding="utf-8"))
        validator = Draft202012Validator(schema)
        mutated = json.loads(json.dumps(CORPUS))
        mutated["histories"][0]["input"]["exactly_once"] = True
        self.assertTrue(list(validator.iter_errors(mutated)))

    def test_reference_matches_independent_oracle(self):
        expected = {row["history_id"]: row for row in ORACLE["results"]}
        actual = {history["id"]: evaluate(history) for history in CORPUS["histories"]}
        self.assertEqual(actual, expected)

    def test_lost_ack_with_exact_record_reports_applied_without_retry(self):
        row = evaluate(CORPUS["histories"][0])
        self.assertEqual(row["disposition"], "PROVIDER_REPORTED_APPLIED")
        self.assertEqual(row["retry_action"], "NO_RETRY")
        self.assertEqual(row["effect_claim"], "PROVIDER_REPORTED_ONLY")

    def test_eventual_not_found_is_not_no_effect(self):
        row = evaluate(CORPUS["histories"][1])
        self.assertEqual(row["disposition"], "UNKNOWN_HOLD")
        self.assertFalse(row["mutation_admitted"])

    def test_aggregate_lookup_does_not_resolve_a_logical_operation(self):
        row = evaluate(CORPUS["histories"][2])
        self.assertEqual(row["disposition"], "UNKNOWN_HOLD")
        self.assertEqual(row["reservation"], "HELD")

    def test_key_created_only_on_retry_does_not_protect_first_attempt(self):
        row = evaluate(CORPUS["histories"][3])
        self.assertEqual(row["disposition"], "UNKNOWN_HOLD")
        self.assertFalse(row["mutation_admitted"])

    def test_pending_inflight_record_remains_held(self):
        row = evaluate(CORPUS["histories"][4])
        self.assertEqual(row["disposition"], "UNKNOWN_HOLD")

    def test_no_effect_certificate_without_delivery_fence_is_insufficient(self):
        row = evaluate(CORPUS["histories"][5])
        self.assertEqual(row["disposition"], "UNKNOWN_HOLD")
        self.assertFalse(row["mutation_admitted"])

    def test_certified_no_effect_and_closed_fence_allow_same_key_retry(self):
        row = evaluate(CORPUS["histories"][6])
        self.assertEqual(row["disposition"], "SAFE_RETRY_SAME_KEY")
        self.assertEqual(row["retry_action"], "RETRY_SAME_KEY")
        self.assertTrue(row["mutation_admitted"])

    def test_mismatched_provider_record_fingerprint_is_conflict(self):
        row = evaluate(CORPUS["histories"][7])
        self.assertEqual(row["disposition"], "CONFLICT_HOLD")
        self.assertFalse(row["mutation_admitted"])


    def test_same_key_cannot_transfer_to_different_logical_operation(self):
        row = evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P22")))
        self.assertEqual(row["disposition"], "CONFLICT_HOLD")
        self.assertFalse(row["mutation_admitted"])

    def test_same_key_cannot_retry_a_changed_payload_fingerprint(self):
        row = evaluate(next(x for x in CORPUS["histories"] if x["id"].startswith("P23")))
        self.assertEqual(row["disposition"], "CONFLICT_HOLD")
        self.assertFalse(row["mutation_admitted"])

    def test_p20_requires_all_provider_key_scope_and_recovery_guards(self):
        import copy

        p20 = next(x for x in CORPUS["histories"] if x["id"].startswith("P20"))
        mutations = [
            ("provider_idempotency_contract", "UNKNOWN"),
            ("concurrent_duplicate_behavior", "UNKNOWN"),
            ("provider_scope_matches", False),
            ("key_retention_valid", False),
            ("first_attempt_key_bound", False),
            ("retry_key_same_as_first", False),
            ("logical_operation_id_matches", False),
            ("retry_fingerprint_matches", False),
            ("lookup_consistency", "eventual"),
            ("inflight_bound_closed", False),
            ("terminal_no_effect_certificate", False),
            ("delivery_fence_closed", False),
            ("late_commit_possible", True),
        ]
        for field, unsafe_value in mutations:
            mutant = copy.deepcopy(p20)
            mutant["input"][field] = unsafe_value
            result = evaluate(mutant)
            self.assertNotEqual(
                result["disposition"],
                "SAFE_RETRY_SAME_KEY",
                f"unsafe P20 mutation passed: {field}",
            )
            self.assertFalse(result["mutation_admitted"], field)

    def test_schema_requires_qualified_provider_scope_and_key_lifetime_fields(self):
        schema = json.loads((ROOT / "provider-retry-safety-schema.v1.json").read_text(encoding="utf-8"))
        validator = Draft202012Validator(schema)
        mutated = json.loads(json.dumps(CORPUS))
        mutated["histories"][6]["input"].pop("provider_scope_matches")
        self.assertTrue(list(validator.iter_errors(mutated)))

if __name__ == "__main__":
    unittest.main(verbosity=2)
