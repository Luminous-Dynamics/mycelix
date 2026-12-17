import copy
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from compare_snapshots import InputError, reconcile, validate_snapshot  # noqa: E402


def snapshot(snapshot_id, posted, value="MADRS", scope=None, role="registered", state="observed"):
    return {
        "schema_version": "aurelia.snapshot.v1",
        "trial_id": "NCT00000001",
        "snapshot_id": snapshot_id,
        "provider": "synthetic_registry",
        "version_id": snapshot_id,
        "publicly_available_at": posted,
        "availability_time_type": "actual",
        "retrieved_at": "2026-12-17T10:00:00Z",
        "source_locator": f"https://example.invalid/{snapshot_id}",
        "source_hash_status": "not_archived",
        "source_content_sha256": None,
        "original_bytes_archived": False,
        "assertions": [{
            "assertion_id": f"{snapshot_id}-a1",
            "logical_key": "primary_outcome:primary-1",
            "domain": "primary_outcome",
            "role": role,
            "value_type": "object",
            "state": state,
            "scope": scope or {"population": "randomized", "analysis_set": "ITT", "endpoint_id": "primary-1", "timepoint": "week 3", "hierarchy": "primary"},
            "value": {"measure": value},
        }],
    }


class CompareSnapshotsTests(unittest.TestCase):
    def setUp(self):
        self.before = snapshot("v1", "2026-01-01T10:00:00Z")
        self.after = snapshot("v2", "2026-02-01T10:00:00Z")
        self.as_of = "2026-03-01T00:00:00Z"

    def test_identical_values_match(self):
        result = reconcile(self.before, self.after, self.as_of)
        self.assertEqual(result["comparisons"][0]["status"], "MATCH")
        self.assertEqual(result["status"], "QUALIFIED_FOR_AS_OF_COMPARISON")

    def test_value_change_requires_human_review(self):
        self.after["assertions"][0]["value"] = {"measure": "HAM-D"}
        result = reconcile(self.before, self.after, self.as_of)
        self.assertEqual(result["comparisons"][0]["status"], "VALUE_CHANGED_REQUIRES_REVIEW")
        self.assertEqual(result["intent_or_misconduct"], "NOT_ASSESSED")

    def test_scope_mismatch_abstains(self):
        self.after["assertions"][0]["scope"]["analysis_set"] = "Safety"
        result = reconcile(self.before, self.after, self.as_of)
        self.assertEqual(result["comparisons"][0]["status"], "NOT_COMPARABLE_SCOPE_DIFFERENCE")

    def test_planned_vs_observed_not_called_contradiction(self):
        self.before["assertions"][0]["role"] = "planned"
        self.after["assertions"][0]["role"] = "observed"
        result = reconcile(self.before, self.after, self.as_of)
        self.assertEqual(result["comparisons"][0]["status"], "PLANNED_VS_OBSERVED_REQUIRES_REVIEW")

    def test_not_reported_is_not_zero(self):
        self.after["assertions"][0]["state"] = "not_reported"
        result = reconcile(self.before, self.after, self.as_of)
        self.assertEqual(result["comparisons"][0]["status"], "NOT_ASSESSABLE")

    def test_post_cutoff_snapshot_fails_closed(self):
        result = reconcile(self.before, self.after, "2026-01-15T00:00:00Z")
        self.assertEqual(result["status"], "NOT_QUALIFIED_TEMPORAL_LEAKAGE")
        self.assertEqual(result["comparisons"], [])

    def test_unknown_publication_time_abstains(self):
        self.after["availability_time_type"] = "unknown"
        self.after["publicly_available_at"] = None
        result = reconcile(self.before, self.after, self.as_of)
        self.assertEqual(result["status"], "NOT_QUALIFIED_INDETERMINATE_AVAILABILITY")
        self.assertEqual(result["comparisons"], [])

    def test_non_chronological_snapshots_rejected(self):
        self.before["publicly_available_at"] = "2026-03-01T00:00:00Z"
        self.after["publicly_available_at"] = "2026-02-01T00:00:00Z"
        with self.assertRaises(InputError):
            reconcile(self.before, self.after, self.as_of)

    def test_trial_id_mismatch_rejected(self):
        other = copy.deepcopy(self.after)
        other["trial_id"] = "NCT00000002"
        with self.assertRaises(InputError):
            reconcile(self.before, other, self.as_of)

    def test_duplicate_logical_keys_rejected(self):
        other = copy.deepcopy(self.after)
        other["assertions"].append(copy.deepcopy(other["assertions"][0]))
        with self.assertRaises(InputError):
            validate_snapshot(other)

    def test_unarchived_hash_must_not_be_fabricated(self):
        other = copy.deepcopy(self.after)
        other["source_content_sha256"] = "a" * 64
        with self.assertRaises(InputError):
            validate_snapshot(other)

    def test_naive_timestamp_rejected(self):
        other = copy.deepcopy(self.before)
        other["retrieved_at"] = "2026-12-17T10:00:00"
        with self.assertRaises(InputError):
            validate_snapshot(other)

    def test_missing_assertion_is_not_proof_of_deletion(self):
        self.after["assertions"] = []
        result = reconcile(self.before, self.after, self.as_of)
        self.assertEqual(result["comparisons"][0]["status"], "PRESENT_IN_OLD_ONLY")
        self.assertIn("does not prove deletion", result["comparisons"][0]["interpretation"])


if __name__ == "__main__":
    unittest.main()
