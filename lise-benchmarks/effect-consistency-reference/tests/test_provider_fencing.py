from __future__ import annotations

import hashlib
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from provider_fencing import check_history  # noqa: E402

FIXTURE_PATH = ROOT / "fixtures" / "provider-fencing.v1.json"
ORACLE_PATH = ROOT / "fixtures" / "provider-fencing.oracle.v1.json"
FIXTURE = json.loads(FIXTURE_PATH.read_text(encoding="utf-8"))
ORACLE = json.loads(ORACLE_PATH.read_text(encoding="utf-8"))


class ProviderFencingCorpusTests(unittest.TestCase):
    def test_fixture_bytes_match_pinned_digest(self) -> None:
        expected = ORACLE["fixture_sha256"]
        actual = hashlib.sha256(FIXTURE_PATH.read_bytes()).hexdigest()
        self.assertEqual(actual, expected)

    def test_exactly_eleven_provider_fencing_histories(self) -> None:
        self.assertEqual(FIXTURE["count"], 11)
        self.assertEqual(len(FIXTURE["histories"]), 11)
        self.assertEqual(len({h["id"] for h in FIXTURE["histories"]}), 11)
        self.assertEqual(ORACLE["history_count"], 11)

    def test_independent_oracle_matches_all_histories(self) -> None:
        expected = {row["history_id"]: row for row in ORACLE["rows"]}
        self.assertEqual(set(expected), {h["id"] for h in FIXTURE["histories"]})
        mismatches = []
        for history in FIXTURE["histories"]:
            actual = check_history(history)
            row = expected[history["id"]]
            observed = {
                "results": actual["results"],
                "violations": actual["violations"],
                "effect_count": actual["effect_count"],
            }
            wanted = {
                "results": row["expected_results"],
                "violations": row["expected_violations"],
                "effect_count": row["expected_effect_count"],
            }
            if observed != wanted:
                mismatches.append((history["id"], wanted, observed))
        self.assertEqual(mismatches, [])

    def test_direct_route_negative_control_is_detected(self) -> None:
        history = next(h for h in FIXTURE["histories"] if h["id"].startswith("H054"))
        result = check_history(history)
        self.assertIn("E_UNFENCED_DIRECT_ROUTE_EFFECT", result["violations"])
        self.assertEqual(result["effect_count"], 1)

    def test_read_only_reconciliation_survives_mutation_pause(self) -> None:
        for prefix in ("H053", "H055", "H056"):
            history = next(h for h in FIXTURE["histories"] if h["id"].startswith(prefix))
            result = check_history(history)
            self.assertEqual(result["results"][-1], "READ_ONLY_RECONCILIATION_AVAILABLE")

    def test_capability_is_not_issued_before_resource_activation(self) -> None:
        history = {
            "id": "MUTATION-ISSUE-BEFORE-ACTIVATION",
            "events": [
                {"kind": "issue_capability", "capability_id": "premature", "owner": "o", "resource": "r", "generation": 1, "operation_id": "op", "fingerprint": "fp"}
            ],
        }
        result = check_history(history)
        self.assertEqual(result["results"], ["GENERATION_NOT_ACTIVATED"])
        self.assertEqual(result["violations"], [])
        self.assertEqual(result["effect_count"], 0)

    def test_resource_generation_cannot_move_backwards(self) -> None:
        history = {
            "id": "MUTATION-GENERATION-ROLLBACK",
            "events": [
                {"kind": "activate_generation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "activate_generation", "owner": "o", "resource": "r", "generation": 1}
            ],
        }
        result = check_history(history)
        self.assertEqual(result["results"], ["GENERATION_ACTIVATED", "REJECTED_NON_MONOTONIC"])
        self.assertEqual(result["effects"], [])

    def test_changed_fingerprint_under_provider_idempotency_key_conflicts(self) -> None:
        history = {
            "id": "MUTATION-IDEMPOTENCY-FINGERPRINT-CONFLICT",
            "events": [
                {"kind": "activate_generation", "owner": "o", "resource": "r", "generation": 1},
                {"kind": "issue_capability", "capability_id": "cap-a", "owner": "o", "resource": "r", "generation": 1, "operation_id": "same-op", "fingerprint": "fp-a"},
                {"kind": "dispatch", "capability_id": "cap-a", "route": "provider"},
                {"kind": "issue_capability", "capability_id": "cap-b", "owner": "o", "resource": "r", "generation": 1, "operation_id": "same-op", "fingerprint": "fp-b"},
                {"kind": "dispatch", "capability_id": "cap-b", "route": "provider"}
            ],
        }
        result = check_history(history)
        self.assertEqual(result["results"][-1], "IDEMPOTENCY_CONFLICT")
        self.assertEqual(result["effect_count"], 1)

    def test_fencing_generations_are_scoped_to_owner_and_resource(self) -> None:
        history = {
            "id": "MUTATION-RESOURCE-SCOPING",
            "events": [
                {"kind": "activate_generation", "owner": "o", "resource": "r-a", "generation": 3},
                {"kind": "activate_generation", "owner": "o", "resource": "r-b", "generation": 1},
                {"kind": "issue_capability", "capability_id": "cap-b", "owner": "o", "resource": "r-b", "generation": 1, "operation_id": "op-b", "fingerprint": "fp-b"},
                {"kind": "dispatch", "capability_id": "cap-b", "route": "provider"}
            ],
        }
        result = check_history(history)
        self.assertEqual(result["results"][-1], "APPLIED")
        self.assertEqual(result["effect_count"], 1)

    def test_old_generation_never_creates_new_effect_after_activation(self) -> None:
        for prefix in ("H049", "H050", "H051", "H052"):
            history = next(h for h in FIXTURE["histories"] if h["id"].startswith(prefix))
            result = check_history(history)
            self.assertNotIn("E_STALE_GENERATION_EFFECT", result["violations"])

    def test_provider_fence_register_rollback_is_an_explicit_negative_control(self) -> None:
        history = next(h for h in FIXTURE["histories"] if h["id"].startswith("H057"))
        result = check_history(history)
        self.assertIn("E_PROVIDER_FENCE_REGISTER_ROLLBACK", result["violations"])
        self.assertEqual(result["results"][-1], "APPLIED")
        self.assertEqual(result["effect_count"], 1)

    def test_provider_idempotency_ledger_rollback_is_an_explicit_negative_control(self) -> None:
        history = next(h for h in FIXTURE["histories"] if h["id"].startswith("H058"))
        result = check_history(history)
        self.assertIn("E_PROVIDER_IDEMPOTENCY_LEDGER_ROLLBACK", result["violations"])
        self.assertIn("E_DUPLICATE_EFFECT_AFTER_IDEMPOTENCY_ROLLBACK", result["violations"])
        self.assertEqual(result["effect_count"], 2)

    def test_lost_provider_activation_ack_requires_reconciliation(self) -> None:
        history = next(h for h in FIXTURE["histories"] if h["id"].startswith("H059"))
        result = check_history(history)
        self.assertEqual(result["results"][4], "ACTIVATION_NOT_ACKNOWLEDGED")
        self.assertEqual(result["results"][5], "FENCED_STALE_GENERATION")
        self.assertEqual(result["results"][7], "GENERATION_ACTIVATION_ACKNOWLEDGED")
        self.assertEqual(result["results"][-1], "APPLIED")
        self.assertEqual(result["effect_count"], 1)

    def test_exact_generation_activation_request_is_idempotent(self) -> None:
        history = {
            "id": "MUTATION-EXACT-ACTIVATION-REQUEST-RETRY",
            "events": [
                {"kind": "activate_generation", "owner": "o", "resource": "r", "generation": 1},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "resource_activate_generation", "owner": "o", "resource": "r", "generation": 2}
            ]
        }
        result = check_history(history)
        self.assertEqual(result["results"], [
            "GENERATION_ACTIVATED",
            "GENERATION_ACTIVATION_REQUESTED",
            "ALREADY_REQUESTED",
            "RESOURCE_GENERATION_ACTIVATED"
        ])
        self.assertEqual(result["violations"], [])
        self.assertEqual(result["effect_count"], 0)

    def test_new_generation_is_held_until_previous_activation_is_reconciled(self) -> None:
        history = {
            "id": "MUTATION-NO-OVERLAPPING-GENERATION-HANDOFFS",
            "events": [
                {"kind": "activate_generation", "owner": "o", "resource": "r", "generation": 1},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "resource_activate_generation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 3},
                {"kind": "reconcile_generation_activation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 3}
            ]
        }
        result = check_history(history)
        self.assertEqual(result["results"], [
            "GENERATION_ACTIVATED",
            "GENERATION_ACTIVATION_REQUESTED",
            "RESOURCE_GENERATION_ACTIVATED",
            "ALREADY_REQUESTED",
            "ACTIVATION_ACK_PENDING",
            "GENERATION_ACTIVATION_ACKNOWLEDGED",
            "GENERATION_ACTIVATION_REQUESTED"
        ])
        self.assertEqual(result["violations"], [])
        self.assertEqual(result["effect_count"], 0)

    def test_unapplied_activation_request_cannot_be_superseded(self) -> None:
        history = {
            "id": "MUTATION-UNAPPLIED-ACTIVATION-REQUEST-IN-FLIGHT",
            "events": [
                {"kind": "activate_generation", "owner": "o", "resource": "r", "generation": 1},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 3},
                {"kind": "resource_activate_generation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "reconcile_generation_activation", "owner": "o", "resource": "r", "generation": 2},
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 3}
            ]
        }
        result = check_history(history)
        self.assertEqual(result["results"], [
            "GENERATION_ACTIVATED",
            "GENERATION_ACTIVATION_REQUESTED",
            "ALREADY_REQUESTED",
            "ACTIVATION_ACK_PENDING",
            "RESOURCE_GENERATION_ACTIVATED",
            "GENERATION_ACTIVATION_ACKNOWLEDGED",
            "GENERATION_ACTIVATION_REQUESTED"
        ])
        self.assertEqual(result["violations"], [])
        self.assertEqual(result["effect_count"], 0)

    def test_resource_activation_does_not_implicitly_acknowledge_authority(self) -> None:
        history = {
            "id": "MUTATION-RESOURCE-ACTIVATED-ACK-LOST",
            "events": [
                {"kind": "request_generation_activation", "owner": "o", "resource": "r", "generation": 1},
                {"kind": "resource_activate_generation", "owner": "o", "resource": "r", "generation": 1},
                {"kind": "issue_capability", "capability_id": "c", "owner": "o", "resource": "r", "generation": 1, "operation_id": "op", "fingerprint": "fp"}
            ]
        }
        result = check_history(history)
        self.assertEqual(result["results"], ["GENERATION_ACTIVATION_REQUESTED", "RESOURCE_GENERATION_ACTIVATED", "ACTIVATION_NOT_ACKNOWLEDGED"])
        self.assertEqual(result["effect_count"], 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
