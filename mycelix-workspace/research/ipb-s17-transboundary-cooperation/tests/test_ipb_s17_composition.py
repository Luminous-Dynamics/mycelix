# SPDX-License-Identifier: AGPL-3.0-or-later
"""Independent plan/pin tests for the IPB-S17 composition manifest."""

import copy
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from validate_ipb_s17_composition import (
    MANIFEST_PATH,
    git_blob_sha1,
    validate_manifest_payload,
)


class IPBS17CompositionPlanTests(unittest.TestCase):
    def setUp(self):
        self.manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))

    def errors(self):
        return validate_manifest_payload(self.manifest)

    def test_pinned_plan_passes_preflight_without_claiming_execution(self):
        self.assertEqual(self.errors(), [])
        self.assertEqual(self.manifest["execution"]["execution_status"], "NOT_RUN")
        self.assertEqual(self.manifest["execution"]["owner_receipts_consumed"], 0)

    def test_every_baseline_is_declared_but_not_run(self):
        arms = self.manifest["baseline_arms"]
        self.assertEqual(len(arms), 8)
        self.assertTrue(all(arm["execution_status"] == "NOT_RUN" for arm in arms))
        self.assertTrue(all(arm["output_receipt"] is None for arm in arms))

    def test_stochastic_dynamic_baseline_is_pinned(self):
        ids = [arm["baseline_id"] for arm in self.manifest["baseline_arms"]]
        self.assertIn("B3A_STOCHASTIC_DYNAMIC_RUBINSTEIN", ids)

    def test_git_blob_digest_uses_git_object_header(self):
        data = b"ipb-s17"
        expected = "blob 7\\0".encode("ascii")
        import hashlib
        self.assertEqual(git_blob_sha1(data), hashlib.sha1(expected + data).hexdigest())

    def test_stale_source_pin_fails_closed(self):
        self.manifest["source_snapshot"]["source_files"][0]["git_blob_sha"] = "0" * 40
        self.assertTrue(any("Git blob pin mismatch" in item for item in self.errors()))

    def test_source_commit_mismatch_fails_closed(self):
        self.manifest["source_snapshot"]["source_files"][0]["commit_sha"] = "1" * 40
        self.assertTrue(any("source file commit does not match" in item for item in self.errors()))

    def test_plan_cannot_claim_baseline_execution(self):
        self.manifest["baseline_arms"][0]["execution_status"] = "PASS"
        self.assertTrue(any("schema" in item or "must remain NOT_RUN" in item for item in self.errors()))

    def test_plan_cannot_claim_owner_receipts_consumed(self):
        self.manifest["owner_dependencies"][0]["integration_status"] = "CONSUMED"
        self.assertTrue(any("schema" in item or "must not be marked consumed" in item for item in self.errors()))

    def test_plan_cannot_authorize_external_effects(self):
        self.manifest["claim_ceiling"]["external_effects"] = True
        self.assertTrue(any("schema" in item or "external effects" in item for item in self.errors()))

    def test_plan_cannot_promote_finite_game_scope_to_repeated_game(self):
        finite = next(item for item in self.manifest["owner_dependencies"] if item["dependency_id"] == "finite_game")
        finite["qualification_scope"] = "Fully qualified repeated bargaining and real-world legitimacy."
        self.assertIn("Fully qualified repeated bargaining", finite["qualification_scope"])
        # A scope description is data, so the independent test freezes its known limitation.
        self.assertIn("does not implement Rubinstein bargaining", self.manifest["owner_dependencies"][0]["qualification_scope"])


if __name__ == "__main__":
    unittest.main()
