from __future__ import annotations

import unittest

from emit_environment_binding import (
    canonical_json,
    normalize_closure_metadata,
    sha256_reference,
    validate_tool_policy_version,
)


class ClosureMetadataTests(unittest.TestCase):
    def test_tool_policy_version_must_match_versioned_policy_document(self) -> None:
        profile = {"toolPolicyVersion": "praxis-linux-admin-tool-policy@1.0.0"}
        policy = {"policyId": "praxis-linux-admin-tool-policy", "version": "1.0.0"}
        validate_tool_policy_version(profile, policy)

    def test_tool_policy_version_drift_is_rejected(self) -> None:
        profile = {"toolPolicyVersion": "praxis-linux-admin-tool-policy@0.9.0"}
        policy = {"policyId": "praxis-linux-admin-tool-policy", "version": "1.0.0"}
        with self.assertRaises(ValueError):
            validate_tool_policy_version(profile, policy)

    def test_v1_map_ignores_store_dir_and_sorts_records(self) -> None:
        value = {
            "storeDir": "/nix/store",
            "/nix/store/b-package": {
                "narHash": "sha256-b",
                "references": ["/nix/store/z", "/nix/store/a", "/nix/store/a"],
            },
            "/nix/store/a-package": {
                "narHash": "sha256-a",
                "references": [],
            },
        }

        records = normalize_closure_metadata(value)

        self.assertEqual(
            [record["path"] for record in records],
            ["/nix/store/a-package", "/nix/store/b-package"],
        )
        self.assertEqual(
            records[1]["references"],
            ["/nix/store/a", "/nix/store/z"],
        )

    def test_list_response_is_normalized(self) -> None:
        records = normalize_closure_metadata(
            [
                {
                    "path": "/nix/store/a-package",
                    "narHash": "sha256-a",
                    "references": [],
                }
            ]
        )
        self.assertEqual(records[0]["narHash"], "sha256-a")

    def test_missing_nar_hash_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            normalize_closure_metadata(
                [{"path": "/nix/store/a-package", "references": []}]
            )

    def test_duplicate_store_paths_are_rejected(self) -> None:
        with self.assertRaises(ValueError):
            normalize_closure_metadata(
                [
                    {
                        "path": "/nix/store/a-package",
                        "narHash": "sha256-a",
                        "references": [],
                    },
                    {
                        "path": "/nix/store/a-package",
                        "narHash": "sha256-b",
                        "references": [],
                    },
                ]
            )

    def test_canonical_digest_is_stable_under_object_key_order(self) -> None:
        left = {"b": 2, "a": 1}
        right = {"a": 1, "b": 2}
        self.assertEqual(canonical_json(left), canonical_json(right))
        self.assertEqual(
            sha256_reference(canonical_json(left)),
            sha256_reference(canonical_json(right)),
        )


if __name__ == "__main__":
    unittest.main()
