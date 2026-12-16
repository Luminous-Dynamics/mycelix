from __future__ import annotations

import hashlib
import itertools
import unittest
from fractions import Fraction

from participatory_allocation import (
    AllocationInputError,
    Proposal,
    allocation_metrics,
    public_allocation_receipt,
    greedy_approval_baseline,
    greedy_cost_satisfaction_baseline,
    method_of_equal_shares,
    parse_pabulib,
    verify_private_result_integrity,
    verify_public_receipt_integrity,
)

SEED = "public-lottery-seed-committed-before-close"
COMMIT = hashlib.sha256(SEED.encode()).hexdigest()


def proposal(proposal_id, cost, approvers, eligible=True, eligibility_reference="test-screening-v1", exclusion_reason=None):
    return Proposal(proposal_id, cost, frozenset(approvers), eligible, eligibility_reference if eligible else None, exclusion_reason)


class TestEqualShares(unittest.TestCase):
    def run_mes(self, budget, voters, proposals, seed=SEED):
        return method_of_equal_shares(
            budget, voters, proposals,
            tie_break_seed=seed,
            seed_commitment=hashlib.sha256(seed.encode()).hexdigest(),
            seed_source_reference="test-beacon-record-001",
        )

    def test_published_equalshares_example_order(self):
        voters = tuple(f"v{i}" for i in range(11))
        proposals = (
            proposal("bike", 700, frozenset(voters[:7])),
            proposal("gym", 400, frozenset(voters[:6])),
            proposal("park", 250, frozenset({"v1", "v3", "v4", "v6", "v9"})),
            proposal("playground", 200, frozenset(voters[7:11])),
            proposal("library", 100, frozenset({"v7", "v8", "v9"})),
        )
        out = self.run_mes(1100, voters, proposals)
        self.assertEqual(out["selected_proposals"], ["bike", "playground", "library"])
        self.assertEqual(out["total_spent"], 1000)
        self.assertEqual(out["unspent_budget"], 100)
        self.assertEqual(out["rounds"][0]["effective_vote_count"], "7/1")
        self.assertEqual(out["rounds"][1]["effective_vote_count"], "4/1")
        self.assertEqual(out["rounds"][2]["effective_vote_count"], "3/1")

    def test_highest_effective_votes_not_lowest_price(self):
        voters = ("a", "b", "c", "d")
        proposals = (
            proposal("three-supporters", 40, frozenset({"a", "b", "c"})),
            proposal("two-supporters", 20, frozenset({"a", "b"})),
        )
        out = self.run_mes(100, voters, proposals)
        # Equalized prices are 40/3 and 10 respectively, but MES chooses
        # the highest effective vote count (3 rather than 2).
        self.assertEqual(out["selected_proposals"][0], "three-supporters")
        self.assertEqual(out["rounds"][0]["effective_vote_count"], "3/1")

    def test_budget_conservation_and_individual_caps(self):
        voters = ("a", "b", "c", "d")
        proposals = (
            proposal("p1", 35, frozenset({"a", "b", "c"})),
            proposal("p2", 20, frozenset({"b", "c", "d"})),
            proposal("p3", 15, frozenset({"a", "d"})),
        )
        out = self.run_mes(100, voters, proposals)
        total_by_voter = {v: Fraction(0) for v in voters}
        for rnd in out["rounds"]:
            charges = {v: Fraction(x) for v, x in rnd["contributions_private"].items()}
            self.assertEqual(sum(charges.values(), Fraction(0)), rnd["cost"])
            for voter, amount in charges.items():
                total_by_voter[voter] += amount
        self.assertLessEqual(out["total_spent"], 100)
        for spent in total_by_voter.values():
            self.assertLessEqual(spent, Fraction(25))

    def test_ineligible_proposal_never_selected(self):
        voters = ("a", "b")
        proposals = (
            proposal("good", 10, frozenset({"a"})),
            proposal("blocked", 1, frozenset({"a", "b"}), False, exclusion_reason="failed independent gate"),
        )
        out = self.run_mes(20, voters, proposals)
        self.assertNotIn("blocked", out["selected_proposals"])
        self.assertEqual(out["excluded_proposals"][0]["proposal_id"], "blocked")

    def test_unaffordable_projects_remain_unselected(self):
        voters = ("a", "b", "c")
        proposals = (proposal("too-expensive", 101, frozenset({"a"})),)
        out = self.run_mes(100, voters, proposals)
        self.assertEqual(out["selected_proposals"], [])
        self.assertEqual(out["unselected_eligible_proposals"], ["too-expensive"])

    def test_only_approvers_contribute(self):
        voters = ("a", "b", "c")
        proposals = (proposal("p", 10, frozenset({"a", "c"})),)
        out = self.run_mes(30, voters, proposals)
        charges = out["rounds"][0]["contributions_private"]
        self.assertEqual(set(charges), {"a", "c"})

    def test_deterministic_tie_lot(self):
        voters = ("a", "b")
        proposals = (
            proposal("x", 10, frozenset({"a"})),
            proposal("y", 10, frozenset({"b"})),
        )
        first = self.run_mes(20, voters, proposals, "seed-A")
        second = self.run_mes(20, voters, proposals, "seed-A")
        third = self.run_mes(20, voters, proposals, "seed-B")
        self.assertEqual(first["selected_proposals"], second["selected_proposals"])
        self.assertNotEqual(first["tie_break_seed_commitment"], third["tie_break_seed_commitment"])
        self.assertIn(first["selected_proposals"][0], {"x", "y"})

    def test_order_invariance_for_input_sequences(self):
        voters = ("a", "b", "c", "d")
        proposals = [
            proposal("p1", 20, frozenset({"a", "b"})),
            proposal("p2", 20, frozenset({"c", "d"})),
            proposal("p3", 10, frozenset({"a", "c"})),
        ]
        expected = self.run_mes(100, voters, proposals)["selected_proposals"]
        for perm in itertools.permutations(proposals):
            self.assertEqual(self.run_mes(100, tuple(reversed(voters)), perm)["selected_proposals"], expected)

    def test_seed_commitment_mismatch_rejected(self):
        with self.assertRaises(AllocationInputError):
            method_of_equal_shares(10, ("a",), (proposal("p", 1, frozenset({"a"})),), tie_break_seed=SEED, seed_commitment="0" * 64)

    def test_seed_source_required(self):
        with self.assertRaises(AllocationInputError):
            method_of_equal_shares(10, ("a",), (proposal("p", 1, frozenset({"a"})),), tie_break_seed=SEED)

    def test_invalid_budget_bool_rejected(self):
        with self.assertRaises(AllocationInputError):
            self.run_mes(True, ("a",), (proposal("p", 1, frozenset({"a"})),))

    def test_invalid_cost_bool_rejected(self):
        with self.assertRaises(AllocationInputError):
            self.run_mes(10, ("a",), (proposal("p", True, frozenset({"a"})),))

    def test_duplicate_ids_rejected(self):
        with self.assertRaises(AllocationInputError):
            self.run_mes(10, ("a", "a"), (proposal("p", 1, frozenset({"a"})),))
        with self.assertRaises(AllocationInputError):
            self.run_mes(10, ("a",), (proposal("p", 1, frozenset({"a"})), proposal("p", 2, frozenset({"a"}))))

    def test_unknown_approver_rejected(self):
        with self.assertRaises(AllocationInputError):
            self.run_mes(10, ("a",), (proposal("p", 1, frozenset({"b"})),))

    def test_empty_approver_set_cannot_win(self):
        out = self.run_mes(10, ("a",), (proposal("p", 1, frozenset()),))
        self.assertEqual(out["selected_proposals"], [])

    def test_eligible_proposal_cannot_carry_exclusion_reason(self):
        with self.assertRaises(AllocationInputError):
            self.run_mes(10, ("a",), (proposal("p", 1, frozenset({"a"}), True, exclusion_reason="no"),))

    def test_ineligible_requires_reason(self):
        with self.assertRaises(AllocationInputError):
            self.run_mes(10, ("a",), (proposal("p", 1, frozenset({"a"}), False),))

    def test_eligible_proposal_requires_external_screening_reference(self):
        with self.assertRaises(AllocationInputError):
            self.run_mes(10, ("a",), (Proposal("p", 1, frozenset({"a"}), True, None, None),))

    def test_result_digest_stable(self):
        voters = ("a", "b")
        proposals = (proposal("p", 10, frozenset({"a", "b"})),)
        self.assertEqual(self.run_mes(20, voters, proposals)["result_digest"], self.run_mes(20, voters, proposals)["result_digest"])

    def test_virtual_budgets_do_not_create_real_cash_claim(self):
        out = self.run_mes(20, ("a", "b"), (proposal("p", 10, frozenset({"a", "b"})),))
        self.assertIn("not payment authorization", out["authority_boundary"])


class TestBaselinesAndMetrics(unittest.TestCase):
    def test_greedy_baseline_runs(self):
        voters = ("a", "b", "c")
        proposals = (
            proposal("popular", 90, frozenset({"a", "b", "c"})),
            proposal("two", 40, frozenset({"a", "b"})),
            proposal("one", 40, frozenset({"c"})),
        )
        out = greedy_approval_baseline(100, voters, proposals, tie_break_seed=SEED)
        self.assertLessEqual(out["total_spent"], 100)
        self.assertEqual(out["selected_proposals"], ["popular"])

    def test_cost_satisfaction_greedy_uses_approvals_per_cost(self):
        voters = tuple(f"v{i}" for i in range(10))
        proposals = (
            proposal("popular-large", 100, frozenset(voters)),
            proposal("efficient-small", 40, frozenset({"v0", "v1", "v2", "v3", "v4"})),
        )
        out = greedy_cost_satisfaction_baseline(100, voters, proposals, tie_break_seed=SEED)
        self.assertEqual(out["selected_proposals"][0], "efficient-small")

    def test_public_example_pb_file_matches_published_mes_winners(self):
        from pathlib import Path
        sample = Path(__file__).resolve().parents[1] / "examples" / "minimal-pabulib.pb"
        instance = parse_pabulib(sample.read_text(encoding="utf-8"))
        out = method_of_equal_shares(
            instance.budget, instance.voters, instance.proposals,
            tie_break_seed=SEED, seed_commitment=COMMIT, seed_source_reference="test-reference",
        )
        self.assertEqual(out["selected_proposals"], ["bike", "playground", "library"])

    def test_metrics_are_descriptive(self):
        voters = ("a", "b")
        out = method_of_equal_shares(20, voters, (proposal("p", 10, frozenset(voters)),), tie_break_seed=SEED, seed_commitment=COMMIT, seed_source_reference="ref")
        metrics = allocation_metrics(out)
        self.assertEqual(metrics["represented_voter_share"], "1/1")
        self.assertNotIn("fairness_score", metrics)

    def test_private_result_digest_detects_tampering(self):
        voters = ("a", "b")
        out = method_of_equal_shares(20, voters, (proposal("p", 10, voters),), tie_break_seed=SEED, seed_commitment=COMMIT, seed_source_reference="ref")
        self.assertTrue(verify_private_result_integrity(out)["valid"])
        tampered = dict(out); tampered["budget"] = 19
        self.assertFalse(verify_private_result_integrity(tampered)["valid"])

    def test_public_receipt_digest_detects_tampering(self):
        voters = ("a", "b")
        out = method_of_equal_shares(20, voters, (proposal("p", 10, voters),), tie_break_seed=SEED, seed_commitment=COMMIT, seed_source_reference="ref")
        public = public_allocation_receipt(out)
        self.assertTrue(verify_public_receipt_integrity(public)["valid"])
        public["total_spent"] = 9
        self.assertFalse(verify_public_receipt_integrity(public)["valid"])

    def test_public_receipt_creation_rejects_tampered_private_result(self):
        voters = ("a", "b")
        out = method_of_equal_shares(20, voters, (proposal("p", 10, voters),), tie_break_seed=SEED, seed_commitment=COMMIT, seed_source_reference="ref")
        out["total_spent"] = 11
        with self.assertRaises(AllocationInputError):
            public_allocation_receipt(out)

    def test_public_receipt_redacts_voter_identifiers_and_private_charges(self):
        voters = ("sensitive-voter-a", "sensitive-voter-b")
        out = method_of_equal_shares(20, voters, (proposal("p", 10, voters),), tie_break_seed=SEED, seed_commitment=COMMIT, seed_source_reference="ref")
        public = public_allocation_receipt(out)
        rendered = __import__("json").dumps(public, sort_keys=True)
        self.assertNotIn("sensitive-voter-a", rendered)
        self.assertNotIn("sensitive-voter-b", rendered)
        self.assertNotIn("contributions_private", rendered)
        self.assertIn("public_export_digest", public)
        self.assertNotIn("source_private_result_digest", public)
        self.assertNotIn("input_digest", public)
        self.assertNotIn("result_digest", public)
        self.assertNotIn("represented_voters_count", public)
        self.assertNotIn("approval_count_total", public)
        self.assertNotIn("effective_vote_count", __import__("json").dumps(public))


class TestPabulibCorpusRunner(unittest.TestCase):
    def test_runner_aggregates_without_voter_identifiers_or_ballot_patterns(self):
        import json
        import tempfile
        from pathlib import Path
        from benchmarks.run_pabulib_corpus import run_file
        sample = Path(__file__).resolve().parents[1] / "examples" / "minimal-pabulib.pb"
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "fixture.pb"
            target.write_bytes(sample.read_bytes())
            result = run_file(target)
        rendered = json.dumps(result, sort_keys=True)
        for voter_id in (f"v{i}" for i in range(1, 12)):
            self.assertNotIn(f'"{voter_id}"', rendered)
        self.assertIn("hfi_mes_uncompleted", result)
        self.assertIn("greedy_cost_satisfaction", result)
        self.assertEqual(result["dataset"]["voter_count"], 11)


class TestPabulibParser(unittest.TestCase):
    SAMPLE = """META
key;value
description;Example election
num_projects;3
num_votes;4
budget;100000
vote_type;approval
PROJECTS
project_id;name;cost
1;Project 1;5000
2;Project 2;10000
3;Project 3;85000
VOTES
voter_id;vote
1;1,2
2;1
3;3
4;1,2,3
"""

    def test_parse_documented_pabulib_shape(self):
        instance = parse_pabulib(self.SAMPLE)
        self.assertEqual(instance.budget, 100000)
        self.assertEqual(len(instance.voters), 4)
        self.assertEqual(len(instance.proposals), 3)
        out = method_of_equal_shares(instance.budget, instance.voters, instance.proposals, tie_break_seed=SEED, seed_commitment=COMMIT, seed_source_reference="test")
        self.assertLessEqual(out["total_spent"], 100000)

    def test_missing_section_rejected(self):
        with self.assertRaises(AllocationInputError):
            parse_pabulib("META\nkey;value\nbudget;100\nPROJECTS\nproject_id;cost\np;1\n")

    def test_unsupported_vote_type_rejected(self):
        text = self.SAMPLE.replace("vote_type;approval", "vote_type;knapsack")
        with self.assertRaises(AllocationInputError):
            parse_pabulib(text)

    def test_unknown_project_in_ballot_rejected(self):
        text = self.SAMPLE.replace("1;1,2", "1;1,999")
        with self.assertRaises(AllocationInputError):
            parse_pabulib(text)

    def test_metadata_count_mismatch_rejected(self):
        text = self.SAMPLE.replace("num_votes;4", "num_votes;5")
        with self.assertRaises(AllocationInputError):
            parse_pabulib(text)

    def test_pabulib_optional_voter_metadata_is_not_loaded(self):
        text = """META
key;value
description;Example
num_projects;1
num_votes;2
budget;10
vote_type;approval
PROJECTS
project_id;name;cost
p1;Project one;10
VOTES
voter_id;age;sex;vote
a;34;f;p1
b;51;m;p1
"""
        instance = parse_pabulib(text)
        self.assertEqual(instance.voter_metadata_columns_ignored, ("age", "sex"))
        self.assertEqual(len(instance.voters), 2)
        self.assertEqual(instance.proposals[0].approvers, frozenset({"a", "b"}))

    def test_weighted_ballots_rejected_not_silently_ignored(self):
        text = self.SAMPLE.replace("voter_id;vote", "voter_id;weight;vote").replace("1;1,2", "1;3;1,2").replace("2;1", "2;1;1").replace("3;3", "3;1;3").replace("4;1,2,3", "4;1;1,2,3")
        with self.assertRaises(AllocationInputError):
            parse_pabulib(text)

    def test_selected_flags_are_preserved_without_truthy_coercion(self):
        text = self.SAMPLE.replace("project_id;name;cost", "project_id;name;cost;selected")
        text = text.replace("1;Project 1;5000", "1;Project 1;5000;1")
        text = text.replace("2;Project 2;10000", "2;Project 2;10000;2")
        text = text.replace("3;Project 3;85000", "3;Project 3;85000;0")
        instance = parse_pabulib(text)
        self.assertEqual(instance.official_selection, {"1": "1", "2": "2", "3": "0"})

    def test_multi_envelope_budget_caps_rejected(self):
        text = self.SAMPLE.replace("budget;100000", "budget;100000\nbudget_per_neighborhood;60000,40000")
        with self.assertRaises(AllocationInputError):
            parse_pabulib(text)

    def test_group_budget_and_envelope_limits_are_rejected(self):
        for key in ("group_budget_caps", "envelope_limits", "budget_by_category", "max_budget_per_region"):
            text = self.SAMPLE.replace("budget;100000", f"budget;100000\n{key};g1:60000,g2:40000")
            with self.subTest(key=key):
                with self.assertRaises(AllocationInputError):
                    parse_pabulib(text)

    def test_declared_ballot_max_length_enforced(self):
        text = self.SAMPLE.replace("vote_type;approval", "vote_type;approval\nmax_length;1")
        with self.assertRaises(AllocationInputError):
            parse_pabulib(text)

    def test_invalid_declared_vote_count_is_controlled_error(self):
        text = self.SAMPLE.replace("num_votes;4", "num_votes;four")
        with self.assertRaises(AllocationInputError):
            parse_pabulib(text)

    def test_duplicate_voter_rejected(self):
        text = self.SAMPLE.replace("4;1,2,3", "1;1,2,3")
        with self.assertRaises(AllocationInputError):
            parse_pabulib(text)

    def test_malformed_quoted_csv_is_rejected_with_controlled_error(self):
        malformed = self.SAMPLE.replace("1;Project 1;5000", '1;"Project 1;5000')
        with self.assertRaises(AllocationInputError):
            parse_pabulib(malformed)


class TestBenchmarkProvenance(unittest.TestCase):
    def test_algorithm_profile_is_versioned_and_digest_bound(self):
        import json
        from pathlib import Path
        from participatory_allocation import ALGORITHM_ID, ALGORITHM_PROFILE_SHA256
        profile_path = Path(__file__).resolve().parents[1] / "benchmarks" / "algorithm-profiles" / "hfi-mes-approval-cost-sat-uncompleted-v0.2.json"
        payload = profile_path.read_bytes()
        profile = json.loads(payload)
        self.assertEqual(profile["algorithm_id"], ALGORITHM_ID)
        self.assertEqual(hashlib.sha256(payload).hexdigest(), ALGORITHM_PROFILE_SHA256)
        self.assertEqual(profile["completion_method"], "none_uncompleted_mes")
        self.assertIn("Cost_Sat", profile["satisfaction_measure"])
        self.assertIn("pabulib_checker", profile["reference_tie_compatibility"])
        self.assertIn("pabutools", profile["reference_tie_compatibility"])

    def test_run_file_records_verified_source_provenance_without_ballot_data(self):
        import hashlib
        import json
        from pathlib import Path
        from benchmarks.run_pabulib_corpus import run_file
        sample = Path(__file__).resolve().parents[1] / "examples" / "minimal-pabulib.pb"
        raw = sample.read_bytes()
        blob = hashlib.sha1(b"blob " + str(len(raw)).encode() + b"\0" + raw).hexdigest()
        entry = {
            "source_repository": "mycelix/test-fixtures",
            "source_path": sample.name,
            "canonical_source_url": "https://example.org/fixtures/minimal-pabulib.pb",
            "source_commit": "d" * 40,
            "git_blob_sha1": blob,
            "source_sha256": hashlib.sha256(raw).hexdigest(),
            "retrieved_at": "2026-12-16T12:00:00Z",
            "terms_review_status": "approved",
            "terms_review_reference": "https://example.org/review/terms",
            "privacy_review_status": "approved",
            "privacy_review_reference": "https://example.org/review/privacy",
            "dataset_class": "synthetic",
        }
        result = run_file(
            sample,
            relative_path=sample.name,
            source_entry=entry,
            source_manifest_supplied=True,
            require_source_review=True,
        )
        rendered = json.dumps(result, sort_keys=True)
        self.assertEqual(result["dataset"]["source_provenance"]["status"], "validated")
        self.assertNotIn('"v1"', rendered)
        self.assertNotIn("contributions_private", rendered)

    def test_source_manifest_binds_sha256_and_git_blob_sha(self):
        from benchmarks.run_pabulib_corpus import validate_source_entry
        import hashlib
        raw = b"META\nkey;value\nbudget;1\n"
        blob = hashlib.sha1(b"blob " + str(len(raw)).encode() + b"\0" + raw).hexdigest()
        entry = {
            "source_repository": "pabulib/pabulib_files",
            "source_path": "pb_files/example.pb",
            "canonical_source_url": "https://github.com/pabulib/pabulib_files/blob/" + ("a" * 40) + "/pb_files/example.pb",
            "source_commit": "a" * 40,
            "git_blob_sha1": blob,
            "source_sha256": hashlib.sha256(raw).hexdigest(),
            "retrieved_at": "2026-12-16T12:00:00Z",
            "terms_review_status": "approved",
            "terms_review_reference": "https://example.org/review/terms",
            "privacy_review_status": "approved",
            "privacy_review_reference": "https://example.org/review/privacy",
            "dataset_class": "institutional",
        }
        verified = validate_source_entry(entry, raw_bytes=raw, relative_path="example.pb", require_review=True)
        self.assertEqual(verified["status"], "validated")
        self.assertEqual(verified["source_sha256"], entry["source_sha256"])

    def test_source_manifest_rejects_raw_byte_mismatch(self):
        from benchmarks.run_pabulib_corpus import validate_source_entry
        import hashlib
        raw = b"original"
        blob = hashlib.sha1(b"blob " + str(len(raw)).encode() + b"\0" + raw).hexdigest()
        entry = {
            "source_repository": "pabulib/pabulib_files",
            "source_path": "pb_files/example.pb",
            "canonical_source_url": "https://github.com/pabulib/pabulib_files/blob/" + ("b" * 40) + "/pb_files/example.pb",
            "source_commit": "b" * 40,
            "git_blob_sha1": blob,
            "source_sha256": hashlib.sha256(raw).hexdigest(),
            "retrieved_at": "2026-12-16T12:00:00Z",
            "terms_review_status": "approved",
            "terms_review_reference": "terms",
            "privacy_review_status": "approved",
            "privacy_review_reference": "privacy",
            "dataset_class": "institutional",
        }
        with self.assertRaises(AllocationInputError):
            validate_source_entry(entry, raw_bytes=b"tampered", relative_path="example.pb")

    def test_pending_source_reviews_cannot_satisfy_required_review(self):
        from benchmarks.run_pabulib_corpus import validate_source_entry
        import hashlib
        raw = b"pending"
        blob = hashlib.sha1(b"blob " + str(len(raw)).encode() + b"\0" + raw).hexdigest()
        entry = {
            "source_repository": "pabulib/pabulib_files",
            "source_path": "pb_files/example.pb",
            "canonical_source_url": "https://github.com/pabulib/pabulib_files/blob/" + ("c" * 40) + "/pb_files/example.pb",
            "source_commit": "c" * 40,
            "git_blob_sha1": blob,
            "source_sha256": hashlib.sha256(raw).hexdigest(),
            "retrieved_at": "2026-12-16T12:00:00+00:00",
            "terms_review_status": "pending",
            "terms_review_reference": "terms-pending",
            "privacy_review_status": "approved",
            "privacy_review_reference": "privacy-approved",
            "dataset_class": "institutional",
        }
        with self.assertRaises(AllocationInputError):
            validate_source_entry(entry, raw_bytes=raw, relative_path="example.pb", require_review=True)


if __name__ == "__main__":
    unittest.main()
