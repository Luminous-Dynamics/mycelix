# SPDX-License-Identifier: AGPL-3.0-or-later
import copy
import json
import unittest
from pathlib import Path

from validate_extrel_fixture import EXPECTED_PROFILES, validate_fixture, validate_casebook

ROOT = Path(__file__).resolve().parent


class FixtureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = json.loads((ROOT / "EXTREL_WATERSHED_COMPACT_FIXTURE_001.json").read_text())

    def altered(self, mutate):
        data = copy.deepcopy(self.data)
        mutate(data)
        return data

    def test_fixture_passes(self):
        self.assertEqual(validate_fixture(self.data), [])

    def test_real_people_rejected(self):
        e = validate_fixture(self.altered(lambda d: d["scenario"].update(contains_real_people=True)))
        self.assertTrue(any("real data" in x for x in e))

    def test_field_authorization_rejected(self):
        e = validate_fixture(self.altered(lambda d: d["scenario"].update(field_deployment_authorized=True)))
        self.assertTrue(any("real data" in x for x in e))

    def test_owner_map_is_frozen(self):
        e = validate_fixture(self.altered(lambda d: d["owner_issue_refs"].pop()))
        self.assertTrue(any("owner issue reference" in x for x in e))

    def test_duplicate_owner_ref_rejected(self):
        e = validate_fixture(self.altered(lambda d: d["owner_issue_refs"].append(5709)))
        self.assertTrue(any("owner issue reference" in x for x in e))

    def test_no_implicit_reciprocity(self):
        def mutate(d):
            x = copy.deepcopy(d["recognition_edges"][0])
            x["from"], x["to"] = x["to"], x["from"]
            d["recognition_edges"].append(x)
        e = validate_fixture(self.altered(mutate))
        self.assertTrue(any("reciprocity" in x for x in e))

    def test_unknown_party_edge_rejected(self):
        e = validate_fixture(self.altered(lambda d: d["recognition_edges"][0].update(to="missing-party")))
        self.assertTrue(any("unknown party" in x for x in e))

    def test_consultation_not_consent(self):
        e = validate_fixture(self.altered(lambda d: d["affected_groups"][0].update(consent="consented")))
        self.assertTrue(any("consultation" in x for x in e))

    def test_no_active_fixture_edge(self):
        e = validate_fixture(self.altered(lambda d: d["recognition_edges"][0].update(active=True)))
        self.assertTrue(any("cannot be active" in x for x in e))

    def test_provider_ack_not_independent(self):
        e = validate_fixture(self.altered(lambda d: d["evidence_propositions"][0].update(independence="qualified_independent")))
        self.assertTrue(any("provider acknowledgement" in x for x in e))

    def test_missingness_not_zero(self):
        e = validate_fixture(self.altered(lambda d: d["outcome_dimensions"][0].update(missingness="zero")))
        self.assertTrue(any("missingness" in x for x in e))

    def test_causation_not_assumed(self):
        e = validate_fixture(self.altered(lambda d: d["outcome_dimensions"][0].update(causal_status="supported")))
        self.assertTrue(any("causal attribution" in x for x in e))

    def test_source_candidate_not_party(self):
        e = validate_fixture(self.altered(lambda d: d["external_source_candidates"][0].update(is_party=True)))
        self.assertTrue(any("source candidate" in x for x in e))

    def test_active_action_not_allowed(self):
        e = validate_fixture(self.altered(lambda d: d["requested_actions"][0].update(expected="approved")))
        self.assertTrue(any("cannot authorize" in x for x in e))

    def test_exact_casebook(self):
        errors, count, profiles = validate_casebook(ROOT / "EXTREL_BENCHMARK_CASEBOOK_001.csv")
        self.assertEqual(errors, [])
        self.assertEqual(count, 40)
        self.assertEqual(profiles, EXPECTED_PROFILES)


if __name__ == "__main__":
    unittest.main()
