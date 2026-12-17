# SPDX-License-Identifier: AGPL-3.0-or-later
import copy, json, unittest
from pathlib import Path
from trace_replay_reference import load_fixture, validate, topo, replay, graph

ROOT=Path(__file__).resolve().parent

class PartialOrderTraceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cls.base=load_fixture()
    def changed(self,fn):
        t=copy.deepcopy(self.base); fn(t); return t
    def test_fixture_valid(self): self.assertEqual(validate(self.base),[])
    def test_owner_streams_count(self): self.assertEqual(len(self.base["owner_streams"]),10)
    def test_events_count(self): self.assertEqual(len(self.base["events"]),18)
    def test_topological_order_covers_all_events(self): self.assertEqual(len(topo(self.base)),18)
    def test_topological_order_preserves_predecessors(self):
        order=topo(self.base); pos={e:i for i,e in enumerate(order)}
        by={e["id"]:e for e in self.base["events"]}
        for e in self.base["events"]:
            for p in e["predecessors"]: self.assertLess(pos[p],pos[e["id"]])
    def test_input_permutation_invariant(self):
        a=replay(self.base); t=self.changed(lambda x:x["events"].reverse()); self.assertEqual(a,replay(t))
    def test_wall_clock_not_used_for_causal_order(self):
        t=self.changed(lambda x:[e.update(recorded_at="2020-01-01T00:00:00Z") for e in x["events"]])
        self.assertEqual(topo(self.base),topo(t))
    def test_duplicate_event_id_rejected(self):
        def m(t): t["events"].append(copy.deepcopy(t["events"][0]))
        self.assertTrue(any("invalid_or_duplicate_event_id" in e for e in validate(self.changed(m))))
    def test_missing_predecessor_rejected(self):
        self.assertTrue(any("missing_predecessor" in e for e in validate(self.changed(lambda t:t["events"][-1].update(predecessors=["absent"])))))
    def test_cycle_rejected(self):
        def m(t): t["events"][0]["predecessors"]=["ev-n-002"]
        self.assertTrue(any("causal_cycle" in e for e in validate(self.changed(m))))
    def test_duplicate_owner_sequence_rejected(self):
        self.assertTrue(any("duplicate_owner_sequence" in e for e in validate(self.changed(lambda t:t["events"][-1].update(owner_seq=1)))))
    def test_owner_sequence_gap_rejected(self):
        self.assertTrue(any("owner_sequence_gap" in e for e in validate(self.changed(lambda t:t["events"][-1].update(owner_seq=3)))))
    def test_unknown_stream_rejected(self):
        self.assertTrue(any("unknown_owner_stream" in e for e in validate(self.changed(lambda t:t["events"][0].update(owner_stream="unknown")))))
    def test_nonclosed_frontier_rejected(self):
        def m(t): t["frontiers"]["bad"]={"operations:service":1}
        self.assertTrue(any("non_closed_frontier" in e for e in validate(self.changed(m))))
    def test_historical_frontier_excludes_late_revocation(self):
        r=replay(self.base,self.base["frontiers"]["as_known_before_late_revocation"])
        self.assertEqual(r["included_event_count"],17); self.assertEqual(r["mandate_currentness_state"],"no_revocation_in_view")
    def test_current_view_includes_late_revocation(self):
        r=replay(self.base); self.assertIn("late_recorded_revocation_effective_before_attempt",r["mandate_currentness_state"])
    def test_consultation_and_dissent_not_consent(self):
        self.assertIn("consent_not_established",replay(self.base)["participation_state"])
    def test_provider_report_not_independent(self):
        self.assertIn("known_shared_dependency_not_independent",replay(self.base)["independence_state"])
    def test_samples_ordered_by_sample_time_not_owner_sequence(self):
        r=replay(self.base); self.assertEqual(r["sample_newest_by_sample_time"],"fixture:sample:newer-001")
        self.assertEqual(r["sample_newest_by_owner_sequence"],"fixture:sample:delayed-older-001")
    def test_operation_effect_is_not_proven_by_provider_report(self): self.assertEqual(replay(self.base)["effect_state"],"provider_reported_only_or_unknown_effect")
    def test_outcome_not_causal(self): self.assertIn("causality_not_established",replay(self.base)["outcome_state"])
    def test_remedy_order_not_completion(self): self.assertEqual(replay(self.base)["remedy_state"],"order_recorded_completion_not_established")
    def test_consultation_promotion_invalid(self):
        t=self.changed(lambda x:next(e for e in x["events"] if e["kind"]=="consultation_recorded")["payload"].update(consent="yes"))
        self.assertTrue(any("consultation_promoted_to_consent" in e for e in validate(t)))
    def test_provider_independence_claim_invalid(self):
        t=self.changed(lambda x:next(e for e in x["events"] if e["kind"]=="provider_acknowledgement")["payload"].update(independence_claim="independent"))
        self.assertTrue(any("provider_ack_claims_independence" in e for e in validate(t)))
    def test_real_data_flag_invalid(self):
        self.assertTrue(any("scenario_flag_not_false" in e for e in validate(self.changed(lambda x:x["scenario"].update(contains_real_people=True)))))
    def test_unknown_object_invalid(self):
        self.assertTrue(any("unknown_object" in e for e in validate(self.changed(lambda x:x["events"][0]["objects"].append("ghost")))))
    def test_agreement_structural_approvals_present(self):
        self.assertEqual(replay(self.base)["agreement_state"],"activation_event_and_exact_terms_approvals_structurally_present")
    def test_claim_ceiling_is_synthetic(self): self.assertEqual(replay(self.base)["claim_ceiling"],"synthetic_partial_order_replay_not_authorization_or_truth")

if __name__=="__main__": unittest.main()
