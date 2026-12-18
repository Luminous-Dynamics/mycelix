import unittest

from transition_model import (
    Config, Transition, FinalityModel, Phase,
    quorum_intersection_min, enumerate_quorum_intersections,
)


class TransitionModelTests(unittest.TestCase):
    def setUp(self):
        self.old = Config("old", 7, frozenset({"a", "b", "c", "d"}), 3)
        self.new = Config("new", 8, frozenset({"w", "x", "y", "z"}), 3)
        self.tr = Transition("rotation-8", self.old, self.new, "sha256:abc")
        self.model = FinalityModel(self.old)

    def test_no_old_quorum_no_finalize(self):
        for signer in ("a", "b"):
            self.model.cast(self.tr, Phase.OLD_AUTHORIZE, signer, self.tr.payload_digest)
        for signer in ("w", "x", "y"):
            self.model.cast(self.tr, Phase.NEW_ACCEPT, signer, self.tr.payload_digest)
        self.assertFalse(self.model.finalize(self.tr))

    def test_no_new_quorum_no_finalize(self):
        for signer in ("a", "b", "c"):
            self.model.cast(self.tr, Phase.OLD_AUTHORIZE, signer, self.tr.payload_digest)
        for signer in ("w", "x"):
            self.model.cast(self.tr, Phase.NEW_ACCEPT, signer, self.tr.payload_digest)
        self.assertFalse(self.model.finalize(self.tr))

    def test_complete_disjoint_rotation_finalizes(self):
        for signer in ("a", "b", "c"):
            self.assertTrue(self.model.cast(self.tr, Phase.OLD_AUTHORIZE, signer, self.tr.payload_digest))
        for signer in ("w", "x", "y"):
            self.assertTrue(self.model.cast(self.tr, Phase.NEW_ACCEPT, signer, self.tr.payload_digest))
        self.assertTrue(self.model.finalize(self.tr))
        self.assertEqual(self.model.active, self.new)

    def test_wrong_membership_rejected(self):
        self.assertFalse(self.model.cast(self.tr, Phase.OLD_AUTHORIZE, "w", self.tr.payload_digest))
        self.assertFalse(self.model.cast(self.tr, Phase.NEW_ACCEPT, "a", self.tr.payload_digest))

    def test_digest_mismatch_rejected(self):
        self.assertFalse(self.model.cast(self.tr, Phase.OLD_AUTHORIZE, "a", "sha256:other"))

    def test_stale_epoch_rejected(self):
        stale = Transition("stale", Config("old", 6, self.old.members, 3), self.new, "sha256:abc")
        self.assertFalse(self.model.cast(stale, Phase.OLD_AUTHORIZE, "a", stale.payload_digest))

    def test_epoch_jump_rejected(self):
        bad = Transition("jump", self.old, Config("new", 9, self.new.members, 3), "sha256:abc")
        self.assertFalse(bad.valid())

    def test_witness_cannot_lock_conflicting_digest(self):
        self.assertTrue(self.model.cast(self.tr, Phase.OLD_AUTHORIZE, "a", self.tr.payload_digest))
        conflicting = Transition("other", self.old, self.new, "sha256:other")
        self.assertFalse(self.model.cast(conflicting, Phase.OLD_AUTHORIZE, "a", conflicting.payload_digest))

    def test_duplicate_vote_is_idempotent(self):
        for _ in range(10):
            self.model.cast(self.tr, Phase.OLD_AUTHORIZE, "a", self.tr.payload_digest)
        self.assertEqual(len(self.model.votes[(self.tr.transition_id, Phase.OLD_AUTHORIZE)]), 1)

    def test_exhaustive_small_quorum_intersections(self):
        for n in range(1, 8):
            for q in range(1, n + 1):
                _, observed = enumerate_quorum_intersections(n, q)
                self.assertEqual(observed, quorum_intersection_min(n, q))

    def test_bft_quorum_intersection_bound(self):
        for f in range(8):
            n, q = 3 * f + 1, 2 * f + 1
            self.assertEqual(quorum_intersection_min(n, q), f + 1)
            self.assertGreater(quorum_intersection_min(n, q), f)


if __name__ == "__main__":
    unittest.main()
