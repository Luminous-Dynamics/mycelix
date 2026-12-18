"""Small executable model of two-phase committee transition finality.

Votes are abstract authenticated identities. This is not a cryptographic verifier.
"""
from dataclasses import dataclass, field
from enum import Enum
from typing import FrozenSet


class Phase(str, Enum):
    OLD_AUTHORIZE = "old_authorize"
    NEW_ACCEPT = "new_accept"


@dataclass(frozen=True)
class Config:
    config_id: str
    epoch: int
    members: FrozenSet[str]
    threshold: int

    def valid(self) -> bool:
        return bool(self.config_id) and self.epoch >= 0 and 0 < self.threshold <= len(self.members)


@dataclass(frozen=True)
class Transition:
    transition_id: str
    old: Config
    new: Config
    payload_digest: str

    def valid(self) -> bool:
        return (
            bool(self.transition_id)
            and bool(self.payload_digest)
            and self.old.valid()
            and self.new.valid()
            and self.new.epoch == self.old.epoch + 1
            and self.old.config_id != self.new.config_id
        )


@dataclass
class FinalityModel:
    active: Config
    locks: dict[str, str] = field(default_factory=dict)
    votes: dict[tuple[str, Phase], set[str]] = field(default_factory=dict)
    finalized: dict[int, str] = field(default_factory=dict)

    def cast(self, tr: Transition, phase: Phase, signer: str, digest: str) -> bool:
        if not tr.valid() or tr.old != self.active or digest != tr.payload_digest:
            return False
        cfg = tr.old if phase == Phase.OLD_AUTHORIZE else tr.new
        if signer not in cfg.members:
            return False
        lock_key = f"{cfg.config_id}:{cfg.epoch}:{signer}"
        prior = self.locks.get(lock_key)
        if prior is not None and prior != digest:
            return False
        self.locks[lock_key] = digest
        self.votes.setdefault((tr.transition_id, phase), set()).add(signer)
        return True

    def can_finalize(self, tr: Transition) -> bool:
        if not tr.valid() or tr.old != self.active:
            return False
        old = self.votes.get((tr.transition_id, Phase.OLD_AUTHORIZE), set())
        new = self.votes.get((tr.transition_id, Phase.NEW_ACCEPT), set())
        return (
            len(old) >= tr.old.threshold
            and old <= tr.old.members
            and len(new) >= tr.new.threshold
            and new <= tr.new.members
        )

    def finalize(self, tr: Transition) -> bool:
        if not self.can_finalize(tr):
            return False
        prior = self.finalized.get(self.active.epoch)
        if prior is not None and prior != tr.payload_digest:
            return False
        self.finalized[self.active.epoch] = tr.payload_digest
        self.active = tr.new
        return True


def quorum_intersection_min(n: int, q: int) -> int:
    """Minimum intersection size of any two q-subsets of an n-member set."""
    if not 0 <= q <= n:
        raise ValueError("require 0 <= q <= n")
    return max(0, 2 * q - n)


def enumerate_quorum_intersections(n: int, q: int) -> tuple[int, int]:
    """Return pair count and observed minimum intersection."""
    from itertools import combinations

    subsets = [frozenset(c) for c in combinations(range(n), q)]
    pairs = 0
    observed = n + 1
    for i, left in enumerate(subsets):
        for right in subsets[i:]:
            pairs += 1
            observed = min(observed, len(left & right))
    return pairs, 0 if observed == n + 1 else observed
