"""Bounded interleaving explorer for provider generation fencing.

This is an independent finite-state challenger, not TLA+/PlusCal and not an
unbounded proof. It explores all reachable states of a deliberately small
one-resource/two-handoff model, including message delay, lost acknowledgements,
read-only reconciliation, stale leader dispatch and exact idempotent retry.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Iterable


Capability = tuple[str, int, str, str]
Effect = tuple[str, str, int]


@dataclass(frozen=True)
class State:
    provider_generation: int = 1
    authority_ack_generation: int = 1
    pending_generation: int | None = None
    capabilities: frozenset[Capability] = frozenset({("old-cap", 1, "old-op", "old-fp")})
    effects: frozenset[Effect] = frozenset()


def successors(state: State) -> Iterable[tuple[str, State]]:
    """Return all enabled state-changing transitions from state."""
    if (
        state.pending_generation is None
        and state.provider_generation == state.authority_ack_generation
        and state.provider_generation < 3
    ):
        yield (
            "request_next_generation",
            State(
                provider_generation=state.provider_generation,
                authority_ack_generation=state.authority_ack_generation,
                pending_generation=state.provider_generation + 1,
                capabilities=state.capabilities,
                effects=state.effects,
            ),
        )

    if (
        state.pending_generation is not None
        and state.provider_generation < state.pending_generation
    ):
        yield (
            "provider_apply_generation",
            State(
                provider_generation=state.pending_generation,
                authority_ack_generation=state.authority_ack_generation,
                pending_generation=state.pending_generation,
                capabilities=state.capabilities,
                effects=state.effects,
            ),
        )

    if (
        state.pending_generation is not None
        and state.provider_generation >= state.pending_generation
    ):
        yield (
            "deliver_activation_ack",
            State(
                provider_generation=state.provider_generation,
                authority_ack_generation=state.provider_generation,
                pending_generation=None,
                capabilities=state.capabilities,
                effects=state.effects,
            ),
        )

    if state.provider_generation > state.authority_ack_generation:
        yield (
            "read_only_reconcile_provider_generation",
            State(
                provider_generation=state.provider_generation,
                authority_ack_generation=state.provider_generation,
                pending_generation=None,
                capabilities=state.capabilities,
                effects=state.effects,
            ),
        )

    if (
        state.pending_generation is None
        and state.provider_generation == state.authority_ack_generation
        and state.provider_generation > 1
    ):
        cap_id = f"cap-gen-{state.provider_generation}"
        if not any(cap[0] == cap_id for cap in state.capabilities):
            cap: Capability = (
                cap_id,
                state.provider_generation,
                f"op-gen-{state.provider_generation}",
                f"fp-gen-{state.provider_generation}",
            )
            yield (
                "issue_current_generation_capability",
                State(
                    provider_generation=state.provider_generation,
                    authority_ack_generation=state.authority_ack_generation,
                    pending_generation=state.pending_generation,
                    capabilities=state.capabilities | {cap},
                    effects=state.effects,
                ),
            )

    for cap_id, generation, operation_id, fingerprint in state.capabilities:
        effect = (operation_id, fingerprint, generation)
        already_effected = any(
            existing[0] == operation_id for existing in state.effects
        )
        if (
            generation == state.provider_generation
            and generation == state.authority_ack_generation
            and state.pending_generation is None
            and not already_effected
        ):
            yield (
                f"dispatch_{cap_id}",
                State(
                    provider_generation=state.provider_generation,
                    authority_ack_generation=state.authority_ack_generation,
                    pending_generation=state.pending_generation,
                    capabilities=state.capabilities,
                    effects=state.effects | {effect},
                ),
            )


def invariant_violations(state: State) -> list[str]:
    errors: list[str] = []
    if state.authority_ack_generation > state.provider_generation:
        errors.append("E_AUTHORITY_ACK_AHEAD_OF_PROVIDER")
    if state.pending_generation is not None:
        if state.pending_generation <= state.authority_ack_generation:
            errors.append("E_PENDING_GENERATION_NOT_NEWER_THAN_ACK")
    operation_ids = [effect[0] for effect in state.effects]
    if len(operation_ids) != len(set(operation_ids)):
        errors.append("E_DUPLICATE_OPERATION_EFFECT")
    if any(effect[2] > state.provider_generation for effect in state.effects):
        errors.append("E_EFFECT_FROM_FUTURE_GENERATION")
    return errors


def explore(max_states: int = 100_000) -> dict[str, object]:
    initial = State()
    seen = {initial}
    queue = deque([initial])
    transition_count = 0
    violations: list[dict[str, object]] = []
    max_depth: dict[State, int] = {initial: 0}

    while queue:
        state = queue.popleft()
        depth = max_depth[state]
        for label, nxt in successors(state):
            transition_count += 1
            errors = invariant_violations(nxt)
            if errors:
                violations.append({"transition": label, "errors": errors, "state": repr(nxt)})
            if nxt not in seen:
                if len(seen) >= max_states:
                    return {
                        "status": "STATE_LIMIT_REACHED",
                        "states": len(seen),
                        "transitions": transition_count,
                        "max_depth": max(max_depth.values()),
                        "violations": violations,
                    }
                seen.add(nxt)
                max_depth[nxt] = depth + 1
                queue.append(nxt)

    return {
        "status": "EXHAUSTED",
        "states": len(seen),
        "transitions": transition_count,
        "max_depth": max(max_depth.values()),
        "violations": violations,
    }


if __name__ == "__main__":
    import json

    result = explore()
    print(json.dumps(result, indent=2, sort_keys=True))
    if result["status"] != "EXHAUSTED" or result["violations"]:
        raise SystemExit(1)
