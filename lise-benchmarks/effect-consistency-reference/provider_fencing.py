"""Independent provider-enforced fencing oracle for LISE #6193.

This is a deterministic abstract reference model. It is intentionally separate
from the Rust ResourceOwnerV1 and fake-provider implementation. It does not
model cryptographic authentication, consensus, durable storage, or a real
provider. Its central contract is that a resource/provider must persist and
check the current generation at the effect boundary on every route.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any


@dataclass
class Model:
    generations: dict[tuple[str, str], int] = field(default_factory=dict)
    requested_generations: dict[tuple[str, str], int] = field(default_factory=dict)
    acknowledged_generations: dict[tuple[str, str], int] = field(default_factory=dict)
    capabilities: dict[str, dict[str, Any]] = field(default_factory=dict)
    idempotency: dict[tuple[str, str, str], str] = field(default_factory=dict)
    effects: list[tuple[str, str, str]] = field(default_factory=list)
    fencing_available: bool = True
    authority_available: bool = True
    idempotency_available: bool = True
    violations: list[str] = field(default_factory=list)

    def apply(self, event: dict[str, Any]) -> str:
        kind = event["kind"]
        if kind == "set_availability":
            for key in ("fencing_available", "authority_available", "idempotency_available"):
                if key in event:
                    setattr(self, key, bool(event[key]))
            return "AVAILABILITY_UPDATED"

        if kind == "activate_generation":
            owner = event["owner"]
            resource = event["resource"]
            generation = int(event["generation"])
            key = (owner, resource)
            current = self.generations.get(key, 0)
            if not self.authority_available:
                return "AUTHORITY_UNAVAILABLE"
            if not self.fencing_available:
                return "FENCING_UNAVAILABLE"
            if generation == current:
                return "ALREADY_ACTIVE"
            if generation < current:
                return "REJECTED_NON_MONOTONIC"
            self.generations[key] = generation
            self.requested_generations[key] = generation
            self.acknowledged_generations[key] = generation
            return "GENERATION_ACTIVATED"

        if kind == "request_generation_activation":
            key = (event["owner"], event["resource"])
            generation = int(event["generation"])
            if not self.authority_available:
                return "AUTHORITY_UNAVAILABLE"
            current = self.generations.get(key, 0)
            requested = self.requested_generations.get(key, current)
            acknowledged = self.acknowledged_generations.get(key, current)
            if generation == requested:
                if generation == current and acknowledged == current:
                    return "ALREADY_ACTIVE"
                return "ALREADY_REQUESTED"
            if requested != acknowledged or acknowledged != current:
                return "ACTIVATION_ACK_PENDING"
            if generation < max(current, requested):
                return "REJECTED_NON_MONOTONIC_REQUEST"
            self.requested_generations[key] = generation
            return "GENERATION_ACTIVATION_REQUESTED"

        if kind == "resource_activate_generation":
            key = (event["owner"], event["resource"])
            generation = int(event["generation"])
            if not self.fencing_available:
                return "FENCING_UNAVAILABLE"
            if self.requested_generations.get(key) != generation:
                return "ACTIVATION_NOT_REQUESTED"
            current = self.generations.get(key, 0)
            if generation < current:
                return "REJECTED_NON_MONOTONIC"
            if generation == current:
                return "RESOURCE_GENERATION_ALREADY_ACTIVE"
            # Provider/resource mutation; authority acknowledgement is separate.
            self.generations[key] = generation
            return "RESOURCE_GENERATION_ACTIVATED"

        if kind == "reconcile_generation_activation":
            key = (event["owner"], event["resource"])
            generation = int(event["generation"])
            if self.requested_generations.get(key) != generation:
                return "NO_MATCHING_ACTIVATION_REQUEST"
            if self.generations.get(key, 0) != generation:
                return "RESOURCE_GENERATION_NOT_CONFIRMED"
            self.acknowledged_generations[key] = generation
            return "GENERATION_ACTIVATION_ACKNOWLEDGED"

        if kind == "issue_capability":
            capability_id = event["capability_id"]
            owner = event["owner"]
            resource = event["resource"]
            generation = int(event["generation"])
            key = (owner, resource)
            if not self.authority_available:
                return "AUTHORITY_UNAVAILABLE"
            if not self.fencing_available:
                return "FENCING_UNAVAILABLE"
            resource_generation = self.generations.get(key, 0)
            if resource_generation != generation:
                if resource_generation < generation:
                    return "GENERATION_NOT_ACTIVATED"
                return "RESOURCE_GENERATION_ALREADY_ADVANCED"
            if self.acknowledged_generations.get(key, 0) != generation:
                return "ACTIVATION_NOT_ACKNOWLEDGED"
            capability = {
                "owner": owner,
                "resource": resource,
                "generation": generation,
                "operation_id": event["operation_id"],
                "fingerprint": event["fingerprint"],
            }
            existing = self.capabilities.get(capability_id)
            if existing is not None and existing != capability:
                self.violations.append("E_CAPABILITY_ID_REBOUND")
                return "CONFLICT"
            self.capabilities[capability_id] = capability
            return "ISSUED"

        if kind == "dispatch":
            capability_id = event["capability_id"]
            route = event.get("route", "provider")
            capability = self.capabilities.get(capability_id)
            if capability is None:
                return "NO_CAPABILITY"
            owner = capability["owner"]
            resource = capability["resource"]
            operation_id = capability["operation_id"]
            fingerprint = capability["fingerprint"]
            idem_key = (owner, resource, operation_id)

            # Resolve an exact prior effect before checking current generation:
            # this is a read-only idempotency result, not a new mutation.
            if not self.idempotency_available:
                return "IDEMPOTENCY_HISTORY_UNAVAILABLE"
            prior = self.idempotency.get(idem_key)
            if prior is not None:
                if prior == fingerprint:
                    return "ALREADY_APPLIED"
                return "IDEMPOTENCY_CONFLICT"

            if route == "direct_unfenced":
                # Deliberately vulnerable negative control: gateway-only
                # fencing is bypassable if a direct path can create the effect.
                self.effects.append((owner, resource, operation_id))
                self.idempotency[idem_key] = fingerprint
                self.violations.append("E_UNFENCED_DIRECT_ROUTE_EFFECT")
                return "APPLIED_UNFENCED"

            if not self.authority_available:
                return "AUTHORITY_UNAVAILABLE"
            if not self.fencing_available:
                return "FENCING_UNAVAILABLE"
            current = self.generations.get((owner, resource), 0)
            if capability["generation"] < current:
                return "FENCED_STALE_GENERATION"
            if capability["generation"] > current:
                return "GENERATION_NOT_ACTIVATED"

            if (owner, resource, operation_id) in self.effects:
                self.violations.append("E_DUPLICATE_EFFECT_AFTER_IDEMPOTENCY_ROLLBACK")
            self.effects.append((owner, resource, operation_id))
            self.idempotency[idem_key] = fingerprint
            return "APPLIED"

        if kind == "read_only_reconcile":
            return "READ_ONLY_RECONCILIATION_AVAILABLE"

        if kind == "restore_local_snapshot":
            # Provider-owned monotonic state is outside this local snapshot.
            return "LOCAL_SNAPSHOT_RESTORED_PROVIDER_STATE_UNCHANGED"

        if kind == "restore_provider_fence_snapshot":
            # Deliberately unsafe negative control: provider-owned monotonic state rolls back.
            key = (event["owner"], event["resource"])
            restored = int(event["restore_generation"])
            current = self.generations.get(key, 0)
            if restored < current:
                self.generations[key] = restored
                self.violations.append("E_PROVIDER_FENCE_REGISTER_ROLLBACK")
                return "PROVIDER_FENCE_REGISTER_ROLLED_BACK"
            return "NO_PROVIDER_FENCE_ROLLBACK"

        if kind == "restore_provider_idempotency_snapshot":
            # Deliberately unsafe negative control: a provider loses a record after effect.
            key = (event["owner"], event["resource"], event["operation_id"])
            if key in self.idempotency:
                del self.idempotency[key]
                self.violations.append("E_PROVIDER_IDEMPOTENCY_LEDGER_ROLLBACK")
                return "PROVIDER_IDEMPOTENCY_LEDGER_ROLLED_BACK"
            return "NO_IDEMPOTENCY_RECORD_TO_ROLL_BACK"

        raise ValueError(f"unsupported event kind: {kind}")


def check_history(history: dict[str, Any]) -> dict[str, Any]:
    model = Model(**history.get("initial", {}))
    results = [model.apply(event) for event in history["events"]]
    return {
        "results": results,
        "violations": sorted(model.violations),
        "effect_count": len(model.effects),
        "effects": [list(effect) for effect in model.effects],
    }
