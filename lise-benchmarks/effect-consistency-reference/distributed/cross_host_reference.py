"""Finite schedule reference for cross-host LISE histories H80-H92.

Not a Raft/Paxos implementation. Assumes three replicas, quorum size two, and
a provider enforcing monotonic generations and durable idempotency.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from typing import Any

@dataclass
class Model:
    epoch: int = 1
    provider_generation: int = 1
    provider_high_water: int = 1
    acknowledged_generation: int = 1
    leader: str = "r1"
    quorum: set[str] = field(default_factory=lambda: {"r1","r2","r3"})
    replica_epochs: dict[str,int] = field(default_factory=lambda: {"r1":1,"r2":1,"r3":1})
    reservations: dict[str,dict[str,Any]] = field(default_factory=dict)
    capabilities: dict[str,dict[str,Any]] = field(default_factory=dict)
    local_wals: dict[str,list[dict[str,Any]]] = field(default_factory=lambda: {"r1":[],"r2":[],"r3":[]})
    provider_ledger: dict[str,str] = field(default_factory=dict)
    effects: list[dict[str,Any]] = field(default_factory=list)
    mutations_paused: bool = False
    readonly_available: bool = True
    activation_ack_pending: bool = False
    violations: list[str] = field(default_factory=list)

    def has_quorum(self, replica: str) -> bool:
        return len(self.quorum) >= 2 and replica in self.quorum

    def apply(self, e: dict[str,Any]) -> str:
        k=e["kind"]
        if k=="set_quorum":
            members=set(e["members"])
            if not members.issubset({"r1","r2","r3"}): raise ValueError("unknown replica")
            self.quorum=members
            return "QUORUM_CHANGED"
        if k=="elect_leader":
            r,g=e["replica"],int(e["generation"])
            if not self.has_quorum(r): return "NO_QUORUM"
            if g!=self.epoch+1: return "EPOCH_NOT_MONOTONIC"
            self.epoch,self.leader=g,r
            for m in self.quorum: self.replica_epochs[m]=g
            return "EPOCH_COMMITTED"
        if k=="activate_provider":
            r,g=e["replica"],int(e["generation"])
            if r!=self.leader or not self.has_quorum(r) or g!=self.epoch: return "ACTIVATION_NOT_AUTHORIZED"
            if g<self.provider_high_water:
                self.violations.append("E_PROVIDER_GENERATION_REGRESSION")
                return "PROVIDER_GENERATION_REGRESSION"
            self.provider_generation=g
            self.provider_high_water=max(self.provider_high_water,g)
            if e.get("ack_lost",False):
                self.activation_ack_pending=True
                return "PROVIDER_ACTIVE_ACK_LOST"
            self.acknowledged_generation=g
            self.activation_ack_pending=False
            return "PROVIDER_ACTIVE_ACKNOWLEDGED"
        if k=="reconcile_generation":
            if not self.readonly_available: return "READ_ONLY_UNAVAILABLE"
            if self.provider_generation!=self.epoch: return "GENERATION_RECONCILIATION_MISMATCH"
            self.acknowledged_generation=self.provider_generation
            self.activation_ack_pending=False
            return "GENERATION_ACK_RECONCILED"
        if k=="restore_replica_snapshot":
            r=e["replica"]
            if r not in self.replica_epochs: raise ValueError("unknown replica")
            self.replica_epochs[r]=int(e["generation"])
            return "REPLICA_SNAPSHOT_RESTORED"
        if k=="set_mutations_paused":
            self.mutations_paused=bool(e["paused"])
            return "MUTATIONS_PAUSED" if self.mutations_paused else "MUTATIONS_RESUMED"
        if k=="read_only_reconcile":
            return "READ_ONLY_AVAILABLE" if self.readonly_available else "READ_ONLY_UNAVAILABLE"
        if k=="reserve":
            r,cap,op=e["replica"],e["capability_id"],e["operation_id"]
            fp,g=e["fingerprint"],int(e["generation"])
            if self.mutations_paused: return "MUTATIONS_PAUSED"
            if not self.has_quorum(r): return "NO_QUORUM"
            if self.replica_epochs[r]!=self.epoch: return "STALE_REPLICA"
            if g!=self.epoch: return "STALE_AUTHORITY_GENERATION"
            if self.provider_generation!=self.epoch or self.acknowledged_generation!=self.epoch: return "ACTIVATION_ACK_PENDING"
            prior=self.reservations.get(op)
            if prior is not None: return "ALREADY_RESERVED" if prior["fingerprint"]==fp else "IDEMPOTENCY_CONFLICT"
            existing=self.capabilities.get(cap)
            if existing is not None:
                if existing["operation_id"]!=op or existing["fingerprint"]!=fp: return "CAPABILITY_ID_CONFLICT"
                return "ALREADY_RESERVED"
            rec={"capability_id":cap,"operation_id":op,"fingerprint":fp,"generation":g,"reservation_generation":self.epoch,"replica":r}
            self.reservations[op]=rec
            self.capabilities[cap]=rec
            return "RESERVED"
        if k=="dispatch":
            rec=self.capabilities.get(e["capability_id"])
            if rec is None: return "NO_RESERVATION"
            op,fp=rec["operation_id"],rec["fingerprint"]
            prior=self.provider_ledger.get(op)
            if prior is not None: return "ALREADY_APPLIED" if prior==fp else "IDEMPOTENCY_CONFLICT"
            if self.provider_generation<self.provider_high_water: return "PROVIDER_FENCE_UNAVAILABLE"
            if rec["generation"]!=self.provider_generation: return "FENCED_STALE_GENERATION"
            self.provider_ledger[op]=fp
            self.effects.append({"operation_id":op,"fingerprint":fp,"generation":rec["generation"],"provider_generation":self.provider_generation})
            return "APPLIED"
        if k=="unsafe_local_reserve":
            r=e["replica"]
            rec={"capability_id":e["capability_id"],"operation_id":e["operation_id"],"fingerprint":e["fingerprint"],"generation":int(e["generation"])}
            self.local_wals[r].append(rec)
            copies=[x for rows in self.local_wals.values() for x in rows if x["capability_id"]==rec["capability_id"]]
            if len(copies)>1: self.violations.append("E_SPLIT_BRAIN_LOCAL_RESERVATION")
            return "UNSAFE_LOCAL_RESERVED"
        if k=="unsafe_provider_rollback":
            g=int(e["generation"])
            if g<self.provider_generation:
                self.provider_generation=g
                self.violations.append("E_PROVIDER_FENCE_REGISTER_ROLLBACK")
                return "PROVIDER_REGISTER_ROLLED_BACK"
            return "NO_PROVIDER_ROLLBACK"
        raise ValueError(f"unsupported event kind: {k}")

def check_history(h: dict[str,Any]) -> dict[str,Any]:
    m=Model()
    results=[m.apply(e) for e in h["events"]]
    return {"history_id":h["id"],"results":results,"violations":sorted(set(m.violations)),
      "effect_count":len(m.effects),"reservation_count":len(m.reservations),"effects":m.effects}
