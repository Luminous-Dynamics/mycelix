--------------------------- MODULE ProviderFencing ---------------------------
EXTENDS Naturals, FiniteSets

(*
  LISE provider-enforced fencing abstraction.

  Scope: one resource, one serialized authority, two actors, two operation IDs,
  two operation fingerprints, generations 1..3, and at most one unresolved
  activation request. This is a finite protocol model, not a production system.
*)

NoRequest == 0
NoFingerprint == "none"

Generations == 1..3
Actors == {"agent-a", "agent-b"}
Operations == {"op-a", "op-b"}
Fingerprints == {"fp-a", "fp-b"}

CapabilitySet ==
  [ actor : Actors,
    generation : Generations,
    operation : Operations,
    fingerprint : Fingerprints,
    acknowledgedGeneration : Generations ]

VARIABLES
  acknowledgedGen,
  providerGen,
  providerHighWater,
  pendingGen,
  capabilities,
  idempotency,
  effectCount,
  effectGeneration,
  highWaterAtEffect,
  lastDisposition

vars ==
  << acknowledgedGen,
     providerGen,
     providerHighWater,
     pendingGen,
     capabilities,
     idempotency,
     effectCount,
     effectGeneration,
     highWaterAtEffect,
     lastDisposition >>

Init ==
  /\ acknowledgedGen = 1
  /\ providerGen = 1
  /\ providerHighWater = 1
  /\ pendingGen = NoRequest
  /\ capabilities = {}
  /\ idempotency = [op \in Operations |-> NoFingerprint]
  /\ effectCount = [op \in Operations |-> 0]
  /\ effectGeneration = [op \in Operations |-> NoRequest]
  /\ highWaterAtEffect = [op \in Operations |-> NoRequest]
  /\ lastDisposition = "INIT"

TypeOK ==
  /\ acknowledgedGen \in Generations
  /\ providerGen \in Generations
  /\ providerHighWater \in Generations
  /\ pendingGen \in ({NoRequest} \cup Generations)
  /\ capabilities \subseteq CapabilitySet
  /\ idempotency \in [Operations -> (Fingerprints \cup {NoFingerprint})]
  /\ effectCount \in [Operations -> 0..2]
  /\ effectGeneration \in [Operations -> ({NoRequest} \cup Generations)]
  /\ highWaterAtEffect \in [Operations -> ({NoRequest} \cup Generations)]
  /\ lastDisposition \in
       { "INIT",
         "REQUESTED",
         "ALREADY_REQUESTED",
         "ACTIVATION_ACK_PENDING",
         "PROVIDER_ACTIVE_ACK_PENDING",
         "ACKNOWLEDGED",
         "RECONCILED",
         "CAPABILITY_ISSUED",
         "APPLIED",
         "ALREADY_APPLIED",
         "IDEMPOTENCY_CONFLICT",
         "STALE_REJECTED",
         "FAULT_PROVIDER_ROLLBACK",
         "FAULT_IDEMPOTENCY_ROLLBACK",
         "DIRECT_ROUTE_APPLIED" }

RequestActivation(g) ==
  /\ pendingGen = NoRequest
  /\ g \in Generations
  /\ g = acknowledgedGen + 1
  /\ pendingGen' = g
  /\ lastDisposition' = "REQUESTED"
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater,
          capabilities, idempotency, effectCount, effectGeneration,
          highWaterAtEffect >>

RetryActivationRequest ==
  /\ pendingGen # NoRequest
  /\ lastDisposition' = "ALREADY_REQUESTED"
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, idempotency, effectCount, effectGeneration,
          highWaterAtEffect >>

TrySupersedingActivation(g) ==
  /\ pendingGen # NoRequest
  /\ g \in Generations
  /\ g # pendingGen
  /\ lastDisposition' = "ACTIVATION_ACK_PENDING"
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, idempotency, effectCount, effectGeneration,
          highWaterAtEffect >>

ApplyProviderActivation ==
  /\ pendingGen # NoRequest
  /\ providerGen < pendingGen
  /\ providerGen' = pendingGen
  /\ providerHighWater' =
       IF pendingGen > providerHighWater
       THEN pendingGen
       ELSE providerHighWater
  /\ lastDisposition' = "PROVIDER_ACTIVE_ACK_PENDING"
  /\ UNCHANGED
       << acknowledgedGen, pendingGen, capabilities, idempotency,
          effectCount, effectGeneration, highWaterAtEffect >>

DeliverActivationAck ==
  /\ pendingGen # NoRequest
  /\ providerGen = pendingGen
  /\ acknowledgedGen' = providerGen
  /\ pendingGen' = NoRequest
  /\ lastDisposition' = "ACKNOWLEDGED"
  /\ UNCHANGED
       << providerGen, providerHighWater, capabilities, idempotency,
          effectCount, effectGeneration, highWaterAtEffect >>

ReconcileProviderState ==
  /\ pendingGen # NoRequest
  /\ providerGen = pendingGen
  /\ acknowledgedGen' = providerGen
  /\ pendingGen' = NoRequest
  /\ lastDisposition' = "RECONCILED"
  /\ UNCHANGED
       << providerGen, providerHighWater, capabilities, idempotency,
          effectCount, effectGeneration, highWaterAtEffect >>

IssueCapability(actor, op, fp) ==
  LET cap ==
        [ actor |-> actor,
          generation |-> providerGen,
          operation |-> op,
          fingerprint |-> fp,
          acknowledgedGeneration |-> acknowledgedGen ]
  IN
    /\ pendingGen = NoRequest
    /\ providerGen = acknowledgedGen
    /\ actor \in Actors
    /\ op \in Operations
    /\ fp \in Fingerprints
    /\ cap \notin capabilities
    /\ capabilities' = capabilities \cup {cap}
    /\ lastDisposition' = "CAPABILITY_ISSUED"
    /\ UNCHANGED
         << acknowledgedGen, providerGen, providerHighWater, pendingGen,
            idempotency, effectCount, effectGeneration, highWaterAtEffect >>

DispatchNew(cap) ==
  /\ cap \in capabilities
  /\ cap.generation = providerGen
  /\ idempotency[cap.operation] = NoFingerprint
  /\ effectCount[cap.operation] < 2
  /\ idempotency' =
       [idempotency EXCEPT ![cap.operation] = cap.fingerprint]
  /\ effectCount' =
       [effectCount EXCEPT ![cap.operation] = @ + 1]
  /\ effectGeneration' =
       [effectGeneration EXCEPT ![cap.operation] = cap.generation]
  /\ highWaterAtEffect' =
       [highWaterAtEffect EXCEPT ![cap.operation] = providerHighWater]
  /\ lastDisposition' = "APPLIED"
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities >>

DispatchExactRetry(cap) ==
  (\* A returned prior outcome is read-only; it cannot create a new effect. *)
  /\ cap \in capabilities
  /\ idempotency[cap.operation] = cap.fingerprint
  /\ lastDisposition' = "ALREADY_APPLIED"
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, idempotency, effectCount, effectGeneration,
          highWaterAtEffect >>

RejectChangedFingerprint(cap) ==
  /\ cap \in capabilities
  /\ idempotency[cap.operation] # NoFingerprint
  /\ idempotency[cap.operation] # cap.fingerprint
  /\ lastDisposition' = "IDEMPOTENCY_CONFLICT"
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, idempotency, effectCount, effectGeneration,
          highWaterAtEffect >>

RejectStaleCapability(cap) ==
  /\ cap \in capabilities
  /\ cap.generation # providerGen
  /\ idempotency[cap.operation] = NoFingerprint
  /\ lastDisposition' = "STALE_REJECTED"
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, idempotency, effectCount, effectGeneration,
          highWaterAtEffect >>

(*
  Fault transitions are excluded from Next. Separate TLC configurations add
  them deliberately and expect a counterexample.
*)

ProviderRegisterRollback ==
  /\ providerGen > 1
  /\ providerGen' = providerGen - 1
  /\ lastDisposition' = "FAULT_PROVIDER_ROLLBACK"
  /\ UNCHANGED
       << acknowledgedGen, providerHighWater, pendingGen, capabilities,
          idempotency, effectCount, effectGeneration, highWaterAtEffect >>

IdempotencyHistoryRollback(op) ==
  /\ op \in Operations
  /\ effectCount[op] = 1
  /\ idempotency[op] # NoFingerprint
  /\ idempotency' =
       [idempotency EXCEPT ![op] = NoFingerprint]
  /\ lastDisposition' = "FAULT_IDEMPOTENCY_ROLLBACK"
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, effectCount, effectGeneration, highWaterAtEffect >>

DirectRouteBypass(cap) ==
  /\ cap \in capabilities
  /\ cap.generation # providerGen
  /\ idempotency[cap.operation] = NoFingerprint
  /\ effectCount[cap.operation] < 2
  /\ idempotency' =
       [idempotency EXCEPT ![cap.operation] = cap.fingerprint]
  /\ effectCount' =
       [effectCount EXCEPT ![cap.operation] = @ + 1]
  /\ effectGeneration' =
       [effectGeneration EXCEPT ![cap.operation] = cap.generation]
  /\ highWaterAtEffect' =
       [highWaterAtEffect EXCEPT ![cap.operation] = providerHighWater]
  /\ lastDisposition' = "DIRECT_ROUTE_APPLIED"
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities >>

Next ==
  \/ \E g \in Generations : RequestActivation(g)
  \/ RetryActivationRequest
  \/ \E g \in Generations : TrySupersedingActivation(g)
  \/ ApplyProviderActivation
  \/ DeliverActivationAck
  \/ ReconcileProviderState
  \/ \E actor \in Actors, op \in Operations, fp \in Fingerprints :
       IssueCapability(actor, op, fp)
  \/ \E cap \in capabilities : DispatchNew(cap)
  \/ \E cap \in capabilities : DispatchExactRetry(cap)
  \/ \E cap \in capabilities : RejectChangedFingerprint(cap)
  \/ \E cap \in capabilities : RejectStaleCapability(cap)

Spec ==
  Init
  /\ [][Next]_vars
  /\ WF_vars(ApplyProviderActivation)
  /\ WF_vars(ReconcileProviderState)

ProviderRollbackSpec ==
  Init
  /\ [][Next \/ ProviderRegisterRollback]_vars

IdempotencyRollbackSpec ==
  Init
  /\ [][Next \/ (\E op \in Operations : IdempotencyHistoryRollback(op))]_vars

DirectRouteBypassSpec ==
  Init
  /\ [][Next \/ (\E cap \in capabilities : DirectRouteBypass(cap))]_vars

ProviderFenceNeverRegresses ==
  providerGen = providerHighWater

CapabilityIssuedOnlyAfterAcknowledgement ==
  \A cap \in capabilities :
    cap.generation = cap.acknowledgedGeneration

AtMostOneEffectPerOperation ==
  \A op \in Operations :
    effectCount[op] <= 1

IdempotencyMatchesEffectState ==
  \A op \in Operations :
    (effectCount[op] = 0) <=> (idempotency[op] = NoFingerprint)

EffectsUseGenerationAtProviderHighWater ==
  \A op \in Operations :
    effectCount[op] > 0 =>
      effectGeneration[op] = highWaterAtEffect[op]

HandoffEventuallyReconciled ==
  (pendingGen # NoRequest) ~> (pendingGen = NoRequest)

=============================================================================
