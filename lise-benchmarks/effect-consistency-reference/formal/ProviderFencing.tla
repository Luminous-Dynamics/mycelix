--------------------------- MODULE ProviderFencing ---------------------------
EXTENDS Naturals, FiniteSets

(*
  LISE provider-enforced fencing abstraction, v0.2.

  One protected resource, one serialized authority, two actors, two operation
  IDs, two fingerprints, generations 1..3, one capability per operation ID and
  generation, and at most one unresolved handoff. Actor and fingerprint for each
  operation-generation capability are selected nondeterministically.

  The model separates owner knowledge from provider state. A provider effect may
  have happened while the owner still knows only UNKNOWN. New mutations and
  authority handoffs are blocked until that uncertainty is resolved.
*)

NoRequest == 0
NoFingerprint == "none"
NoCapability ==
  [ actor |-> "none",
    generation |-> NoRequest,
    operation |-> "none",
    fingerprint |-> NoFingerprint,
    acknowledgedGeneration |-> NoRequest ]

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

CapabilityRecordSet ==
  [ actor : (Actors \cup {"none"}),
    generation : ({NoRequest} \cup Generations),
    operation : (Operations \cup {"none"}),
    fingerprint : (Fingerprints \cup {NoFingerprint}),
    acknowledgedGeneration : ({NoRequest} \cup Generations) ]

OwnerOutcomes == {"NONE", "UNKNOWN", "APPLIED", "STALE_REJECTED", "CONFLICT"}
ProviderOutcomes == {"NONE", "APPLIED", "STALE_REJECTED", "CONFLICT"}

VARIABLES
  acknowledgedGen,
  providerGen,
  providerHighWater,
  pendingGen,
  capabilities,
  inFlightCapability,
  idempotency,
  effectCount,
  effectGeneration,
  highWaterAtEffect,
  providerOutcome,
  ownerOutcome

vars ==
  << acknowledgedGen,
     providerGen,
     providerHighWater,
     pendingGen,
     capabilities,
     inFlightCapability,
     idempotency,
     effectCount,
     effectGeneration,
     highWaterAtEffect,
     providerOutcome,
     ownerOutcome >>

Init ==
  /\ acknowledgedGen = 1
  /\ providerGen = 1
  /\ providerHighWater = 1
  /\ pendingGen = NoRequest
  /\ capabilities = {}
  /\ inFlightCapability = [op \in Operations |-> NoCapability]
  /\ idempotency = [op \in Operations |-> NoFingerprint]
  /\ effectCount = [op \in Operations |-> 0]
  /\ effectGeneration = [op \in Operations |-> NoRequest]
  /\ highWaterAtEffect = [op \in Operations |-> NoRequest]
  /\ providerOutcome = [op \in Operations |-> "NONE"]
  /\ ownerOutcome = [op \in Operations |-> "NONE"]

TypeOK ==
  /\ acknowledgedGen \in Generations
  /\ providerGen \in Generations
  /\ providerHighWater \in Generations
  /\ pendingGen \in ({NoRequest} \cup Generations)
  /\ capabilities \subseteq CapabilitySet
  /\ inFlightCapability \in [Operations -> CapabilityRecordSet]
  /\ idempotency \in [Operations -> (Fingerprints \cup {NoFingerprint})]
  /\ effectCount \in [Operations -> 0..2]
  /\ effectGeneration \in [Operations -> ({NoRequest} \cup Generations)]
  /\ highWaterAtEffect \in [Operations -> ({NoRequest} \cup Generations)]
  /\ providerOutcome \in [Operations -> ProviderOutcomes]
  /\ ownerOutcome \in [Operations -> OwnerOutcomes]

RequestActivation(g) ==
  /\ pendingGen = NoRequest
  /\ g \in Generations
  /\ g = acknowledgedGen + 1
  /\ \A op \in Operations : ownerOutcome[op] # "UNKNOWN"
  /\ pendingGen' = g
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, capabilities,
          inFlightCapability, idempotency, effectCount, effectGeneration,
          highWaterAtEffect, providerOutcome, ownerOutcome >>

ApplyProviderActivation ==
  /\ pendingGen # NoRequest
  /\ providerGen < pendingGen
  /\ providerGen' = pendingGen
  /\ providerHighWater' =
       IF pendingGen > providerHighWater
       THEN pendingGen
       ELSE providerHighWater
  /\ UNCHANGED
       << acknowledgedGen, pendingGen, capabilities, inFlightCapability,
          idempotency, effectCount, effectGeneration, highWaterAtEffect,
          providerOutcome, ownerOutcome >>

DeliverActivationAck ==
  /\ pendingGen # NoRequest
  /\ providerGen = pendingGen
  /\ acknowledgedGen' = providerGen
  /\ pendingGen' = NoRequest
  /\ UNCHANGED
       << providerGen, providerHighWater, capabilities, inFlightCapability,
          idempotency, effectCount, effectGeneration, highWaterAtEffect,
          providerOutcome, ownerOutcome >>

ReconcileProviderGeneration ==
  /\ pendingGen # NoRequest
  /\ providerGen = pendingGen
  /\ acknowledgedGen' = providerGen
  /\ pendingGen' = NoRequest
  /\ UNCHANGED
       << providerGen, providerHighWater, capabilities, inFlightCapability,
          idempotency, effectCount, effectGeneration, highWaterAtEffect,
          providerOutcome, ownerOutcome >>

ResolveHandoff ==
  \/ DeliverActivationAck
  \/ ReconcileProviderGeneration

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
    /\ \A existing \in Operations :
         ownerOutcome[existing] # "UNKNOWN"
    /\ ownerOutcome[op] = "NONE"
    /\ actor \in Actors
    /\ op \in Operations
    /\ fp \in Fingerprints
    /\ cap \notin capabilities
    /\ \A existing \in capabilities :
         existing.operation # op \/ existing.generation # providerGen
    /\ capabilities' = capabilities \cup {cap}
    /\ UNCHANGED
         << acknowledgedGen, providerGen, providerHighWater, pendingGen,
            inFlightCapability, idempotency, effectCount, effectGeneration,
            highWaterAtEffect, providerOutcome, ownerOutcome >>

SubmitEffect(cap) ==
  /\ cap \in capabilities
  /\ pendingGen = NoRequest
  /\ providerGen = acknowledgedGen
  /\ cap.generation = providerGen
  /\ ownerOutcome[cap.operation] = "NONE"
  /\ \A op \in Operations : ownerOutcome[op] # "UNKNOWN"
  /\ inFlightCapability[cap.operation] = NoCapability
  /\ inFlightCapability' =
       [inFlightCapability EXCEPT ![cap.operation] = cap]
  /\ ownerOutcome' =
       [ownerOutcome EXCEPT ![cap.operation] = "UNKNOWN"]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, idempotency, effectCount, effectGeneration,
          highWaterAtEffect, providerOutcome >>

ProviderApplyNew(cap) ==
  /\ cap \in capabilities
  /\ inFlightCapability[cap.operation] = cap
  /\ ownerOutcome[cap.operation] = "UNKNOWN"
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
  /\ providerOutcome' =
       [providerOutcome EXCEPT ![cap.operation] = "APPLIED"]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, inFlightCapability, ownerOutcome >>

ProviderReturnAlreadyApplied(cap) ==
  /\ cap \in capabilities
  /\ inFlightCapability[cap.operation] = cap
  /\ ownerOutcome[cap.operation] = "UNKNOWN"
  /\ cap.generation = providerGen
  /\ idempotency[cap.operation] = cap.fingerprint
  /\ providerOutcome' =
       [providerOutcome EXCEPT ![cap.operation] = "APPLIED"]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, inFlightCapability, idempotency, effectCount,
          effectGeneration, highWaterAtEffect, ownerOutcome >>

ProviderRejectConflict(cap) ==
  /\ cap \in capabilities
  /\ inFlightCapability[cap.operation] = cap
  /\ ownerOutcome[cap.operation] = "UNKNOWN"
  /\ cap.generation = providerGen
  /\ idempotency[cap.operation] # NoFingerprint
  /\ idempotency[cap.operation] # cap.fingerprint
  /\ providerOutcome' =
       [providerOutcome EXCEPT ![cap.operation] = "CONFLICT"]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, inFlightCapability, idempotency, effectCount,
          effectGeneration, highWaterAtEffect, ownerOutcome >>

DeliverEffectAcknowledgement(op) ==
  /\ op \in Operations
  /\ ownerOutcome[op] = "UNKNOWN"
  /\ providerOutcome[op] # "NONE"
  /\ ownerOutcome' =
       [ownerOutcome EXCEPT ![op] = providerOutcome[op]]
  /\ inFlightCapability' =
       [inFlightCapability EXCEPT ![op] = NoCapability]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, idempotency, effectCount, effectGeneration,
          highWaterAtEffect, providerOutcome >>

ReconcileEffectOutcome(op) ==
  /\ op \in Operations
  /\ ownerOutcome[op] = "UNKNOWN"
  /\ providerOutcome[op] # "NONE"
  /\ ownerOutcome' =
       [ownerOutcome EXCEPT ![op] = providerOutcome[op]]
  /\ inFlightCapability' =
       [inFlightCapability EXCEPT ![op] = NoCapability]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, idempotency, effectCount, effectGeneration,
          highWaterAtEffect, providerOutcome >>

ProviderMayResolve ==
  \E cap \in capabilities :
    ProviderApplyNew(cap)
    \/ ProviderReturnAlreadyApplied(cap)
    \/ ProviderRejectConflict(cap)

ResolveUnknownOutcome ==
  \E op \in Operations :
    DeliverEffectAcknowledgement(op)
    \/ ReconcileEffectOutcome(op)

(*
  Fault transitions are deliberately excluded from Next. Separate model
  configurations add them as negative controls.
*)

OwnerSnapshotRollback(op) ==
  /\ op \in Operations
  /\ ownerOutcome[op] = "APPLIED"
  /\ inFlightCapability[op] = NoCapability
  /\ ownerOutcome' = [ownerOutcome EXCEPT ![op] = "NONE"]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, inFlightCapability, idempotency, effectCount,
          effectGeneration, highWaterAtEffect, providerOutcome >>

ProviderRegisterRollback ==
  /\ providerGen > 1
  /\ providerGen' = providerGen - 1
  /\ UNCHANGED
       << acknowledgedGen, providerHighWater, pendingGen, capabilities,
          inFlightCapability, idempotency, effectCount, effectGeneration,
          highWaterAtEffect, providerOutcome, ownerOutcome >>

IdempotencyHistoryRollback(op) ==
  /\ op \in Operations
  /\ effectCount[op] > 0
  /\ providerGen > effectGeneration[op]
  /\ idempotency[op] # NoFingerprint
  /\ idempotency' = [idempotency EXCEPT ![op] = NoFingerprint]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, inFlightCapability, effectCount, effectGeneration,
          highWaterAtEffect, providerOutcome, ownerOutcome >>

ProviderAcceptsStaleAfterRegisterRollback(cap) ==
  /\ cap \in capabilities
  /\ cap.generation = providerGen
  /\ providerGen < providerHighWater
  /\ ownerOutcome[cap.operation] = "NONE"
  /\ effectCount[cap.operation] < 2
  /\ idempotency[cap.operation] = NoFingerprint
  /\ idempotency' =
       [idempotency EXCEPT ![cap.operation] = cap.fingerprint]
  /\ effectCount' =
       [effectCount EXCEPT ![cap.operation] = @ + 1]
  /\ effectGeneration' =
       [effectGeneration EXCEPT ![cap.operation] = cap.generation]
  /\ highWaterAtEffect' =
       [highWaterAtEffect EXCEPT ![cap.operation] = providerHighWater]
  /\ providerOutcome' =
       [providerOutcome EXCEPT ![cap.operation] = "APPLIED"]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, inFlightCapability, ownerOutcome >>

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
  /\ providerOutcome' =
       [providerOutcome EXCEPT ![cap.operation] = "APPLIED"]
  /\ UNCHANGED
       << acknowledgedGen, providerGen, providerHighWater, pendingGen,
          capabilities, inFlightCapability, ownerOutcome >>

Next ==
  \/ \E g \in Generations : RequestActivation(g)
  \/ ApplyProviderActivation
  \/ ResolveHandoff
  \/ \E actor \in Actors, op \in Operations, fp \in Fingerprints :
       IssueCapability(actor, op, fp)
  \/ \E cap \in capabilities : SubmitEffect(cap)
  \/ \E cap \in capabilities : ProviderApplyNew(cap)
  \/ \E cap \in capabilities : ProviderReturnAlreadyApplied(cap)
  \/ \E cap \in capabilities : ProviderRejectConflict(cap)
  \/ \E op \in Operations : DeliverEffectAcknowledgement(op)
  \/ \E op \in Operations : ReconcileEffectOutcome(op)

Spec ==
  Init
  /\ [][Next]_vars
  /\ WF_vars(ApplyProviderActivation)
  /\ WF_vars(ResolveHandoff)
  /\ WF_vars(ProviderMayResolve)
  /\ WF_vars(ResolveUnknownOutcome)

ProviderRollbackSpec ==
  Init
  /\ [][Next \/ ProviderRegisterRollback]_vars

ProviderRollbackStaleEffectSpec ==
  Init
  /\ [][Next
       \/ ProviderRegisterRollback
       \/ (\E cap \in capabilities : ProviderAcceptsStaleAfterRegisterRollback(cap))]_vars


IdempotencyRollbackSpec ==
  Init
  /\ [][Next
       \/ (\E op \in Operations : OwnerSnapshotRollback(op))
       \/ (\E op \in Operations : IdempotencyHistoryRollback(op))]_vars

DirectRouteBypassSpec ==
  Init
  /\ [][Next
       \/ (\E cap \in capabilities : DirectRouteBypass(cap))]_vars

ProviderGenerationNeverRegresses ==
  providerGen = providerHighWater

CapabilityIssuedOnlyAfterProviderActivation ==
  \A cap \in capabilities :
    cap.generation = cap.acknowledgedGeneration

AtMostOneProviderEffectPerOperation ==
  \A op \in Operations :
    effectCount[op] <= 1

ProviderIdempotencyMatchesEffectState ==
  \A op \in Operations :
    (effectCount[op] = 0) <=> (idempotency[op] = NoFingerprint)

EffectsUseProviderHighWaterGeneration ==
  \A op \in Operations :
    effectCount[op] > 0 =>
      effectGeneration[op] = highWaterAtEffect[op]

UnknownOutcomeBlocksNewMutation ==
  \A op \in Operations :
    ownerOutcome[op] = "UNKNOWN" =>
      inFlightCapability[op] # NoCapability

HandoffEventuallyResolved ==
  (pendingGen # NoRequest) ~> (pendingGen = NoRequest)

UnknownEffectEventuallyResolved ==
  \A op \in Operations :
    (ownerOutcome[op] = "UNKNOWN") ~>
      (ownerOutcome[op] # "UNKNOWN")

(*
  Deadlock checking is disabled in the finite 1..3 generation model because a
  fully resolved generation-3 state is an intentional terminal state. This
  temporal property prevents that setting from hiding a stuck protocol state:
  any state with no enabled protocol transition must have no pending handoff
  and no unresolved operation.
*)
BoundedTerminalIsResolved ==
  [] (~ENABLED Next =>
       /\ pendingGen = NoRequest
       /\ \A op \in Operations : ownerOutcome[op] # "UNKNOWN")

=============================================================================
