----------------------------- MODULE CivicTwoAuthoritySaga -----------------------------
EXTENDS Naturals, FiniteSets

CONSTANTS RequestCap, LotCap, Quantity
ASSUME
  /\ RequestCap \in Nat \ {0}
  /\ LotCap \in Nat \ {0}
  /\ Quantity \in Nat \ {0}
  /\ Quantity <= RequestCap
  /\ Quantity <= LotCap

ReqStates == {"none", "intent", "bound", "aborting_intent", "aborting_bound", "committed", "released"}
ProviderStates == {"none", "held", "committed", "cancelled"}

VARIABLES reqA, reqB, providerA, providerB
vars == <<reqA, reqB, providerA, providerB>>

Active(q) == IF q \in {"none", "released"} THEN 0 ELSE Quantity
Allocated == Active(reqA) + Active(reqB)

Init ==
  /\ reqA = "none"
  /\ reqB = "none"
  /\ providerA = "none"
  /\ providerB = "none"

IssueIntentA ==
  /\ reqA = "none"
  /\ Allocated + Quantity <= RequestCap
  /\ reqA' = "intent"
  /\ UNCHANGED <<reqB, providerA, providerB>>

IssueIntentB ==
  /\ reqB = "none"
  /\ Allocated + Quantity <= RequestCap
  /\ reqB' = "intent"
  /\ UNCHANGED <<reqA, providerA, providerB>>

ProviderHoldA ==
  /\ reqA \in {"intent", "aborting_intent"}
  /\ providerA = "none"
  /\ providerA' = "held"
  /\ UNCHANGED <<reqA, reqB, providerB>>

ProviderHoldB ==
  /\ reqB \in {"intent", "aborting_intent"}
  /\ providerB = "none"
  /\ providerB' = "held"
  /\ UNCHANGED <<reqA, reqB, providerA>>

BindHoldA ==
  /\ reqA = "intent"
  /\ providerA = "held"
  /\ reqA' = "bound"
  /\ UNCHANGED <<reqB, providerA, providerB>>

BindHoldB ==
  /\ reqB = "intent"
  /\ providerB = "held"
  /\ reqB' = "bound"
  /\ UNCHANGED <<reqA, providerA, providerB>>

BeginAbortIntentA ==
  /\ reqA = "intent"
  /\ reqA' = "aborting_intent"
  /\ UNCHANGED <<reqB, providerA, providerB>>

BeginAbortIntentB ==
  /\ reqB = "intent"
  /\ reqB' = "aborting_intent"
  /\ UNCHANGED <<reqA, providerA, providerB>>

BeginAbortBoundA ==
  /\ reqA = "bound"
  /\ reqA' = "aborting_bound"
  /\ UNCHANGED <<reqB, providerA, providerB>>

BeginAbortBoundB ==
  /\ reqB = "bound"
  /\ reqB' = "aborting_bound"
  /\ UNCHANGED <<reqA, providerA, providerB>>

ProviderCommitA ==
  /\ reqA \in {"bound", "aborting_bound"}
  /\ providerA = "held"
  /\ providerA' = "committed"
  /\ UNCHANGED <<reqA, reqB, providerB>>

ProviderCommitB ==
  /\ reqB \in {"bound", "aborting_bound"}
  /\ providerB = "held"
  /\ providerB' = "committed"
  /\ UNCHANGED <<reqA, reqB, providerA>>

ProviderCancelFenceA ==
  /\ reqA \in {"aborting_intent", "aborting_bound"}
  /\ providerA \in {"none", "held"}
  /\ providerA' = "cancelled"
  /\ UNCHANGED <<reqA, reqB, providerB>>

ProviderCancelFenceB ==
  /\ reqB \in {"aborting_intent", "aborting_bound"}
  /\ providerB \in {"none", "held"}
  /\ providerB' = "cancelled"
  /\ UNCHANGED <<reqA, reqB, providerA>>

RecordProviderCommitA ==
  /\ reqA \in {"bound", "aborting_bound"}
  /\ providerA = "committed"
  /\ reqA' = "committed"
  /\ UNCHANGED <<reqB, providerA, providerB>>

RecordProviderCommitB ==
  /\ reqB \in {"bound", "aborting_bound"}
  /\ providerB = "committed"
  /\ reqB' = "committed"
  /\ UNCHANGED <<reqA, providerA, providerB>>

RecordProviderCancelA ==
  /\ reqA \in {"aborting_intent", "aborting_bound"}
  /\ providerA = "cancelled"
  /\ reqA' = "released"
  /\ UNCHANGED <<reqB, providerA, providerB>>

RecordProviderCancelB ==
  /\ reqB \in {"aborting_intent", "aborting_bound"}
  /\ providerB = "cancelled"
  /\ reqB' = "released"
  /\ UNCHANGED <<reqA, providerA, providerB>>

Next ==
  IssueIntentA \/ IssueIntentB \/ ProviderHoldA \/ ProviderHoldB \/
  BindHoldA \/ BindHoldB \/ BeginAbortIntentA \/ BeginAbortIntentB \/
  BeginAbortBoundA \/ BeginAbortBoundB \/ ProviderCommitA \/ ProviderCommitB \/
  ProviderCancelFenceA \/ ProviderCancelFenceB \/
  RecordProviderCommitA \/ RecordProviderCommitB \/
  RecordProviderCancelA \/ RecordProviderCancelB

Spec == Init /\ [][Next]_vars

TypeOK ==
  /\ reqA \in ReqStates
  /\ reqB \in ReqStates
  /\ providerA \in ProviderStates
  /\ providerB \in ProviderStates

RequestNotOverallocated == Allocated <= RequestCap
ProviderANotOverallocated == IF providerA \in {"held", "committed"} THEN Quantity <= LotCap ELSE TRUE
ProviderBNotOverallocated == IF providerB \in {"held", "committed"} THEN Quantity <= LotCap ELSE TRUE
CommitRequiresProviderCommit ==
  /\ (reqA = "committed" => providerA = "committed")
  /\ (reqB = "committed" => providerB = "committed")
ReleaseRequiresProviderFence ==
  /\ (reqA = "released" => providerA = "cancelled")
  /\ (reqB = "released" => providerB = "cancelled")
CancelCannotBecomeCommit ==
  /\ (providerA = "cancelled" => reqA # "committed")
  /\ (providerB = "cancelled" => reqB # "committed")
BoundRequiresProviderHold ==
  /\ (reqA = "bound" => providerA \in {"held", "committed"})
  /\ (reqB = "bound" => providerB \in {"held", "committed"})

Safety ==
  /\ TypeOK
  /\ RequestNotOverallocated
  /\ ProviderANotOverallocated
  /\ ProviderBNotOverallocated
  /\ CommitRequiresProviderCommit
  /\ ReleaseRequiresProviderFence
  /\ CancelCannotBecomeCommit
  /\ BoundRequiresProviderHold

=============================================================================
