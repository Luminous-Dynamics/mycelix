-------------------- MODULE LFITClonedSnapshots --------------------
EXTENDS Naturals, FiniteSets, TLC

CONSTANTS Total, Cost, Effects, Replicas
ASSUME /\ Total \in Nat
       /\ Cost \in Nat
       /\ Cost > 0
       /\ Cost <= Total
       /\ Effects # {}
       /\ Replicas # {}

VARIABLES freeBy, reservedBy, usedBy, accepted
vars == <<freeBy, reservedBy, usedBy, accepted>>

Init ==
    /\ freeBy = [r \in Replicas |-> Total]
    /\ reservedBy = [r \in Replicas |-> 0]
    /\ usedBy = [r \in Replicas |-> {}]
    /\ accepted = {}

Reserve(r, e) ==
    /\ r \in Replicas
    /\ e \in Effects
    /\ e \notin usedBy[r]
    /\ freeBy[r] >= Cost
    /\ freeBy' = [freeBy EXCEPT ![r] = @ - Cost]
    /\ reservedBy' = [reservedBy EXCEPT ![r] = @ + Cost]
    /\ usedBy' = [usedBy EXCEPT ![r] = @ \cup {e}]
    /\ accepted' = accepted \cup {<<r, e>>}

Next == \E r \in Replicas : \E e \in Effects : Reserve(r, e)

TypeOK ==
    /\ freeBy \in [Replicas -> Nat]
    /\ reservedBy \in [Replicas -> Nat]
    /\ usedBy \in [Replicas -> SUBSET Effects]
    /\ accepted \subseteq (Replicas \X Effects)

PerReplicaConservation ==
    \A r \in Replicas : freeBy[r] + reservedBy[r] = Total

GlobalBudgetNoOverrun == Cardinality(accepted) * Cost <= Total

SingleGlobalAdmission ==
    \A e \in Effects :
        Cardinality({r \in Replicas : <<r, e>> \in accepted}) <= 1

Spec == Init /\ [][Next]_vars

===================================================================
