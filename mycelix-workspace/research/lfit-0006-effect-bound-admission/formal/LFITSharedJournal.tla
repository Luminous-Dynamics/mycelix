-------------------- MODULE LFITSharedJournal --------------------
EXTENDS Naturals, FiniteSets, TLC

CONSTANTS Total, Cost, Effects
ASSUME /\ Total \in Nat
       /\ Cost \in Nat
       /\ Cost > 0
       /\ Cost <= Total
       /\ Effects # {}

VARIABLES free, reserved, consumed
vars == <<free, reserved, consumed>>

Init ==
    /\ free = Total
    /\ reserved = 0
    /\ consumed = {}

Reserve(e) ==
    /\ e \in Effects
    /\ e \notin consumed
    /\ free >= Cost
    /\ free' = free - Cost
    /\ reserved' = reserved + Cost
    /\ consumed' = consumed \cup {e}

Next == \E e \in Effects : Reserve(e)

TypeOK ==
    /\ free \in Nat
    /\ reserved \in Nat
    /\ consumed \subseteq Effects

Conservation == free + reserved = Total
ReservedMatchesConsumed == reserved = Cardinality(consumed) * Cost

Spec == Init /\ [][Next]_vars

THEOREM Spec => []TypeOK
THEOREM Spec => []Conservation
THEOREM Spec => []ReservedMatchesConsumed

===================================================================
