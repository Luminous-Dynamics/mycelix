---------------- MODULE CorrectionImpactCone ----------------
EXTENDS Naturals, FiniteSets, Sequences, TLC

CONSTANTS
    Steps,
    Receipts,
    Superseded,
    Parent,
    Consumed,
    ActiveHeads,
    Owners,
    CorrectionCut,
    StepCut

ASSUME /\ Steps # {}
       /\ Superseded \subseteq Receipts
       /\ ActiveHeads \subseteq Steps
       /\ DOMAIN Parent = Steps
       /\ DOMAIN Consumed = Steps
       /\ \A s \in Steps : Parent[s] \subseteq Steps
       /\ \A s \in Steps : Consumed[s] \subseteq Receipts
       /\ DOMAIN CorrectionCut = Owners
       /\ \A s \in Steps : DOMAIN StepCut[s] = Owners

Direct ==
    {s \in Steps : Consumed[s] \cap Superseded # {}}

ParentsOf(S) ==
    {c \in Steps : Parent[c] \cap S # {}}

RECURSIVE ReachN(_, _)
ReachN(S, n) ==
    IF n = 0
    THEN S
    ELSE ReachN(S \cup ParentsOf(S), n - 1)

ImpactClosure == ReachN(Direct, Cardinality(Steps))

Dominates(cutA, cutB) ==
    \A owner \in Owners : cutA[owner] >= cutB[owner]

StrictlyDominates(cutA, cutB) ==
    /\ Dominates(cutA, cutB)
    /\ \E owner \in Owners : cutA[owner] > cutB[owner]

CorrectionAfterImpacted ==
    \A s \in ImpactClosure : StrictlyDominates(CorrectionCut, StepCut[s])

VARIABLES
    impact,
    order,
    done,
    accepted

vars == <<impact, order, done, accepted>>

Init ==
    /\ impact = Direct
    /\ order = <<>>
    /\ done = FALSE
    /\ accepted = FALSE

Propagate ==
    /\ impact # ImpactClosure
    /\ impact' = impact \cup ParentsOf(impact)
    /\ UNCHANGED <<order, done>>

AppendEligible(s) ==
    /\ s \in impact
    /\ s \notin SeqToSet(order)
    /\ Parent[s] \cap impact \subseteq SeqToSet(order)

AppendStep(s) ==
    /\ ~done
    /\ AppendEligible(s)
    /\ order' = Append(order, s)
    /\ UNCHANGED <<impact, done>>

Finish ==
    /\ ~done
    /\ impact = ImpactClosure
    /\ SeqToSet(order) = impact
    /\ ActiveHeads \cap impact = {}
    /\ done' = TRUE
    /\ accepted' = (ActiveHeads \cap ImpactClosure = {})
    /\ UNCHANGED <<impact, order>>

Next ==
    \/ Propagate
    \/ \E s \in Steps : AppendStep(s)
    \/ Finish

Spec ==
    Init /\ [][Next]_vars

TypeOK ==
    /\ impact \subseteq Steps
    /\ order \in Seq(Steps)
    /\ done \in BOOLEAN
    /\ accepted \in BOOLEAN

ImpactNeverExceedsClosure ==
    impact \subseteq ImpactClosure

ImpactMonotonicity ==
    [] (impact \subseteq impact')

NoDuplicateRequalification ==
    Cardinality(SeqToSet(order)) = Len(order)

RequalificationOnlyImpacted ==
    SeqToSet(order) \subseteq ImpactClosure

RequalificationIsTopological ==
    \A i \in 1..Len(order) :
        Parent[order[i]] \cap ImpactClosure
            \subseteq {order[j] : j \in 1..(i - 1)}

NoStaleActiveHeadAccepted ==
    accepted => ActiveHeads \cap ImpactClosure = {}

StaleHeadIsExplicitlyRejected ==
    (done /\ ActiveHeads \cap ImpactClosure # {}) => ~accepted

FinishMeansExactClosure ==
    done => /\ impact = ImpactClosure
            /\ SeqToSet(order) = ImpactClosure

FrontierAdvanceForEveryImpact ==
    CorrectionAfterImpacted

=============================================================================
