---------------- MODULE LEX_SADC_Lifecycle ----------------
EXTENDS Naturals, FiniteSets

(*
  Abstract, bounded model of a protocol lifecycle.
  This is a research model, not a legal interpretation.
  Legal counsel must approve the encoded rules and denominator universe.
  Constants are finite model-checking inputs supplied in a TLC configuration.
*)

CONSTANTS
  MemberStates,
  InitialProtocolParties,
  RequiredNoticeDays,
  MaxDay

ASSUME /\ MemberStates # {}
       /\ InitialProtocolParties \subseteq MemberStates
       /\ RequiredNoticeDays \in Nat
       /\ MaxDay \in Nat

VARIABLES
  day,
  phase,
  deposits,
  quorumDay,
  parties,
  accessions,
  notices,
  noticeStartDay,
  amendmentVotes,
  amendmentAdopted,
  inventoryComplete,
  disputedRoster,
  recordedKnowledgeDay

vars ==
  <<day, phase, deposits, quorumDay, parties, accessions,
    notices, noticeStartDay, amendmentVotes, amendmentAdopted,
    inventoryComplete, disputedRoster, recordedKnowledgeDay>>

TwoThirdsReached(S) ==
  Cardinality(S) * 3 >= Cardinality(MemberStates) * 2

ThreeQuartersReached(S) ==
  Cardinality(S) * 4 >= Cardinality(parties) * 3

Init ==
  /\ day = 0
  /\ phase = "pre_entry"
  /\ deposits = {}
  /\ quorumDay = 0
  /\ parties = InitialProtocolParties
  /\ accessions = {}
  /\ notices = {}
  /\ noticeStartDay = 0
  /\ amendmentVotes = {}
  /\ amendmentAdopted = FALSE
  /\ inventoryComplete = TRUE
  /\ disputedRoster = FALSE
  /\ recordedKnowledgeDay = 0

Tick ==
  /\ day < MaxDay
  /\ day' = day + 1
  /\ recordedKnowledgeDay' = day + 1
  /\ UNCHANGED <<phase, deposits, quorumDay, parties, accessions,
                 notices, noticeStartDay, amendmentVotes,
                 amendmentAdopted, inventoryComplete, disputedRoster>>

RecordDeposit(s) ==
  /\ s \in MemberStates
  /\ s \notin deposits
  /\ phase = "pre_entry"
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ deposits' = deposits \cup {s}
  /\ IF TwoThirdsReached(deposits \cup {s})
        THEN /\ phase' = "quorum_reached"
             /\ quorumDay' = day
        ELSE /\ phase' = phase
             /\ quorumDay' = quorumDay
  /\ UNCHANGED <<day, parties, accessions, notices, noticeStartDay,
                 amendmentVotes, amendmentAdopted, inventoryComplete,
                 disputedRoster, recordedKnowledgeDay>>

EnterIntoForce ==
  /\ phase = "quorum_reached"
  /\ day >= quorumDay + 30
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ phase' = "in_force"
  /\ UNCHANGED <<day, deposits, quorumDay, parties, accessions,
                 notices, noticeStartDay, amendmentVotes,
                 amendmentAdopted, inventoryComplete, disputedRoster,
                 recordedKnowledgeDay>>

Accede(s) ==
  /\ phase = "in_force"
  /\ s \in MemberStates
  /\ s \notin parties
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ parties' = parties \cup {s}
  /\ accessions' = accessions \cup {s}
  /\ UNCHANGED <<day, phase, deposits, quorumDay, notices,
                 noticeStartDay, amendmentVotes, amendmentAdopted,
                 inventoryComplete, disputedRoster, recordedKnowledgeDay>>

Notify(p) ==
  /\ phase = "in_force"
  /\ p \in parties
  /\ p \notin notices
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ notices' = notices \cup {p}
  /\ noticeStartDay' = IF notices = {} THEN day ELSE noticeStartDay
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 amendmentVotes, amendmentAdopted, inventoryComplete,
                 disputedRoster, recordedKnowledgeDay>>

RecordAmendmentVote(p) ==
  /\ phase = "in_force"
  /\ p \in parties
  /\ p \notin amendmentVotes
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ amendmentVotes' = amendmentVotes \cup {p}
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeStartDay, amendmentAdopted,
                 inventoryComplete, disputedRoster, recordedKnowledgeDay>>

AdoptAmendment ==
  /\ phase = "in_force"
  /\ ~amendmentAdopted
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ ThreeQuartersReached(amendmentVotes)
  /\ amendmentAdopted' = TRUE
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeStartDay, amendmentVotes,
                 inventoryComplete, disputedRoster, recordedKnowledgeDay>>

MarkInventoryIncomplete ==
  /\ inventoryComplete
  /\ inventoryComplete' = FALSE
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeStartDay, amendmentVotes,
                 amendmentAdopted, disputedRoster, recordedKnowledgeDay>>

MarkRosterDisputed ==
  /\ ~disputedRoster
  /\ disputedRoster' = TRUE
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeStartDay, amendmentVotes,
                 amendmentAdopted, inventoryComplete, recordedKnowledgeDay>>

Next ==
  \/ Tick
  \/ \E s \in MemberStates : RecordDeposit(s)
  \/ EnterIntoForce
  \/ \E s \in MemberStates : Accede(s)
  \/ \E p \in parties : Notify(p)
  \/ \E p \in parties : RecordAmendmentVote(p)
  \/ AdoptAmendment
  \/ MarkInventoryIncomplete
  \/ MarkRosterDisputed

TypeOK ==
  /\ day \in Nat
  /\ phase \in {"pre_entry", "quorum_reached", "in_force"}
  /\ deposits \subseteq MemberStates
  /\ quorumDay \in Nat
  /\ parties \subseteq MemberStates
  /\ accessions \subseteq MemberStates
  /\ notices \subseteq parties
  /\ amendmentVotes \subseteq parties
  /\ amendmentAdopted \in BOOLEAN
  /\ inventoryComplete \in BOOLEAN
  /\ disputedRoster \in BOOLEAN
  /\ recordedKnowledgeDay \in Nat

NoEntryWithoutQuorum ==
  phase \in {"quorum_reached", "in_force"} => TwoThirdsReached(deposits)

NoEntryBeforeDelay ==
  phase = "in_force" => day >= quorumDay + 30

OnlyPartiesBind ==
  accessions \subseteq parties

NoAccessionBeforeEntry ==
  accessions # {} => phase = "in_force"

NoAdoptionWithoutThreshold ==
  amendmentAdopted => ThreeQuartersReached(amendmentVotes)

NoAdoptionWithIncompleteOrDisputedInventory ==
  amendmentAdopted => inventoryComplete /\ ~disputedRoster

Spec ==
  Init /\ [][Next]_vars

Safety ==
  /\ TypeOK
  /\ NoEntryWithoutQuorum
  /\ NoEntryBeforeDelay
  /\ OnlyPartiesBind
  /\ NoAccessionBeforeEntry
  /\ NoAdoptionWithoutThreshold
  /\ NoAdoptionWithIncompleteOrDisputedInventory

=============================================================================
