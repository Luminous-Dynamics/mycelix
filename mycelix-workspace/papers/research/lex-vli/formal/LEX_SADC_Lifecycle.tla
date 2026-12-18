---------------- MODULE LEX_SADC_Lifecycle ----------------
EXTENDS Naturals, FiniteSets

(*
  Abstract finite-state research model of selected SADC Protocol lifecycle
  gates. This is not a legal interpretation or a complete model of the Treaty.
  Legal counsel must approve the encoded rules, date semantics, and universes.
  TLC configuration must provide finite CONSTANT sets and MaxDay.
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
  day, phase, deposits, quorumDay, parties, accessions,
  notices, noticeCompleteDay, noticeRosterAtSubmission,
  amendmentSubmitted, amendmentRosterSnapshot, amendmentVotes,
  amendmentAdopted, inventoryComplete, disputedRoster

vars ==
  <<day, phase, deposits, quorumDay, parties, accessions,
    notices, noticeCompleteDay, noticeRosterAtSubmission,
    amendmentSubmitted, amendmentRosterSnapshot, amendmentVotes,
    amendmentAdopted, inventoryComplete, disputedRoster>>

TwoThirdsReached(S) ==
  Cardinality(S) * 3 >= Cardinality(MemberStates) * 2

ThreeQuartersReached(S, Roster) ==
  /\ Roster # {}
  /\ Cardinality(S) * 4 >= Cardinality(Roster) * 3

Init ==
  /\ day = 0
  /\ phase = "pre_entry"
  /\ deposits = {}
  /\ quorumDay = 0
  /\ parties = InitialProtocolParties
  /\ accessions = {}
  /\ notices = {}
  /\ noticeCompleteDay = 0
  /\ noticeRosterAtSubmission = {}
  /\ amendmentSubmitted = FALSE
  /\ amendmentRosterSnapshot = {}
  /\ amendmentVotes = {}
  /\ amendmentAdopted = FALSE
  /\ inventoryComplete = TRUE
  /\ disputedRoster = FALSE

Tick ==
  /\ day < MaxDay
  /\ day' = day + 1
  /\ UNCHANGED <<phase, deposits, quorumDay, parties, accessions,
                 notices, noticeCompleteDay, noticeRosterAtSubmission,
                 amendmentSubmitted, amendmentRosterSnapshot,
                 amendmentVotes, amendmentAdopted,
                 inventoryComplete, disputedRoster>>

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
  /\ UNCHANGED <<day, parties, accessions, notices, noticeCompleteDay,
                 noticeRosterAtSubmission, amendmentSubmitted,
                 amendmentRosterSnapshot, amendmentVotes,
                 amendmentAdopted, inventoryComplete, disputedRoster>>

EnterIntoForce ==
  /\ phase = "quorum_reached"
  /\ day >= quorumDay + 30
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ phase' = "in_force"
  /\ UNCHANGED <<day, deposits, quorumDay, parties, accessions,
                 notices, noticeCompleteDay, noticeRosterAtSubmission,
                 amendmentSubmitted, amendmentRosterSnapshot,
                 amendmentVotes, amendmentAdopted,
                 inventoryComplete, disputedRoster>>

Accede(s) ==
  /\ phase = "in_force"
  /\ s \in MemberStates
  /\ s \notin parties
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ parties' = parties \cup {s}
  /\ accessions' = accessions \cup {s}
  /\ UNCHANGED <<day, phase, deposits, quorumDay, notices,
                 noticeCompleteDay, noticeRosterAtSubmission,
                 amendmentSubmitted, amendmentRosterSnapshot,
                 amendmentVotes, amendmentAdopted,
                 inventoryComplete, disputedRoster>>

Notify(p) ==
  /\ phase = "in_force"
  /\ p \in parties
  /\ p \notin notices
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ notices' = notices \cup {p}
  /\ noticeCompleteDay' =
       IF notices' = parties THEN day ELSE noticeCompleteDay
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 noticeRosterAtSubmission, amendmentSubmitted,
                 amendmentRosterSnapshot, amendmentVotes,
                 amendmentAdopted, inventoryComplete, disputedRoster>>

SubmitAmendment ==
  /\ phase = "in_force"
  /\ ~amendmentSubmitted
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ notices = parties
  /\ noticeCompleteDay > 0
  /\ day >= noticeCompleteDay + RequiredNoticeDays
  /\ amendmentSubmitted' = TRUE
  /\ noticeRosterAtSubmission' = parties
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeCompleteDay, amendmentRosterSnapshot,
                 amendmentVotes, amendmentAdopted,
                 inventoryComplete, disputedRoster>>

BeginAmendmentVote ==
  /\ amendmentSubmitted
  /\ amendmentRosterSnapshot = {}
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ amendmentRosterSnapshot' = parties
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeCompleteDay, noticeRosterAtSubmission,
                 amendmentSubmitted, amendmentVotes, amendmentAdopted,
                 inventoryComplete, disputedRoster>>

RecordAmendmentVote(p) ==
  /\ amendmentRosterSnapshot # {}
  /\ p \in amendmentRosterSnapshot
  /\ p \notin amendmentVotes
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ amendmentVotes' = amendmentVotes \cup {p}
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeCompleteDay, noticeRosterAtSubmission,
                 amendmentSubmitted, amendmentRosterSnapshot,
                 amendmentAdopted, inventoryComplete, disputedRoster>>

AdoptAmendment ==
  /\ phase = "in_force"
  /\ amendmentSubmitted
  /\ amendmentRosterSnapshot # {}
  /\ ~amendmentAdopted
  /\ inventoryComplete
  /\ ~disputedRoster
  /\ ThreeQuartersReached(amendmentVotes, amendmentRosterSnapshot)
  /\ amendmentAdopted' = TRUE
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeCompleteDay, noticeRosterAtSubmission,
                 amendmentSubmitted, amendmentRosterSnapshot,
                 amendmentVotes, inventoryComplete, disputedRoster>>

MarkInventoryIncomplete ==
  /\ inventoryComplete
  /\ inventoryComplete' = FALSE
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeCompleteDay, noticeRosterAtSubmission,
                 amendmentSubmitted, amendmentRosterSnapshot,
                 amendmentVotes, amendmentAdopted, disputedRoster>>

MarkRosterDisputed ==
  /\ ~disputedRoster
  /\ disputedRoster' = TRUE
  /\ UNCHANGED <<day, phase, deposits, quorumDay, parties, accessions,
                 notices, noticeCompleteDay, noticeRosterAtSubmission,
                 amendmentSubmitted, amendmentRosterSnapshot,
                 amendmentVotes, amendmentAdopted, inventoryComplete>>

Next ==
  \/ Tick
  \/ \E s \in MemberStates : RecordDeposit(s)
  \/ EnterIntoForce
  \/ \E s \in MemberStates : Accede(s)
  \/ \E p \in parties : Notify(p)
  \/ SubmitAmendment
  \/ BeginAmendmentVote
  \/ \E p \in amendmentRosterSnapshot : RecordAmendmentVote(p)
  \/ AdoptAmendment
  \/ MarkInventoryIncomplete
  \/ MarkRosterDisputed

TypeOK ==
  /\ day \in Nat
  /\ phase \in {"pre_entry", "quorum_reached", "in_force"}
  /\ deposits \subseteq MemberStates
  /\ quorumDay \in Nat
  /\ parties \subseteq MemberStates
  /\ accessions \subseteq parties
  /\ notices \subseteq parties
  /\ noticeCompleteDay \in Nat
  /\ noticeRosterAtSubmission \subseteq notices
  /\ amendmentSubmitted \in BOOLEAN
  /\ amendmentRosterSnapshot \subseteq parties
  /\ amendmentVotes \subseteq amendmentRosterSnapshot
  /\ amendmentAdopted \in BOOLEAN
  /\ inventoryComplete \in BOOLEAN
  /\ disputedRoster \in BOOLEAN

NoEntryWithoutQuorum ==
  phase \in {"quorum_reached", "in_force"} => TwoThirdsReached(deposits)

NoEntryBeforeDelay ==
  phase = "in_force" => day >= quorumDay + 30

AccessionMembershipConsistent ==
  accessions \subseteq parties

NoAccessionBeforeEntry ==
  accessions # {} => phase = "in_force"

NoSubmissionWithoutNoticeAndDelay ==
  amendmentSubmitted =>
    /\ noticeRosterAtSubmission # {}
    /\ noticeRosterAtSubmission \subseteq notices
    /\ day >= noticeCompleteDay + RequiredNoticeDays

NoAdoptionWithoutThreshold ==
  amendmentAdopted =>
    ThreeQuartersReached(amendmentVotes, amendmentRosterSnapshot)

NoAdoptionWithIncompleteOrDisputedInventory ==
  amendmentAdopted => inventoryComplete /\ ~disputedRoster

Safety ==
  /\ TypeOK
  /\ NoEntryWithoutQuorum
  /\ NoEntryBeforeDelay
  /\ AccessionMembershipConsistent
  /\ NoAccessionBeforeEntry
  /\ NoSubmissionWithoutNoticeAndDelay
  /\ NoAdoptionWithoutThreshold
  /\ NoAdoptionWithIncompleteOrDisputedInventory

Spec ==
  Init /\ [][Next]_vars

=============================================================================
