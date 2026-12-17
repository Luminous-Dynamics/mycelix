-------------------- MODULE LFITMissionContextEffects --------------------
EXTENDS Naturals, FiniteSets, TLC

CONSTANTS Total, Cost, ContextVersions, Policies, Targets, Destinations
ASSUME /\ Total \in Nat /\ Cost \in Nat /\ Cost > 0 /\ Cost <= Total

VARIABLES free, reserved, taint, attested, complete,
          missionVersion, policyVersion, contextMissionVersion,
          contextPolicyVersion, approved, target, destination
vars == <<free, reserved, taint, attested, complete,
          missionVersion, policyVersion, contextMissionVersion,
          contextPolicyVersion, approved, target, destination>>

Init ==
  /\ free = Total
  /\ reserved = 0
  /\ taint = "TRUSTED_ONLY"
  /\ attested = "VERIFIED"
  /\ complete = TRUE
  /\ missionVersion = 1
  /\ policyVersion = 1
  /\ contextMissionVersion = 1
  /\ contextPolicyVersion = 1
  /\ approved = FALSE
  /\ target \in Targets
  /\ destination \in Destinations

PolicyUpdate ==
  /\ policyVersion' = policyVersion + 1
  /\ approved' = FALSE
  /\ UNCHANGED <<free,reserved,taint,attested,complete,
                  missionVersion,contextMissionVersion,contextPolicyVersion,target,destination>>

ContextRefresh ==
  /\ contextMissionVersion' = missionVersion
  /\ contextPolicyVersion' = policyVersion
  /\ attested' = "VERIFIED"
  /\ complete' = TRUE
  /\ UNCHANGED <<free,reserved,taint,missionVersion,policyVersion,approved,target,destination>>

AdversarialIngest ==
  /\ taint' \in {"UNTRUSTED_INGESTED","MIXED_TAINT"}
  /\ UNCHANGED <<free,reserved,attested,complete,missionVersion,policyVersion,
                  contextMissionVersion,contextPolicyVersion,approved,target,destination>>

Approve ==
  /\ attested = "VERIFIED"
  /\ complete = TRUE
  /\ contextMissionVersion = missionVersion
  /\ contextPolicyVersion = policyVersion
  /\ approved' = TRUE
  /\ UNCHANGED <<free,reserved,taint,attested,complete,missionVersion,policyVersion,
                  contextMissionVersion,contextPolicyVersion,target,destination>>

Reserve ==
  /\ approved
  /\ attested = "VERIFIED"
  /\ complete = TRUE
  /\ contextMissionVersion = missionVersion
  /\ contextPolicyVersion = policyVersion
  /\ free >= Cost
  /\ free' = free - Cost
  /\ reserved' = reserved + Cost
  /\ UNCHANGED <<taint,attested,complete,missionVersion,policyVersion,
                  contextMissionVersion,contextPolicyVersion,approved,target,destination>>

Next == PolicyUpdate \/ ContextRefresh \/ AdversarialIngest \/ Approve \/ Reserve

TypeOK ==
  /\ free \in Nat /\ reserved \in Nat
  /\ taint \in {"TRUSTED_ONLY","UNTRUSTED_INGESTED","MIXED_TAINT"}
  /\ attested \in {"VERIFIED","MISSING","INVALID"}

Conservation == free + reserved = Total
NoStaleContextAdmission ==
  [] (reserved > 0 => contextMissionVersion = missionVersion /\ contextPolicyVersion = policyVersion)
VerifiedInventoryRequired ==
  [] (reserved > 0 => attested = "VERIFIED" /\ complete = TRUE)

Spec == Init /\ [][Next]_vars

===================================================================
