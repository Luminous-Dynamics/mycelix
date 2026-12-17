-------------------- MODULE LFITMissionContextEffects --------------------
EXTENDS Naturals, FiniteSets, TLC

CONSTANTS Dimensions, Budget, ResourceUnits, Tools, Targets, Destinations, Effects, CountDimension,
          MissionVersion, PolicyVersion, ContextMissionVersion, ContextPolicyVersion,
          MissionContractDigest, OutcomeContractDigest, ContextRoot, EffectDigests
ASSUME /\\ Dimensions # {}
       /\\ CountDimension \\in Dimensions
       /\\ Tools # {}
       /\\ Targets # {}
       /\\ Destinations # {}
       /\\ Effects # {}
       /\\ EffectDigests \\in [Effects -> STRING]
       /\\ ResourceUnits # {}
       /\\ \\A d \\in Dimensions : Budget[d] \\in Nat

T_TRUSTED == 0
T_UNTRUSTED == 1
T_MIXED == 2
A_VERIFIED == 0
A_MISSING == 1
A_INVALID == 2

VARIABLES free, reserved, unknown, settled, taint, previousTaint, attestation,
          admitted, stepUp, admissionAttestation, targetBy, destinationBy
vars == <<free, reserved, unknown, settled, taint, previousTaint, attestation,
          admitted, stepUp, admissionAttestation, targetBy, destinationBy>>

Init ==
  /\\ free = Budget
  /\\ reserved = [d \\in Dimensions |-> 0]
  /\\ unknown = [d \\in Dimensions |-> 0]
  /\\ settled = [d \\in Dimensions |-> 0]
  /\\ taint = T_TRUSTED
  /\\ previousTaint = T_TRUSTED
  /\\ attestation = A_VERIFIED
  /\\ admitted = {}
  /\\ stepUp = {}
  /\\ admissionAttestation = [e \\in Effects |-> A_VERIFIED]
  /\\ targetBy = [e \\in Effects |-> CHOOSE t \\in Targets : TRUE]
  /\\ destinationBy = [e \\in Effects |-> CHOOSE d \\in Destinations : TRUE]

MergeUntrusted ==
  /\\ taint = T_TRUSTED
  /\\ previousTaint' = taint
  /\\ taint' = T_UNTRUSTED
  /\\ UNCHANGED <<free, reserved, unknown, settled, attestation,
                 admitted, stepUp, admissionAttestation, targetBy, destinationBy>>

MergeTrustedAndUntrusted ==
  /\\ taint \\in {T_TRUSTED, T_UNTRUSTED}
  /\\ previousTaint' = taint
  /\\ taint' = T_MIXED
  /\\ UNCHANGED <<free, reserved, unknown, settled, attestation,
                 admitted, stepUp, admissionAttestation, targetBy, destinationBy>>

MarkAttestationMissing ==
  /\\ attestation = A_VERIFIED
  /\\ previousTaint' = taint
  /\\ attestation' = A_MISSING
  /\\ UNCHANGED <<free, reserved, unknown, settled, taint,
                 admitted, stepUp, admissionAttestation, targetBy, destinationBy>>

MarkAttestationInvalid ==
  /\\ previousTaint' = taint
  /\\ attestation' = A_INVALID
  /\\ UNCHANGED <<free, reserved, unknown, settled, taint,
                 admitted, stepUp, admissionAttestation, targetBy, destinationBy>>

StepUp(e, effectDigest, target, destination, footprint) ==
  /\\ e \\in Effects
  /\\ effectDigest = EffectDigests[e]
  /\\ target \\in Targets
  /\\ destination \\in Destinations
  /\\ footprint \\in [Dimensions -> ResourceUnits]
  /\\ previousTaint' = taint
  /\\ stepUp' = stepUp \\cup {<<e, MissionVersion, PolicyVersion,
       MissionContractDigest, ContextRoot, effectDigest, target,
       destination, OutcomeContractDigest, footprint>>}
  /\\ UNCHANGED <<free, reserved, unknown, settled, taint, attestation,
                 admitted, admissionAttestation, targetBy, destinationBy>>

Admit(e, footprint, tool, target, destination, effectDigest) ==
  /\\ e \\in Effects
  /\\ e \\notin admitted
  /\\ tool \\in Tools
  /\\ target \\in Targets
  /\\ destination \\in Destinations
  /\\ effectDigest = EffectDigests[e]
  /\\ ContextMissionVersion = MissionVersion
  /\\ ContextPolicyVersion = PolicyVersion
  /\\ attestation = A_VERIFIED
  /\\ (taint = T_TRUSTED \\/
      <<e, MissionVersion, PolicyVersion, MissionContractDigest,
        ContextRoot, effectDigest, target, destination,
        OutcomeContractDigest, footprint>> \\in stepUp)
  /\\ footprint[CountDimension] >= 1
  /\\ footprint \\in [Dimensions -> ResourceUnits]
  /\\ \\A d \\in Dimensions : footprint[d] <= free[d]
  /\\ previousTaint' = taint
  /\\ free' = [d \\in Dimensions |-> free[d] - footprint[d]]
  /\\ reserved' = [d \\in Dimensions |-> reserved[d] + footprint[d]]
  /\\ admitted' = admitted \\cup {e}
  /\\ admissionAttestation' = [admissionAttestation EXCEPT ![e] = attestation]
  /\\ targetBy' = [targetBy EXCEPT ![e] = target]
  /\\ destinationBy' = [destinationBy EXCEPT ![e] = destination]
  /\\ UNCHANGED <<unknown, settled, taint, attestation, stepUp>>

Next == MergeUntrusted \\/ MergeTrustedAndUntrusted \\/
        MarkAttestationMissing \\/ MarkAttestationInvalid \\/
        (\\E e \\in Effects : \\E target \\in Targets :
          \\E destination \\in Destinations :
            \\E f \\in [Dimensions -> ResourceUnits] : StepUp(e, EffectDigests[e], target, destination, f)) \\/
        (\\E e \\in Effects : \\E f \\in [Dimensions -> ResourceUnits] :
          \\E t \\in Tools : \\E target \\in Targets :
            \\E destination \\in Destinations : Admit(e, f, t, target, destination, EffectDigests[e]))

Conservation ==
  \\A d \\in Dimensions : free[d] + reserved[d] + unknown[d] + settled[d] = Budget[d]

NonNegative ==
  \\A d \\in Dimensions : free[d] \\in Nat /\\ reserved[d] \\in Nat /\\ unknown[d] \\in Nat /\\ settled[d] \\in Nat

AttestationIntegrityAtAdmission ==
  \\A e \\in admitted : admissionAttestation[e] = A_VERIFIED

TaintNeverDecreases == previousTaint <= taint

AllowlistAtAdmission ==
  \\A e \\in admitted : targetBy[e] \\in Targets /\\ destinationBy[e] \\in Destinations

ContextVersionAtAdmission ==
  \\A e \\in admitted : ContextMissionVersion = MissionVersion
                        /\\ ContextPolicyVersion = PolicyVersion

Spec == Init /\\ [][Next]_vars

THEOREM Spec => []Conservation
THEOREM Spec => []NonNegative
THEOREM Spec => []AttestationIntegrityAtAdmission
THEOREM Spec => []TaintNeverDecreases
THEOREM Spec => []AllowlistAtAdmission
THEOREM Spec => []ContextVersionAtAdmission

=======================================================================
