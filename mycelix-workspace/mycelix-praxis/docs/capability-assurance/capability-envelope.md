# Capability Envelope v1 — draft profile

**Status:** research contract / non-issuable fixture  
**Schema:** `schemas/capability-assurance/capability-envelope.v1.schema.json`

## Purpose

A Capability Envelope is a compact, inspectable summary of a bounded competency claim. It connects the assessment contract, criterion-level result and evidence manifest to a statement that a verifier can understand without receiving raw learner evidence.

It is not a W3C Verifiable Credential, proof, accreditation decision, identity assertion or live authorization. The current v1 profile deliberately fixes issuer authority to `unverified` and issuance state to `not_issued`.

## Envelope contents

1. **Claim:** competency ID, claim statement and the exact required criterion IDs supporting it.
2. **Operating scope:** task context, execution environment, permitted AI mode and operating constraints.
3. **Boundaries:** exclusions and untested contexts. A Linux lab recovery result must not silently imply production fleet or cloud disaster-recovery competence.
4. **Source references:** assessment contract ID/version/digest and evidence manifest ID/attempt/digest.
5. **Assurance vector:** identity, execution, assessor and evidence coverage remain separate; no scalar trust score is produced.
6. **Authority:** issuer, scheme and authority reference are declared separately from whether that authority has actually been verified.
7. **Validity and review:** assessment time, validity interval, reassessment triggers and appeal route.
8. **Privacy:** raw evidence is excluded. Disclosure remains holder-authorized and purpose-limited.
9. **Issuance hold:** the sample is non-issuable until proof verification, issuer/assessor authority and credential status have passed an independent verification process.

## Composition invariants

- Every claimed competency must exist in the assessment contract.
- The envelope must name all and only the claim's required rubric criteria.
- Each claimed criterion must be demonstrated at or above its criterion-specific minimum.
- A failed critical gate cannot be compensated by another criterion.
- Contract ID/version/digest and manifest ID/attempt/digest must match the underlying documents.
- Identity, execution, assessor and evidence summaries must match the manifest.
- Unknown or unverified authority is not authority.
- Missing, stale, unsupported or contradictory data produces an issuance hold or abstention, not an inferred pass.
- The envelope may expose a claim and limitations, but raw artifacts stay in private evidence custody.

## Data flow

`Assessment contract → observed attempt → evidence manifest → human adjudication → capability envelope → standards-conformant VC adapter`

The last step is blocked until the shared Mycelix verification boundary is demonstrably conformant and all issuer, assessor, proof and status checks are implemented. See issues #6909, #6912, #6913 and #6919.

## Fixture warning

The sample contains synthetic IDs, dates and digest placeholders. It demonstrates reference and scope structure only. It is not a real assessment, valid cryptographic proof, verified issuer authority, accredited scheme or issued credential.
