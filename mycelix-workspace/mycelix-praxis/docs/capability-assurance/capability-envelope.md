# Capability Envelope v1 — draft profile

**Status:** research contract / non-issuable fixture  
**Schema:** `schemas/capability-assurance/capability-envelope.v1.schema.json`

## Purpose

A Capability Envelope is a compact, inspectable summary of a bounded competency claim. It connects the assessment contract, criterion-level result and evidence manifest to a statement that a verifier can understand without receiving raw learner evidence.

It is not a W3C Verifiable Credential, proof, accreditation decision, identity assertion or live authorization. The current v1 profile deliberately fixes issuer authority to `unverified` and issuance state to `not_issued`.

## Assurance-case structure

Each competency claim carries a short argument explaining why its criterion results and evidence support the claim in the stated context. It also records explicit assumptions and defeaters: conditions that would undermine the reasoning or require review. A defeater is not an automatic revocation event; it is a reason to gather evidence, investigate and apply the published review process.

This follows the structure of assurance cases described in ISO/IEC/IEEE 15026-2:2022: a supported claim, evidence and a report/context. The standard describes structure and terminology; it does not guarantee that the actual argument is valid or that the evidence is true. Praxis must independently assess argument quality and evidence relevance.

## Envelope contents

1. **Claim and argument:** competency ID, bounded claim statement, exact required criterion IDs, an explanation connecting results to the claim, explicit assumptions and defeaters.
2. **Operating scope:** task context, execution environment, permitted AI mode and operating constraints.
3. **Boundaries:** exclusions and untested contexts. A Linux lab recovery result must not silently imply production fleet or cloud disaster-recovery competence.
4. **Source references:** assessment contract ID/version/digest and evidence manifest ID/attempt/digest.
5. **Assurance vector:** identity, execution, assessor and evidence coverage remain separate; no scalar trust score is produced.
6. **Authority:** issuer, scheme and authority reference are declared separately from whether that authority has actually been verified.
7. **Validity and review:** assessment time, validity interval, reassessment triggers and appeal route.
8. **Privacy:** raw evidence is excluded. Disclosure remains holder-authorized and purpose-limited.
9. **Issuance hold:** the sample is non-issuable until proof verification, issuer/assessor authority and credential status have passed an independent verification process.
10. **Evidence traceability:** each claim's evidence artifact IDs must equal the union of the evidence references for the criteria supporting that claim.

## Composition invariants

- Every claimed competency must exist in the assessment contract.
- The envelope must name all and only the claim's required rubric criteria.
- Each claimed criterion must be demonstrated at or above its criterion-specific minimum.
- A failed critical gate cannot be compensated by another criterion.
- Contract ID/version/digest and manifest ID/attempt/digest must match the underlying documents.
- Identity, execution, assessor and evidence summaries must match the manifest.
- Unknown or unverified authority is not authority.
- Assumptions and defeaters are visible to reviewers; neither a hash nor a prose argument independently proves evidence truth or logical sufficiency.
- Missing, stale, unsupported or contradictory data produces an issuance hold or abstention, not an inferred pass.
- The envelope may expose a claim and limitations, but raw artifacts stay in private evidence custody.

## Data flow

`Assessment contract → observed attempt → evidence manifest → human adjudication → capability envelope → standards-conformant VC adapter`

The last step is blocked until the shared Mycelix verification boundary is demonstrably conformant and all issuer, assessor, proof and status checks are implemented. See issues #6909, #6912, #6913 and #6919.

## Fixture warning

The sample contains synthetic IDs, dates and digest placeholders. It demonstrates reference and scope structure only. It is not a real assessment, valid cryptographic proof, verified issuer authority, accredited scheme or issued credential.
