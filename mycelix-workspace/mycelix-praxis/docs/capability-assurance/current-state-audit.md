# Praxis Capability Assurance — Current-State Audit

**Audit basis:** public Mycelix main branch inspected 2026-12-16  
**Branch reviewed:** main at 85e00d2a225169e878032b14357f43b723dd4657  
**Scope:** source-level inspection, not a fresh local build or external security audit.

## Findings requiring action

### CA-001 — Credential verification is intentionally fail-closed

File: zomes/credential_zome/coordinator/src/lib.rs  
Symbols: issue_credential, verify_credential, credential_signing_payload

The coordinator's verify_credential currently returns is_valid: false with a note that signature and revocation checks are not implemented. This is the correct fail-closed behavior; do not weaken it to return success.

The issuance path nevertheless creates a credential with proof fields and sets epistemic_empirical: Some(3) (described in code as cryptographic). This field must not be interpreted as an assurance result when the verifier cannot verify the proof or status.

**Required before high-assurance issuance:**
- Verify the proof using the declared W3C securing mechanism and trusted verification method.
- Verify that the key was authorized for the issuer and scheme at issuance time.
- Verify credential status, including suspension and revocation semantics.
- Reject malformed, unsupported, expired, replayed or incorrectly bound proof material.
- Ensure the signature covers the complete semantically relevant credential, including competency claims, assessment-contract digest, evidence-manifest digest, criterion results, limitations and status-related references.
- Define canonicalization and domain separation using a standards-supported proof format. Do not extend the ad-hoc delimiter-concatenated signing tuple as a substitute for a VC securing mechanism.
- Add independent positive, negative, tampering, substitution, replay, key-rotation and status-list tests.

Existing course-completion credentials must not silently become capability credentials. Use a new credential type/version or explicit migration.

### CA-002 — Signed payload does not bind the full achievement claim

credential_signing_payload currently constructs a byte string from issuer, subject, course ID, credential types and issuance date. The credential structure also contains score, score band, rubric, proof, status and industry mappings. The payload function does not bind a capability contract or evidence manifest.

A verifier must not accept a credential where an attacker can alter an unsigned competency, score, rubric or evidence reference while retaining a valid signature over a different tuple.

**Required invariant:** changing any field that changes the meaning, authority, scope or status of a capability claim must invalidate the proof or be explicitly outside the signed claim.

### CA-003 — Existing Proof of Learning must remain formative

File: crates/praxis-core/src/proof_of_learning.rs  
Symbols: PoLComponents::composite_score, PoLComponents::meets_minimum, LearningEvidence

The current model includes learning trajectory, error-pattern authenticity, retention, transfer, contribution and consistency. It calculates a weighted composite and includes an error-authenticity minimum.

These are hypotheses or learning signals, not reliable proof of authorship, identity or misconduct. Natural variation in mistakes, recall, time, language, disability, prior knowledge and learning style can make such signals misleading. They can also be gamed.

**Required policy:**
- Keep these signals, if useful, for optional formative recommendations only.
- Do not use error_authenticity, time-on-task, forgetting curves or activity volume as misconduct evidence or as a standalone credential gate.
- Do not infer that a named learner authored an artifact from a learning trajectory.
- Validate predictive utility and subgroup impact before using any learning analytics in a consequential decision.
- Keep transfer performance as direct observed evidence only when an actual transfer task was administered and scored.

The term “Proof of Learning” must not imply cryptographic proof or person-work attribution.

### CA-004 — Assessment contracts need versioned tool and AI conditions

Existing assessment and result structures contain assessment types, rubric criteria and result records. The proposed Capability Assurance contract adds explicit:
- AI-use mode;
- per-tool permissions and rationale;
- identity-binding method;
- execution controls;
- assessor independence;
- scenario-family and competency versions;
- accommodations and appeal route;
- non-compensatory critical gates.

Do not infer AI use from prose style, code style or detector score. A process log is provenance about recorded events, not conclusive authorship evidence.

### CA-005 — Issuer and assessor authority must be separate from learner identity

The existence of a Mycelix agent key or signed record does not establish that the agent is an accredited assessor or an authorized issuer for a particular certification scheme.

Before a capability credential can be issued, independently check:
- issuer authority for this scheme and claim scope;
- assessor qualification and independence;
- separation of author, assessor and issuer roles where the scheme requires it;
- authority validity at assessment and issuance times;
- conflicts of interest, suspension and appeal state.

### CA-006 — Avoid public evidence leakage

Holochain/DHT replication must not be treated as a private evidence store. Raw submissions, identity documents, biometric material, recordings, accommodation details, private prompts and detailed learning histories must remain in access-controlled storage.

Use signed digests and learner-controlled, purpose-limited disclosure for verification. A digest can support integrity checking but does not itself make the underlying evidence truthful or valid.

## Repository and execution observations

- The monorepo root identifies mycelix-workspace/mycelix-praxis/ as the workspace integration copy. Individual files in the root mycelix-praxis/ copy have matching SHAs for the files inspected, but the two directory trees are not identical. This proposal changes only the workspace-integrated path; do not assume the two trees are synchronized.
- The monorepo root README describes Praxis as live but warns that source at the inspected HEAD does not compile and that the live site is served from a pinned IPFS snapshot. This was not independently reproduced in this document; it is a repository-maintained status statement that must be rechecked against current CI and deployment.
- GitHub checks on the inspected base commit include failures; they are not evidence of a clean baseline. This documentation/schema PR must not be presented as resolving those failures.
- No fresh full Praxis Rust/Holochain build, sweettest, browser E2E, credential cryptographic verification or external assessment study was run as part of this audit.

## Gate

Until CA-001, CA-002 and CA-005 are resolved and verified, the new assurance schemas are design contracts only. The safe operational result is “not yet eligible for high-assurance capability issuance,” not a lower-quality signature or an optimistic verification status.


### CA-007 — Shared Mycelix Identity VC verifier is not a drop-in high-assurance verifier

File: \`mycelix-workspace/mycelix-identity/zomes/verifiable_credential/coordinator/src/lib.rs\`  
Related issue: #6909

The shared Identity VC coordinator is useful prior art for the W3C VC entry model, issuer links, status checks and Ed25519 key operations. It must not yet be treated as the high-assurance Praxis verification boundary.

The current \`AlgorithmId::Ed25519.cryptosuite()\` identifies the proof suite as \`eddsa-rdfc-2022\`. However, \`compute_credential_hash\` constructs a custom sequence from credential ID, issuer DID, subject DID, valid-from, serialized claims and schema ID, then hashes it using BLAKE2b-256. It does not implement the W3C Data Integrity EdDSA v1.0 transformation for \`eddsa-rdfc-2022\`, which requires RDF Dataset Canonicalization and the specified SHA-256 proof-configuration/document hashing process. A matching cryptosuite label does not make a custom hash conformant.

The current hash also omits semantically relevant properties including credential type, validity end, credential status, contexts, full schema reference and proof configuration. The verifier should not treat mutation of those unsigned fields as harmless.

Algorithm dispatch also needs a fail-closed verification state:
- pure ML-DSA/SLH-DSA branches currently check expected signature length rather than executing cryptographic verification in the coordinator;
- the hybrid path verifies the Ed25519 component but leaves the PQC component to off-chain verification;
- the caller can interpret the returned boolean as full signature success;
- the returned \`checks_passed\` list is static and can name checks that also appear in the errors list.

A pure structural check or partial hybrid verification must never be reported as full cryptographic verification or satisfy high-assurance credential policy.

**Required boundary:** use a single versioned, interoperable proof-verification implementation across Praxis and Identity. It must bind the complete semantic credential and proof configuration; check the authorized verification method and proof purpose; perform every required algorithm component; verify issuer and assessor authority; and check current credential status. Model full verification, partial verification, unsupported suites, invalid proofs, unknown authority, unknown status and operational errors as distinct outcomes. Only a fully verified result with satisfied authority, time and status policy can proceed to high-assurance capability adjudication.

Do not reuse the Identity verifier as-is, weaken Praxis's fail-closed verifier, or label a custom payload hash as W3C Data Integrity.
