# Capability Assurance for Praxis

**Status:** research specification / proposed integration  
**Version:** 0.1.0-draft  
**Last reviewed:** 2026-12-16

## Purpose

Praxis should distinguish learning completion, demonstrated competence, and personnel certification. A learner may complete a course without demonstrating independent performance; a practical assessment may demonstrate a bounded capability without establishing broad professional competence. The data model must preserve these distinctions.

Capability Assurance is a layer over the existing Praxis learning, assessment, credential, and Mycelix identity infrastructure. It is not a replacement credential platform and does not claim ISO/IEC 17024 conformity.

## Core design rule

A credential is a scoped, falsifiable claim supported by evidence and a declared assessment process. It is not a scalar score, an assertion that a person is generally capable, or proof that a particular person authored every artifact.

A defensible capability claim binds at least:

1. competency definition and version;
2. assessment contract, criterion-level rubric and scenario-family versions;
3. task-specific AI and tool permissions;
4. candidate identity-binding method and its assurance limits;
5. criterion-level results and non-compensatory critical gates;
6. evidence manifest digest and private evidence references;
7. assessor identity, role, independence and attestation;
8. issuer/scheme authority and applicable scope;
9. limitations, untested contexts, status and appeal route.

## Architecture

- **Praxis** owns curriculum, assessment contracts, scenario generation, observation, rubric scoring, learning feedback and capability-claim composition.
- **Mycelix Identity** supplies identity and issuer/assessor authority references. Identity proof establishes who participated in a bounded event; it does not establish competence.
- **Mycelix provenance / Holochain** records signed, append-only attestations and status events. Private evidence and personal learning records must not be published to a shared DHT.
- **Craft** may map verified claims to guild or role requirements. A mapping is an interpretation, not a new proof of competence.
- **Symthaea** may recommend learning material or select an assessment challenge. It cannot authorize itself, assess itself or issue a credential.
- **Symtropy** may supply reproducible simulation and benchmark evidence. A simulation result is not observed candidate performance unless a separate assessment actually observes the candidate.

## Three distinct assessment modes

- **open_intelligence**: AI and other tools are permitted. Assess the intended learning outcome, tool judgment, verification and attribution where relevant.
- **ai_collaboration**: AI use is part of the competency. Assess workflow design, output critique, validation, error handling and accountable decisions.
- **independent_demonstration**: a bounded part of the task requires independent performance. Restrict only tools that would replace the competency being measured; retain reasonable accessibility supports and equivalent accommodations.

The mode and every tool permission must be declared before the attempt. AI detector output is never sufficient evidence for an adverse decision.

## Capability envelopes: claims with operating boundaries

The capability envelope is the portable summary of what a particular assessment actually demonstrated. It binds selected competency claims to the exact assessment contract, evidence manifest, criterion set, operating context, tool policy, assessor reference, validity window and known limitations.

It is not a generic badge and must not imply that capability transfers to untested environments. For example, demonstrating Linux service recovery in a controlled lab does not automatically establish enterprise fleet administration, cloud incident command or Kubernetes operations.

The current v1 envelope schema is deliberately non-issuable: issuer authority is marked unverified and issuance state is fixed to `not_issued`. The envelope is an auditable adjudication packet, not a W3C Verifiable Credential or cryptographic proof. A later issuer adapter may map the approved profile into W3C VC 2.0 only after the shared verification boundary is production-ready.

The envelope should minimize public disclosure. Verifiers receive the specific claim, scope and assurance summary; raw artifacts remain in private evidence custody and are shared only through purpose-limited, holder-authorized disclosure.

See [capability-envelope.md](capability-envelope.md).

## Assurance is a vector, not a grade

Record independently:

- identity assurance;
- execution control / observability;
- assessor independence;
- evidence triangulation and transfer coverage.

Do not average these dimensions. A high identity assurance does not compensate for weak assessment validity; a highly controlled exam does not make an unqualified assessor independent.

## Decision states

Use explicit outcomes: **demonstrated**, **partially_demonstrated**, **not_demonstrated**, **insufficient_evidence**, and **invalidated**. Distinguish a valid failure to demonstrate a competency from an invalid or compromised attempt. Offer notice, human review and appeal.

Critical safety criteria are non-compensatory. A learner cannot offset a failed safety gate with points from easier criteria.

## Privacy and learner agency

- Keep raw work, recordings, telemetry, identity documents and detailed learning histories in access-controlled private storage.
- Put only the minimum signed claim, status and integrity commitments in public or shared infrastructure.
- Use learner-authorized, purpose-limited disclosure.
- A verifier challenge creates a new assessment result. It does not automatically revoke the original credential.
- Never require unpaid, repeated or unlimited challenge work as a condition of access to an opportunity.
- Retention, deletion, correction and appeal rules must be visible before evidence is collected.

## Native Rust adjudication boundary

The v1 assessment contract, evidence manifest, holder-authorized challenge request, and non-issuable capability envelope now have typed models in the existing `crates/praxis-core/src/capability_assurance.rs` module. The module validates cross-document references, rubric and scenario coverage, identity/execution requirements, assessor independence declarations, evidence triangulation, challenge consent and safeguards, and non-compensatory critical criteria. Each envelope claim is checked against its competency's required criteria, exact evidence artifacts, complete taxonomy mapping/review provenance, the evidence manifest's exact environment/runtime binding, and the source contract's unique, non-empty performance-condition set. Evidence manifests also bind each attempt to its runtime profile, environment and blueprint digest references, task version, and tool-policy version.

Adjudication reports a performance outcome separately from issuance readiness. Identity, execution, assessor and evidence coverage remain a vector; they are never averaged into a trust score. Infrastructure failure or integrity compromise invalidates an attempt without grading the learner. Unknown attempt validity yields insufficient evidence. Formative Proof of Learning signals are not accepted as adjudication inputs.

The module always returns `credential_issuance_permitted: false`. Proof verification, issuer/assessor authority verification, credential status checking and a production issuer adapter remain external blockers. The Rust code is a native library boundary and is not yet wired into the Holochain zomes or production issuance path.

A separate `crates/praxis-core/src/attempt_receipt.rs` module defines a host-supervisor-signed attempt receipt. It validates the fixed offline-pilot launch policy, strict lifecycle ordering, attempt nonce, event digest chain, producer/capture-method pairs and evidence capture phases; it can recompute artifact SHA-256 from supplied bytes and verify Ed25519 signatures against a caller-supplied trusted key. Its preferred `verify_integrity` API requires both signature verification and an exact artifact-byte bundle. The contract-aware `verify_against_manifest` API requires the source assessment contract, validates the Evidence Manifest, binds the exact attempt/environment, and requires one `EnvironmentRecord` receipt reference in `IndependentCustodian` storage with a digest over the exact serialized signed receipt. An invalidated receipt can bind only to an invalidated/insufficient-evidence manifest with no criterion-level grades. The native-only `praxis-attempt-receipt-verify` CLI accepts an explicit verifier key ID/public key and explicit artifact-ID-to-file mappings; it does not carry its own trust registry. Its JSON schema is checked in CI and its native tests cover replay, tampering, lifecycle, policy, launch topology, artifact-byte, custody and manifest-binding negative controls. This authenticates a bounded receipt payload under a selected key; it does not create a host supervisor, attest the guest kernel, prove candidate authorship, establish supervisor authority or change the issuance hold. The binding method is not yet wired into a durable capture pipeline or Holochain coordinator. See `host-observation-protocol.md` for the implementation boundary and remaining work.

The repository's existing credential coordinator deliberately fails verification closed because signature and revocation verification are incomplete. Do not treat existing credentials or this draft as high-assurance capability certifications until the blockers in current-state-audit.md are resolved.

## Contents

- Current-state audit: current-state-audit.md
- AI assessment policy: ai-assessment-policy.md
- Benchmark protocol: benchmark-protocol.md
- Linux systems-administration pilot blueprint: linux-admin-pilot-blueprint.md
- Standards and industry comparison: standards-and-industry.md
- Implementation roadmap: implementation-roadmap.md
- Machine-readable contracts: schemas/capability-assurance/ (assessment contract, evidence manifest, challenge request, non-issuable capability envelope and attempt receipt)
- Positive and negative fixtures: examples/capability-assurance/
- Native Rust contract and adjudicator: crates/praxis-core/src/capability_assurance.rs
- Native Rust signed-attempt verifier: crates/praxis-core/src/attempt_receipt.rs; CLI: crates/praxis-core/src/bin/attempt_receipt_verify.rs
- Local Python schema/fixture cross-check: scripts/validate_capability_assurance.py
- Host observation and attempt receipts: host-observation-protocol.md (receipt schema, native Rust verifier and unsigned CI-only production QEMU smoke supervisor implemented; durable signed attempt capture and assessor custody remain outstanding)
