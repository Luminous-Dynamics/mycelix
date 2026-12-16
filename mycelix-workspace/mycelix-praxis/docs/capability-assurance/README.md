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

## Current implementation boundary

This directory defines a proposed contract and validation fixtures. It does not wire the contracts into the current Holochain zomes, change existing credential entries, perform cryptographic VC verification, accredit an issuer, or establish empirical assessment validity.

The repository's existing credential coordinator deliberately fails verification closed because signature and revocation verification are incomplete. Do not treat existing credentials or this draft as high-assurance capability certifications until the blockers in current-state-audit.md are resolved.

## Contents

- Current-state audit: current-state-audit.md
- AI assessment policy: ai-assessment-policy.md
- Benchmark protocol: benchmark-protocol.md
- Standards and industry comparison: standards-and-industry.md
- Implementation roadmap: implementation-roadmap.md
- Machine-readable contracts: schemas/capability-assurance/
- Positive and negative fixtures: examples/capability-assurance/
- Local validator: scripts/validate_capability_assurance.py
