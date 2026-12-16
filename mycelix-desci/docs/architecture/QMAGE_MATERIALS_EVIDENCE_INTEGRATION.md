# Q-MAGE Materials Evidence Integration

**Status:** integration contract; no new scientific event log, trust score, or event-code change.  
**Date:** 2026-12-16.

## Canonical owner

Q-MAGE outputs should reuse the active Mycelix-DeSci scientific event kernel under `mycelix-desci/src/core/`. Its canonical model already separates `ResearchObject`, `AtomicClaim`, content-addressed `EvidenceArtifact`, typed `Attestation`, deterministic `ClaimProjection`, versioned `EvidenceAssessment`, and receipt-time authority evidence.

The separate archived `Luminous-Dynamics/mycelix-desci` repository is not the integration target. This document and profile live in the active `Luminous-Dynamics/mycelix` monorepo under `mycelix-desci/`.

## Mapping

- A Q-MAGE campaign or material family is a `ResearchObject`.
- Each proposition is an `AtomicClaim` with composition, phase, temperature, pressure, defect, magnetic, and model scope made explicit.
- The Q-MAGE v0.1 manifest, structure files, calculation inputs/outputs, force constants, q-star records, mode representations, fitted energy surfaces, uncertainty records, and experiment files are existing `EvidenceArtifact` records.
- Computational reproduction, independent replication, review, critique, correction, and withdrawal use existing attestation and event types.
- The Mycelix authority receipt binds the actor, signing key, organization, role, authorization decision, and exact credential-registry revision at acceptance.

Do not put large scientific data into the event stream. Store them in the declared immutable archive/content store and attach hashes and stable locators. The Q-MAGE manifest carries SHA-256 checksums for profile-local artifacts. The outer Mycelix `EvidenceArtifact.content_hash` remains BLAKE3 as defined by the core protocol.

## Critical distinction

A successful signature, content hash, authority receipt, peer review, or governance decision proves attribution, integrity, authorization, or recorded procedure. It does not prove a physical claim. A DFT result is a calculation under a declared approximation. An MLIP result is a model prediction. A computational reproduction is not an independent laboratory replication. An observed spectrum is not automatically a phase assignment. Preserve inconclusive, counterevidence, and correction events.

## Explicit technical boundary

The first Q-MAGE profile does not modify the canonical scientific-event codec and does not add a new event payload. It is a versioned domain manifest attached as a normal `EvidenceArtifact`. This avoids an unreviewed schema migration and keeps Mycelix's authority and event semantics stable.

See [Q-MAGE profile v0.1](../../research/qmage/v0.1/README.md) and its [benchmark protocol](../../research/qmage/v0.1/BENCHMARK_PROTOCOL.md).
