# Capability Assurance Implementation Roadmap

**Status:** proposed; gated by current credential-verification limitations.

## Stage 0 — Contract and risk baseline (this PR)

- Add versioned assessment-contract, evidence-manifest, challenge-request and non-issuable capability-envelope schemas.
- Add synthetic fixtures and a deterministic local validator that checks cross-document references, claim scope, criterion sufficiency and non-issuance.
- Document AI modes, evidence requirements, privacy boundaries and benchmark protocol.
- Record the existing credential verification and Proof of Learning limitations.
- No change to existing Holochain entry types or issuance behavior.

**Exit:** schemas and fixtures validate locally; reviewers approve threat model and claim boundaries.

## Stage 1 — Correct credential cryptographic binding

Before any high-assurance capability claim is issued:
- resolve the proof-format and verifier audit across Praxis and Mycelix Identity (issues #6902 and #6909);
- run the standards-library compatibility spike before selecting a W3C-compatible securing mechanism and shared implementation (issue #6912);
- keep Praxis's Rust runtime model authoritative; Python remains a schema/fixture helper until the native semantic model is implemented (issue #6913);
- canonicalize and bind all semantically relevant claims, contract version and evidence-manifest digest;
- validate issuer/assessor keys and scheme authority at the relevant time;
- implement full proof verification and credential status checks through one shared verifier boundary; unsupported or partially verified suites must not report valid;
- implement the scheme/assessment semantic decision model in Rust and cross-check it against the machine-readable schema fixtures;
- add tampering, field-substitution, replay, key-rotation, expiry, suspension and revocation tests;
- keep verification fail-closed until all required checks are implemented;
- do not label proof metadata E3 merely because proof-shaped fields are present.

**Exit:** independent verifier accepts valid fixtures and rejects every negative control; current existing credential records remain backward-compatible and explicitly lower-assurance where required.

## Stage 2 — Assessment contract integration

- Add contract version and digest to assessment creation and attempts.
- Freeze rubric, scenario-family, AI-policy and tool-permission versions per attempt.
- Record declared and observed tool conditions without treating missing telemetry as proof of misconduct.
- Define candidate notice, accommodations, interruption handling and appeals.
- Separate formative Proof of Learning from competency evidence.

**Exit:** an attempt can be replayed/audited against the exact contract that governed it.

## Stage 3 — Evidence manifest and decision engine

- Record criterion-level results and evidence references.
- Enforce non-compensatory critical gates.
- Distinguish insufficient evidence, invalid attempt and not demonstrated.
- Require qualified independent assessor attestations for high-assurance levels.
- Store private artifacts outside public DHT data; publish only minimized signed claims and status references.

**Exit:** negative-control tests show that omitted, mismatched or tampered evidence cannot produce an award.

## Stage 4 — Learner-authorized challenge flow

- Add purpose-specific request, consent, scope, attempt/time/cost limits and expiry.
- Require holder authorization before scheduling.
- Produce a new result linked to, but distinct from, the original credential.
- Ensure challenge failure does not automatically revoke the original credential.
- Add a decline path and an appeal route.

**Exit:** requester cannot access unrelated learning data; no challenge proceeds without consent.

## Stage 5 — Pilot and research validation

Start with the Linux systems-administration pilot blueprint (linux-admin-pilot-blueprint.md), then extend to cybersecurity. Build a pinned disposable lab, test deterministic resets and independent behavior validators (#6920). Run expert content review, cognitive interviews, accessibility pilot, calibration study, red-team study, held-out transfer and retention assessment, then prospective employer validation. Add a paired AI-augmented performance study (#6914) so independent competence and AI collaboration are separately measured.

Do not scale before the false-award, false-rejection, reliability, fairness and cost findings are acceptable with confidence intervals.

## Stage 6 — Federated recognition and industry interoperability

- Align achievement representation with Open Badges 3.0 / CLR 2.0 and W3C VC 2.0.
- Version O*NET and ESCO mappings.
- Allow qualified guilds, employers, training providers and professional bodies to attest within published scopes.
- Keep issuer authority, assessor authority and learner identity separate.
- Add external verification and credential portability tests.

## Change-control constraints

- No weakening of existing fail-closed verification to create a passing path.
- No automatic misconduct finding from AI detector output.
- No scalar trust score that masks a failed critical criterion.
- No public storage of private assessment evidence.
- No automatic credential revocation from a failed verifier challenge.
- No claim of ISO accreditation or standards conformance without an independent assessment.
- A queued, skipped or unavailable CI check is not a pass.
