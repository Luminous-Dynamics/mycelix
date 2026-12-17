# OIRB v0.5 — Luminous Integration Map

## Current verified integration point

The current branch adds an opt-in SDK primitive under:

`mycelix-workspace/sdk/src/dkg/independence.rs`

It is exported from `mycelix-workspace/sdk/src/dkg/mod.rs`.

The legacy confidence calculation remains unchanged. The Knowledge README and SDK module documentation now distinguish heuristic ranking from provenance-qualified independence.

## Mycelix

### Near-term
- Implement a production `OriginVerifier` adapter using authenticated source records and canonical lineage references.
- Define an origin graph that distinguishes publisher, evidence author, underlying dataset, measurement, transformation, syndication and derivative artifact.
- Bind verifier authority and revocation to existing identity/author-binding rules.
- Implement `verify_upper_bound` so the cap proof is authenticated against the exact claim digest, numeric cap, evidence reference and lineage-coverage declaration; unverified or invalid bounds must remain non-operative.
- Add coordinator integration as an explicit second-stage gate; do not silently replace `get_truth` semantics.
- Add multi-agent sweettests for shared source, reposts, independent sources, revoked proofs, partial ancestry and conflicting origin assertions.

### Safety invariants
- A signed attestation authenticates an attester, not claim truth.
- Reputation and attestation volume do not establish independence.
- Unknown lineage produces `Indeterminate`, never fabricated certainty.
- Caller/author identity must be derived from authenticated Holochain context and signed action data, not client-supplied fields.
- The gate is a policy control, not a universal definition of truth.

## Symthaea

Symthaea should consume a typed evidence assessment and store it beside (not inside) the proposition itself:

- proposition / claim ID;
- evidence references, canonical-origin IDs and evidence relations (`supports`, `refutes`, `mixed`, `contextual`, `unclear`);
- lineage coverage;
- lower/upper independent-origin bounds;
- decision and policy version;
- uncertainty and counterevidence;
- state-transition and revalidation dependencies.

A claim's epistemic status must not be inferred from a cognitive/coherence/attention metric. Only independently verified supporting evidence contributes to a support threshold; counterevidence must remain separately addressable and cannot be averaged away. Those metrics may describe the system's processing state; they are not evidence for an external proposition.

When an origin is revoked or corrected, Symthaea should traverse the causal dependency graph and propose affected-state revalidation. Preserve independently supported claims and history.

## Symtropy

Symtropy should implement deterministic and adversarial evaluation:

- synthetic origin graphs with repost, translation, synthesis and common-dataset edges;
- hidden adversarial alias and source-collision tests;
- open-world ancestry with unbounded upper ranges;
- bounded evidence inventory controls;
- topology sweeps and correlated-source cascades;
- selective repair collateral-damage tests;
- resource and latency measurements.

A simulation result is a test result about the model, not a measurement of real-world truth.

## Protocol boundary

A shared cognitive state transaction should separate:

1. authenticated principal and authority;
2. purpose-bound consent and disclosure;
3. evidence and provenance assessment;
4. proposed belief/memory delta;
5. independent verification;
6. commit/defer/reject;
7. receipt and correction lineage.

No subsystem may collapse authorization, provenance and empirical truth into one confidence number.

## Standards alignment

- Map agent identity/delegation and lifecycle to OpenID Agent Auth work as it stabilizes.
- Map authorization decisions to AuthZEN patterns where appropriate.
- Use W3C PROV concepts for derivation and attribution.
- Use OpenTelemetry-style trace context for cross-agent/tool observability, while excluding private payloads by default.
- Treat all standards as evolving; version every adapter and profile.
