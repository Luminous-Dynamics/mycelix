# LFIT-0007 — Mission-Grounded, Context-Aware Effect Control

**Date:** 2026-12-17  
**Status:** research/reference model; not a production implementation.

## Thesis

Identity and authorization answer who may call a tool. LFIT-0007 adds the missing contract between mission, evidence provenance and the full consequence of that tool invocation.

A state-changing effect must be:
1. within an independently approved mission envelope;
2. bound to a monotonic context-provenance root;
3. within independent, non-fungible resource ceilings;
4. supported by a complete or explicitly bounded downstream-effect graph;
5. admitted only once through LFIT-0006's durable effect journal; and
6. settled only from terminal provider evidence plus an independently observed postcondition.

## New paradigm shifts

- **Mission as a typed contract, not a prompt string.** A policy/human-approved mission maps to tools, effect classes, outcome constraints, lifetime and resource ceilings. Symthaea may propose the mapping; it cannot authorize itself. Semantic mission correctness is not claimed by this reference model.
- **Context provenance is part of authorization evidence.** Origin-taint and attestation-integrity are separate axes. Untrusted material remains tainted through summaries and embeddings; missing or invalid provenance evidence independently denies effect admission. A clean context requires an independently enforced reset boundary, not a paraphrase.
- **The unit of control is the consequence cone.** A provider call may trigger webhooks, functions, billing, downstream writes or physical actuation. Reserve the declared transitive footprint; unknown/unbounded state-mutating effect graphs fail closed.
- **Budgets are vectors, not one scalar.** Money, compute, egress, records, privacy and actuation remain in native dimensions. No arbitrary conversion or cross-dimension netting is allowed. Every invocation, including reads, consumes a mandatory budgeted effect-count unit.
- **Destinations are explicit.** The tool server and the data destination are different trust boundaries; a read from an approved database does not imply authority to send the result to an arbitrary recipient.
- **Compensation is a new effect, not historical erasure.** Corrections, refunds, compensating transactions and messages get new effect IDs and authority. The original record remains immutable.

## Relation to standards and platforms

This tranche composes rather than replaces:
- WIMSE AIMS and workload credentials for agent identity and authorization;
- WIMSE Agent Delegation Chain for attenuated authority;
- WIMSE Context Taint Isolation work as a developing provenance profile;
- OAuth transaction tokens for transaction-scoped delegation;
- MCP/A2A transports for tool and agent communication;
- SPIFFE for workload identity;
- cloud agent identity/gateway products for credential and network/policy enforcement;
- LFIT-0006 for one-use effect admission, provider semantics and reservations.

These IETF agent-specific documents are Internet-Drafts, not adopted standards. This project must not represent them as ratified.

## Contents

- `ARCHITECTURE.md` — model, invariants and trust boundaries.
- `SOTA-AND-GAP-ANALYSIS.md` — standards/industry comparison.
- `MISSION-AND-CONTEXT-CONTRACT.md` — machine-checkable mission and context profile.
- `CONSEQUENCE-ENVELOPE.md` — multidimensional budgets and effect graph closure.
- `SOURCE-INTEGRATION-AUDIT.md` — reuse of Mycelix SDK provenance, Prism Reflex and DP accounting; known limits.
- `BENCHMARKS-v0.7.json` — hard gates, baselines and targets.
- `model.py` — mission/effect reference model with lifetime, digest and vector-budget checks.
- `context_inventory.py` — deterministic collector-side active-context DAG inventory, opaque source-origin references, explicit inventory completeness and origin-taint propagation.
- `tests/test_model.py` and `tests/test_context_inventory.py` — unit, adversarial and randomized tests.
- `RUST-INTEGRATION-PLAN.md` — direct integration plan for existing Mycelix/Xenia/Platform subsystems.
- `KNOWN-COUNTEREXAMPLES.md` and `MODEL-RESULTS.md` — documented limits and measured local results.
- `execution-status.json` — precise local/CI/formal/tooling claim boundary.
- `fixtures/` — valid and missing-attestation envelopes, mission/effect and step-up fixtures.
- `formal/` — TLA+ sketch with the canonical source/config paths and context/mission version binding.

The local reference suite has 77 tests and includes a 50,000-effect randomized vector-conservation trajectory. Verified context roots bind exact mission and policy versions, and stale context versions are denied. Verified contexts in the model can only be constructed through a complete active-context inventory and root, bound to the exact active mission and policy versions. The full suite passed under 20 distinct Python hash seeds. No cryptographic, Rust, model-checking, HSM or live provider claim is made from these local tests.

## GitHub review

The specification tranche is published as [draft PR #6987](https://github.com/Luminous-Dynamics/mycelix/pull/6987) on `research/lfit-0007-mission-context-effects`. It is open, unmerged and documentation/specification only. The branch is six commits ahead of main, zero behind, with 19 files changed. Mycelix CI run #17353 completed with conclusion `skipped`; no combined status checks were reported. That is not a pass. The executable Python reference model, collector and unit tests are included in this local research pack, not in the documentation-only PR.
