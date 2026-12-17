# RFC: AI Transition and Sovereign Resilience Observatory

**Status:** Draft research integration proposal; documentation-only; no runtime behavior change  
**Date:** 2026-12-16  
**Target:** Mycelix Economic Framework and Attribution ecosystem

## Summary

This RFC proposes a research integration between the Mycelix Economic Framework and an external, reproducible AI Transition & Sovereign Resilience Observatory. The Observatory studies how AI capability, adoption, workflow redesign, ownership, infrastructure dependencies and institutional adjustment interact. Mycelix remains the authority, provenance, consent, evidence and governance substrate; it does not become a central macroeconomic forecaster or policy authority.

The existing Mycelix Economic Framework describes economics as coordination rather than extraction and already draws on regenerative economics, commons governance, cooperation and behavioral economics. The proposed work adds a measurement and stress-testing interface for a specific transition: productive capacity increasingly mediated by AI and automated infrastructure.

## Research questions

1. Which AI-enabled workflow changes produce verified, quality-adjusted net productivity after review, rework, integration, training, security, maintenance and other complementary costs?
2. Who captures the resulting value: workers, domestic firms, foreign-owned affiliates, infrastructure providers, households or public revenues?
3. Can essential services continue when multiple nominally distinct providers share upstream models, cloud regions, identity, key-management, data, network, update or compute dependencies?
4. Do workers, firms, infrastructure and public institutions have enough adjustment capacity to adapt within the relevant transition window?
5. Which economic and governance arrangements remain viable across multiple plausible technological futures without compromising rights or essential services?

## Proposed subsystem boundaries

- **Symthaea:** hypothesis generation, mechanism discovery, scenario exploration and identification of missing variables. It cannot authorize its own hypotheses or policy action.
- **Symtropy / reviewed external simulation tools:** deterministic allocation, economic accounting, causal stress experiments, sensitivity analysis and reproducible numerical evidence. Results remain model outputs, not observed facts.
- **Mycelix:** authority, consent, evidence provenance, attestations, reviewer identity, governance decisions, revocation and accountability.
- **Sol-Atlas:** spatial infrastructure, compute, energy, water, transport and regional dependency evidence.

The assurance chain is: Intent → Authority → Evidence → Hypothesis → Execution → Independent verification → Qualified result → Human decision.

## Evidence and measurement principles

- Preserve source, release vintage, unit, frequency, perimeter, valuation basis, scope and revision history for every critical input.
- Distinguish task-level capability from organizational adoption and realized economic outcomes.
- Keep native units separate. Payment transactions, fraud checks, worker transitions, megawatts and compute-hours must not be added into a synthetic total.
- Separate production location, controlling-parent location, primary-income receipt, tax incidence and beneficial ownership.
- Unknown or stale dependency evidence must not be treated as independence or capacity.
- Report uncertainty, model disagreement, negative controls and abstention. No composite resilience score should hide critical rights or service failures.
- Do not claim AI caused macroeconomic or employment changes from simple before/after comparisons.

## Integration with existing Mycelix

The existing Mycelix Attribution hApp already supports dependency identities, usage receipts, usage attestations and reciprocity pledges. The existing Economic Framework provides a conceptual home for value creation, exchange and distribution. This RFC proposes typed extensions only after schema, privacy and governance review; it does not redefine existing entries or alter currency/economic policy.

A companion design describes service-level dependency profiles, capacity attestations, fallback-route evidence and failover-exercise receipts. Exact supplier topology, contracts, capacity ceilings, security configuration and recovery runbooks must not be placed in plaintext on a broadly replicated public DHT.

## Initial research milestone

Use synthetic test fixtures to compare a transparent priority-ordered greedy portfolio allocator against a small-instance max-min linear-programming challenger. A constructed adversarial fixture shows why nominal provider diversity can be insufficient: two services can have separate routes yet still fail under a shared upstream dependency; a second fixture shows greedy route ordering can starve a service despite a feasible alternative allocation.

This is a mechanics demonstration only. It does not evaluate any real provider, government, bank or South African institution, and it does not establish superiority over an industry system.

## Acceptance gates before runtime integration

1. Exact source-data and dependency-provenance contracts.
2. Privacy and threat-model review for every field written to shared DHTs.
3. Typed schemas with expiry, revocation, supersession and evidence scope.
4. Independent verification of high-impact capacity, portability and failover claims.
5. Multi-agent Holochain integration tests; unit tests alone do not qualify DHT validation behavior.
6. Independent replication of numerical results.
7. Human authority for service criticality, priorities and policy decisions.
8. Explicit status distinction between implemented, CI-pending, field-tested and empirically validated.

## Non-goals

- No universal AI collapse forecast.
- No centralized sovereignty/resilience score.
- No AI authority to set public priorities or execute policy.
- No public disclosure of sensitive supplier or infrastructure topology.
- No claim that the Observatory or proposed records are already integrated into Mycelix.
- No change to existing Mycelix Attribution or Economic Framework runtime semantics in this RFC.
