# Civilization Capability Atlas — cross-project research index

**Status:** Research and integration map v0.2 — no new canonical engine or schema  
**Date:** 2026-12-18

> **Critical architecture correction:** Luminous already has the Humanity/AI Bootstrap Atlas (HABA), CIV-BOOT, Humanity Atlas run contracts, CityMaker, Civilization Twin, Civic Resilience, LISE Global Water and multiple domain-specific capability owners. This work must not create a parallel capability ontology, evidence ledger, city twin, simulator, water schema or qualification engine. CCA is a cross-project research index, owner map and integration/benchmark gap register over those programmes.

## 1. Purpose

The CCA helps researchers, engineers and communities answer:

- Which existing Luminous programme owns a capability or domain?
- Which exact source contract, schema, model, simulator or evaluator is authoritative?
- What is the current evidence and maturity state?
- What does the evidence establish, and what does it not establish?
- Which cross-domain interfaces, scope bindings and outcome links remain missing?
- Which external standards, industry tools and datasets should be compared?
- What is the smallest integration experiment that produces useful evidence?

The semantic capability layer is already proposed by the Humanity/AI Bootstrap Atlas in Sol-Atlas [#17](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/17) and its deterministic vertical-slice work [#19](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/19). Visualization, qualification, simulation and institutional systems retain their existing owners.

## 2. Canonical architecture to reuse

| Layer | Canonical owner | Responsibility |
|---|---|---|
| Capability semantics | Sol-Atlas HABA #17/#19 | Renderer-independent capability identities, dependencies, alternatives, resources, evidence references and claim ceilings |
| Productive-capability closure | Symthaea CIV-BOOT #5774 | Operation, maintenance, repair, replacement, metrology renewal, equipment reproduction and expansion |
| Scenario/run evidence | Symtropy Humanity Atlas #1571; Sol-Atlas consumer PR #79 | Versioned scenario/run envelope, exact artifacts, model credibility and run classification |
| City-scale composition | Sol-Atlas CityMaker #549/#615/#647 | Urban services, buildability, products, productive geography, maintenance, recovery and outcomes |
| Civilizational dynamics | Mycelix Civilization Twin #4816; Symtropy CIVDYN | Coupled physical/economic/institutional/ecological research and counterfactual semantics |
| Civic institutions | Mycelix Civic Resilience #2006 | Service issue, authority, commitment, evidence, appeals, privacy, intervention and outcomes |
| Water-service assurance | Mycelix LISE Global Water #7017 and child work | Global vocabulary, local/jurisdiction adapters, household experience, sampling and obligation semantics |
| Domain physical models | Symtropy domain owners | Hydraulic, energy, manufacturing, physical and service models/optimizers |
| Production network | Mycelix #4814 and domain manufacturing owners | Supplier, inventory, skills, process, substitution, capacity and lead-time facts |
| Spatial interface | Sol-Atlas | Geography, spatial/temporal evidence, visual exploration and read-only projections |

The full map is in [CROSS_PROJECT_OWNER_MAP.md](./CROSS_PROJECT_OWNER_MAP.md).

## 3. Principles

1. **One semantic owner per domain.** CCA points to exact owner artifacts; it does not copy their fields or invent status enums.
2. **Evidence classes remain distinct.** Synthetic, simulated, owner-declared, measured, independently reproduced and field-validated results are not interchangeable.
3. **Capability is not authority.** Knowing how to do something does not confer permission to do it.
4. **Existence is not availability.** A registered asset, supplier, worker or data feed does not establish usable capacity in a declared place and time.
5. **Availability is not qualification.** A provider's stated capacity is not independently qualified service.
6. **Model output is not observation.** A forecast, simulation, digital twin or AI summary cannot silently become physical truth.
7. **Local law is not global ontology.** Use global concepts with versioned jurisdiction adapters. Do not make national numeric limits universal.
8. **No compensatory civilization score.** Preserve service floors, rights, safety, equity, resource use, cost, uncertainty and agency as separate outcomes.
9. **No monolith.** Use appropriate GIS, engineering solvers, BIM, laboratory, economic and decision systems; compare whole workflows fairly.
10. **No synthetic-to-real promotion.** A synthetic pass establishes only the exact tested contract and corpus.

## 4. What CCA owns

CCA owns cross-project indexing and research coordination:

- a curated map from capability families to canonical owner, repository, issue/PR and exact artifact;
- references to source/contract versions and maturity states, not a new trust system;
- crosswalks between external standards and existing owner contracts;
- a register of unowned interfaces, unresolved scope mismatches and missing evidence links;
- a benchmark catalogue that points to canonical evaluators and incumbent baselines;
- a human-readable view of capability chains and unresolved blockers.

CCA does not own a runtime service, universal schema, second graph, evidence ledger, simulator, optimizer, city GIS, water model or operational controller. It must not infer real capabilities from repository text.

## 5. Priority programme

### P0 — consolidate what exists

Reconcile HABA #17/#19, Humanity Atlas #1571/#79, CIV-BOOT #5774, CityMaker #549/#615/#647, CIV-RES #2006, Civilization Twin #4816 and LISE Global Water #7017. Record exact source revisions and distinguish planned, documented, executable, synthetic, independently reviewed and field-evidenced work.

### P1 — qualify an existing cross-owner chain

Use CityMaker #647 as a synthetic same-scenario integration pattern, then connect to the existing Mycelix water repair/restoration protocol #6771 / PR #6772 and the existing civic/workforce/business pathway (#5015, Sol-Atlas #267/#276/#282/#1026, Mycelix #7069 / draft PR #7065). Do not create another repair lifecycle, workforce chain verifier, ticket system, skill registry, provider registry or payment ledger.

The intended chain is:

Need/service floor → owner-native capability and evidence → diagnosis of the actual bottleneck → funded and authorized work package → qualified worker and genuinely available resource → execution under the responsible operator → independently accepted work → measured service outcome → paid-work and retention outcome where properly evidenced.

A missing receipt remains Unknown or Blocked. Matching a scope identifier alone is not enough; subject, revisions, functional unit, time, source bytes, consent and rights must also match. Response/arrival, repair completion, observed restoration, water-quality result and official closure remain separate events.

### P2 — connect Johannesburg and workforce systems without inventing data

Use existing Johannesburg source-readiness work, Civic Resilience #2006, CRAFT-WATER-RELIABILITY-PILOT #6771 and the existing SA WIL owner chain: Sol-Atlas #1026/#1030/#1032/#1034/#1036 and Mycelix Craft #7032, with Identity organization authority #7042. Interoperate with DHET's “One Learner, One Record”; do not create a competing national learner identity/record. DHET's 14 December 2026 statement reports approximately 29,000 N6/NC(V) Level 4 completers needing workplace placements and plans a national WIL engagement in March 2027. This is a public, minister-reported aggregate and a reason to prepare interoperable capacity evidence—not a verified Luminous placement demand, partner commitment or grant of data access.

Any utility retrospective study must first pass Mycelix FSRE #6143 admission: willing authority, written permission or verified licence, immutable source snapshots, reconciled denominators, independent outcomes, matched incumbent, temporal holdout, independent evaluator, privacy/retention and operator decision rights. No partnership, data access, municipality adoption, service condition or field outcome is assumed.

### P3 — test incremental value

Use Mycelix CIV-IMPACT-001 #5046 to compare the composed stack against the strongest fair incumbent, human or single-component baseline under matched information, rights, authority, time and resource budgets. Measure end-to-end service and economic outcomes; do not treat faster model response or larger synthetic test counts as societal impact.

## 6. Current claim ceiling

This document is a research map. It does not establish that the cross-project Atlas is implemented, that programmes are integrated, that Johannesburg services have been measured, that an authority has partnered, or that Luminous outperforms an incumbent.

## 7. Cross-repository reference and evidence identity

GitHub issue and pull-request numbers are **repository-local identifiers**, not organization-wide identifiers. CCA references must therefore preserve the repository together with the object type and number:

- Issue: `github.com/<owner>/<repo>/issues/<number>`
- Pull request: `github.com/<owner>/<repo>/pull/<number>`
- Branch artifact: `<owner>/<repo>@<full-commit-sha>:<path>`, with the Git blob SHA and schema/contract version recorded where available.

In prose, a shorthand such as `#647` is permitted only when the repository is unambiguous in the same table row or section. In cross-project comparisons, use the full repository-qualified reference. For example, `Luminous-Dynamics/sol-atlas-leptos#647` is the CityMaker composed scenario; `Luminous-Dynamics/mycelix#647` is a different work item. Likewise, `Luminous-Dynamics/luminous-platform#542` is the authorization-assurance / commit-boundary work; `Luminous-Dynamics/mycelix#542` is unrelated.

A benchmark or integration claim needs more than a ticket link. Its evidence identity should bind the exact owner repository and commit, file/blob and schema revisions, payload and scenario-set digests, evaluator build/configuration, independent oracle, workflow/run ID, exact tested head SHA, observation time, and claim ceiling. A queued, skipped, failed, or ancestor-commit workflow is not a pass for a later head. A digest establishes byte identity only; it does not establish authority, rights, completeness or truth.

CCA stores these references and maturity snapshots; it does not become the authority for domain facts or copy the owner's evidence ledger.

## 8. Related documents

- [Cross-project owner map](./CROSS_PROJECT_OWNER_MAP.md)
- [Integration gaps and benchmark plan](./BENCHMARKS_V0_1.md)
- [External landscape and interoperability](./COMPETITIVE_LANDSCAPE.md)
