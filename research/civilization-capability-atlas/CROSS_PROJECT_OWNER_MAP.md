# Civilization Capability Atlas — cross-project owner map

**Snapshot date:** 2026-12-18  
**Status:** Research inventory. Issue/PR status is not equivalent to implementation qualification.

## 1. Atlas, semantics and run evidence

| Layer | Source of truth | Anchor | Maturity boundary |
|---|---|---|---|
| Capability semantics | Sol-Atlas Humanity/AI Bootstrap Atlas | [#17](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/17) | Architecture proposal; renderer-independent semantics are the intended canonical model. |
| Deterministic capability slice | Sol-Atlas | [#19](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/19) | Defines first synthetic chain; does not establish civilization-scale viability. |
| Geospatial/history evidence | Sol-Atlas | [#416](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/416) | Spatial/temporal adapters preserve source status, licence, time, geographic uncertainty and missingness. |
| Scenario/run contract | Symtropy | [PR #1571](https://github.com/Luminous-Dynamics/symtropy/pull/1571) | Draft schemas and synthetic checks; real calibrated/forecast classification requires additional evidence. |
| Run-envelope consumer | Sol-Atlas | [PR #79](https://github.com/Luminous-Dynamics/sol-atlas-leptos/pull/79) | Draft importer; PR states Rust tests are authored but not compiled locally. Do not call it a qualified Rust consumer. |
| Renderer | Sol-Atlas | [#17](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/17) | Visualization is not qualification or truth. |

## 1A. Cross-cutting identity, authorization and effect assurance

These are cross-project enforcement and assurance dependencies, not a new central authority engine. All references are repository-qualified because the same numeric issue/PR identifier can exist in multiple repositories.

| Concern | Canonical owner | Anchor | Boundary |
|---|---|---|---|
| Organization control, membership and scoped grants | Mycelix Identity | [Mycelix #7042](https://github.com/Luminous-Dynamics/mycelix/issues/7042), [draft PR #7045](https://github.com/Luminous-Dynamics/mycelix/pull/7045) | Proposed source-owned organization principal, member/key, role, action, resource-scope, delegation, revocation and replay semantics. Reference core is not cryptographic verification or live Holochain authorization. |
| Synthetic authority inspection | Mycelix Identity UI | [draft PR #7059](https://github.com/Luminous-Dynamics/mycelix/pull/7059) | Read-only fixture workbench; “Authorized” is a reference-evaluator result, never a live permission or browser-side enforcement decision. |
| Commit-time policy/evidence closure and participant effect assurance | Luminous Platform | [draft PR #542](https://github.com/Luminous-Dynamics/luminous-platform/pull/542) | Separates protected-state correctness from authorization correctness, revalidates required evidence at commit time, and binds independently observed effects/receipts. Its synthetic contract checks do not establish deployed runtime enforcement. |
| Versioned WIL offer and agreement adapter | Mycelix Craft | [Mycelix #7043](https://github.com/Luminous-Dynamics/mycelix/issues/7043), [draft PR #7033](https://github.com/Luminous-Dynamics/mycelix/pull/7033) | Craft owns offer, commitment, private agreement and lifecycle state. The production Holochain adapter must enforce Identity proof at the participant/integrity boundary; it must not treat a preflight “Authorized” result as a durable permission. |

**Composition rule:** Identity establishes the source-owned authority relation; the destination PEP/integrity boundary rechecks the actual caller, action, resource, current authority epoch and commit-time evidence; the participant-side effect is independently receipted. A valid PDP answer is not itself proof that a consequential write occurred correctly. A correct final state reached through an unauthorized path is a hard failure.

## 2. Physical capability and civilizational models

| Domain | Owner | Anchor | Boundary |
|---|---|---|---|
| Productive-capability closure | Symthaea | [CIV-BOOT #5774](https://github.com/Luminous-Dynamics/symthaea/issues/5774) | Reuse PIE/MFG semantics. Separates operation, maintenance, repair, replacement, metrology and multi-generation reproduction. |
| Civilization dynamics | Symtropy | [CIVDYN-001 #3390](https://github.com/Luminous-Dynamics/symtropy/issues/3390) | Research model, not a calibrated general-purpose civilization simulator. |
| Model adequacy | Symtropy | [#4315](https://github.com/Luminous-Dynamics/symtropy/issues/4315) | Simulator adequacy must precede policy interpretation. |
| Benchmark measurement | Symtropy | [CIVBENCH-MAD #3731](https://github.com/Luminous-Dynamics/symtropy/issues/3731) | Benchmark outputs are distributions over conditions, not intrinsic scalar model scores. |
| Civilization Twin | Mycelix | [CIV-ECON-006 #4816](https://github.com/Luminous-Dynamics/mycelix/issues/4816) | Coupled physical/economic/institutional/ecological research; no optimality, legitimacy or field-validity claim. |
| Production network | Mycelix | [CIV-ECON-005 #4814](https://github.com/Luminous-Dynamics/mycelix/issues/4814) | Resource → intermediate goods → production → services → maintenance → future capacity; supplier proximity is not capacity. |
| Federated SME work-package composition | Mycelix Business Foundry / Craft / Manufacturing | [#7069](https://github.com/Luminous-Dynamics/mycelix/issues/7069), [draft PR #7065](https://github.com/Luminous-Dynamics/mycelix/pull/7065) | Composes a buyer need, Craft project/work packages, consenting SME capability dispositions and Manufacturing resource offers. Draft synthetic Alexandra-style case only; offers are not bookable capacity and no partner/field execution is claimed. |
| Incremental composition value | Mycelix | [CIV-IMPACT #5046](https://github.com/Luminous-Dynamics/mycelix/issues/5046) | Canonical evaluation of whether cross-project composition adds practical value. |

## 3. Cities, buildings and community infrastructure

| Domain | Owner | Anchor | Boundary |
|---|---|---|---|
| City-scale capability composition | Sol-Atlas | [CityMaker #549](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/549) | Above-ground urban/industrial co-design; not another GIS, twin, construction ontology or production engine. |
| Reference district | Sol-Atlas | [#615](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/615) | Synthetic district; cross-owner same-scope composition remains the key integration question. |
| Composed reference scenario | Sol-Atlas | [#647](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/647) | Best first E1 integration target: one synthetic Highveld Keep panel/service/repair/change chain across owner-native evaluators. Existing slices share a scope digest but still use different subjects, events, functional units and time horizons; scope-digest equality alone is not integration. The issue defines a 20-case cross-owner corpus and explicit non-promotion gates. |
| Industry/AEC crosswalk | Sol-Atlas | [#600](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/600) | Existing SOTA comparison across BIM/GIS/engineering/robotics; CCA should link it rather than create another AEC crosswalk. |
| Assessment effectiveness | Sol-Atlas | [#628](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/628) | Evaluates the assessment system separately from district outcomes; no composite. |
| In-use/post-occupancy outcomes | Sol-Atlas | [#633](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/633) | Needs real measurement, calibration, scope and consent. |
| Household-service composition | Sol-Atlas | [#694](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/694) | WaterLoop is non-potable; HeatBank/AirCare retain service-specific semantics. |
| Household outcome binding | Sol-Atlas | [#700](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/700) | Maps existing owner outputs; no parallel timeline, meter or service model. |
| Restoration outcome bridge | Sol-Atlas | [#657](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/657) | Composes feasibility, continuity, commissioning and measured outcomes; work-order closure is not service restoration. |

## 4. Water-service system — no single global water schema

| Domain | Owner | Anchor | Boundary |
|---|---|---|---|
| Global water-service assurance | Mycelix / LISE | [#7017](https://github.com/Luminous-Dynamics/mycelix/issues/7017) | Global vocabulary plus jurisdiction adapters; no global numeric thresholds or single score. |
| South African statutory obligations | Mycelix / LISE | [#6998](https://github.com/Luminous-Dynamics/mycelix/issues/6998) | Versioned national legal profile; not legal advice or compliance certificate. |
| Sampling-plan coverage | Mycelix / LISE | [#7053](https://github.com/Luminous-Dynamics/mycelix/issues/7053) | Planned slots, actual samples, QC, method and custody; no universal safety classifier. |
| Multi-source household water | Mycelix / LISE | [#7051](https://github.com/Luminous-Dynamics/mycelix/issues/7051) | Purpose/time-scoped source-use relations; no single-field “main source” collapse. |
| Water quality/usage metrology | Mycelix | [#6927](https://github.com/Luminous-Dynamics/mycelix/issues/6927) | Sample time, calibration, instrument and evidence binding; no ledger status to physical-truth promotion. |
| Bounded retrospective water pilot | Mycelix / FSRE | [#6143](https://github.com/Luminous-Dynamics/mycelix/issues/6143) | Requires willing authority, permission/licence, frozen data, matched incumbent and independent evaluator. No partnership assumed. |
| Municipal water repair/restoration workflow | Mycelix Craft | [#6771](https://github.com/Luminous-Dynamics/mycelix/issues/6771), [synthetic benchmark PR #6772](https://github.com/Luminous-Dynamics/mycelix/pull/6772) | Prospective pilot protocol plus 16 synthetic WSR adversarial cases; no Johannesburg Water access, deployment or service improvement claimed. Separates provider work-order closeout from observed pressure restoration and water-quality evidence. |
| Hydraulic leak diagnostics | Symtropy | [#4963](https://github.com/Luminous-Dynamics/symtropy/issues/4963) | Hydraulic/network diagnostics; LISE must not duplicate the detector. |
| Gauteng power-to-bulk-water replay | Symtropy | [#8162](https://github.com/Luminous-Dynamics/symtropy/issues/8162) | Public-source retrospective event sequence; not tap-level service or causal proof. |
| Treatment-train performance/selection | Symtropy | [#4958](https://github.com/Luminous-Dynamics/symtropy/issues/4958), [#8239](https://github.com/Luminous-Dynamics/symtropy/issues/8239) | Treatment modules and constrained selection; no independent water-quality authority. |
| Community-facility service composition | Symtropy | [#8134](https://github.com/Luminous-Dynamics/symtropy/issues/8134) | Service at points of use; no scalar readiness score. |
| Environmental restoration source admission | Sol-Atlas | [#852](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/852) | Jukskei SUNCASA/EcoFilter evidence; EcoFilter is non-potable and project outputs are not independently measured outcomes. |

## 5. Civic, economic and institutional systems

| Domain | Owner | Anchor | Boundary |
|---|---|---|---|
| Civic Resilience | Mycelix | [#2006](https://github.com/Luminous-Dynamics/mycelix/issues/2006) | Composition of civic authority/procedure/privacy/evidence; not a surveillance product or second authority model. |
| Johannesburg civic automation / paid-work portfolio | Mycelix | [#5015](https://github.com/Luminous-Dynamics/mycelix/issues/5015) | Already owns phased planning for essential-service reliability, asset integrity, local paid work, worker protections and incumbent/permission mapping; no City partnership or provider access assumed. |
| Economic power/dependency | Mycelix | [#4806](https://github.com/Luminous-Dynamics/mycelix/issues/4806) | Structural power, chokepoints, agency and rights; not reducible to wealth inequality. |
| Institutional lock-in and feedback | Mycelix | [#5698](https://github.com/Luminous-Dynamics/mycelix/issues/5698) | Longitudinal benchmark; no second Civilization Twin. |
| Regenerative resilience | Mycelix | [#940](https://github.com/Luminous-Dynamics/mycelix/issues/940) | Soil/food/biomass/nutrients/water/energy/repair/ecology/commons; no one-score system. |
| External relations/federation | Mycelix | [#6978](https://github.com/Luminous-Dynamics/mycelix/issues/6978) | Engagement profile over identity, local authority, evidence recognition and remedy; not diplomatic authority. |

## 6. Additional capability families: South Africa and local productive capacity

| Domain | Owner | Anchor | Boundary |
|---|---|---|---|
| Johannesburg/Highveld food resilience | Sol-Atlas | [AGRO-CLIMATE-001 #107](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/107) | Data/readiness and evaluation profile; not an active crop-yield forecast. GAEZ/ERA5-Land/CHIRPS/SoilGrids are candidate inputs with scale/licence limits; local observations and validation remain required. |
| Soil regeneration | Mycelix | [TERRA-FUNCTION-001 #5525](https://github.com/Luminous-Dynamics/mycelix/issues/5525) | Whole regenerative soil-system benchmark; distinguish measured modern functions from archaeological reconstruction. |
| Controlled-environment food production | Symtropy | [CEA-FULL-BOUNDARY-001 #3957](https://github.com/Luminous-Dynamics/symtropy/issues/3957) | Full nutrition/service, resource and lifecycle boundary; not kilogram-per-square-metre output alone. |
| Energy generation portfolios | Sol-Atlas | [ENERGY-GEN-PORTFOLIO-001 #293](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/293) | Source → converter → storage → network → useful service; net useful service is distinct from nameplate capacity. |
| Grid-constrained dispatch | Sol-Atlas | [ENERGY-NETWORK-QUAL-001 #332](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/332) | Public PGLib-OPF and SimBench import/solver comparisons; AC/DC OPF, chronological dispatch and microgrid planning are different tasks. |
| Power-system resilience and matched incumbents | Symtropy | [POWER-FABRIC-BENCH #5241](https://github.com/Luminous-Dynamics/symtropy/issues/5241), [#3418](https://github.com/Luminous-Dynamics/symtropy/issues/3418) | Grid restoration, black-start/islanding and network performance; do not claim grid operation from bounded dispatch fixtures. |
| Workforce bottleneck diagnosis | Sol-Atlas | [SA-WORKFORCE-DIAG #267](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/267), [#271](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/271) | Distinguishes true skills shortages from funding, tools, materials, authority, transport, rework, wage and schedule barriers. |
| Artisan/work-based-learning throughput | Sol-Atlas | [SA-TRAINING-PIPELINE #1026](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/1026), [draft PR #1028](https://github.com/Luminous-Dynamics/sol-atlas-leptos/pull/1028) | Time-phased stage capacity and cohort flow; no new skills taxonomy, national learner record or job allocator. |
| Employer WIL capacity | Sol-Atlas | [#1030](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/1030), [draft PR #1031](https://github.com/Luminous-Dynamics/sol-atlas-leptos/pull/1031) | Synthetic qualification/reference contract for time-bounded, supervised, safe and funded offers; not the authoritative offer registry. |
| Demand/supply comparability | Sol-Atlas | [#1032](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/1032), [draft PR #1033](https://github.com/Luminous-Dynamics/sol-atlas-leptos/pull/1033) | Non-allocating comparison of placement-ready demand and compatible qualified capacity; duplicate, mismatched and shared-resource supply remains unresolved. |
| Craft WIL offer and agreement authority | Mycelix Craft | [#7032](https://github.com/Luminous-Dynamics/mycelix/issues/7032), [draft PR #7033](https://github.com/Luminous-Dynamics/mycelix/pull/7033) | Canonical employer-authored offer, commitment, one-learner agreement and lifecycle contract. The reference core is proposed; Holochain/organization authority dependencies remain separate. |
| Organization-scoped authority | Mycelix Identity | [#7042](https://github.com/Luminous-Dynamics/mycelix/issues/7042), [draft PR #7045](https://github.com/Luminous-Dynamics/mycelix/pull/7045) | Must establish actor membership and authority for the exact organization/action/scope. A DID or organization label alone is not employer authorization. |
| Privacy-preserving WIL projection | Sol-Atlas | [#1034](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/1034), [draft PR #1035](https://github.com/Luminous-Dynamics/sol-atlas-leptos/pull/1035) | Read-only aggregate projection from Craft; no learner IDs, candidate profiles or person-level matching; #214 remains sole shared-resource allocator. |
| SA-WIL-QUEUE-RECOVERY-001 / WIL queue and recovery | Sol-Atlas / Symtropy | [#1036 / draft PR #1037](https://github.com/Luminous-Dynamics/sol-atlas-leptos/pull/1037), [Symtropy #2731](https://github.com/Luminous-Dynamics/symtropy/issues/2731) | Aggregate multi-cohort queue carry-over, full-duration supervisor/equipment occupancy, event-prefix recourse and non-anticipativity; reuses existing recovery substrate, not a second scheduler. |
| Workforce outcome evaluation and chain conformance | Sol-Atlas | [#276](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/276), [#282](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/282) | Owns diagnosis-to-outcome impact evaluation and fail-closed cross-stage workforce evidence-chain checks; do not build another chain verifier. |
| Skill evidence | Mycelix | [EMB-SKILL-001 #3031](https://github.com/Luminous-Dynamics/mycelix/issues/3031) | Owner for skill/capability evidence semantics; no per-person employability score or second credential authority. |
| Federated logistics | Mycelix | [LOG-COMMONS #4900](https://github.com/Luminous-Dynamics/mycelix/issues/4900) | Participant-owned logistics reference architecture; it explicitly does not claim Amazon/DLA scale operation. |
| Logistics visualization | Sol-Atlas | [SOL-ATLAS-009 #106](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/106) | Read-only spatial/network projection, not a second logistics database or optimizer. |
| Housing / capital-to-commons | Mycelix | [MYC-CAP-002 #912](https://github.com/Luminous-Dynamics/mycelix/issues/912), [OWNERSHIP-ACCESS #6947](https://github.com/Luminous-Dynamics/mycelix/issues/6947) | Capital recovery, asset stewardship, access and anti-capture; legal structures remain jurisdiction-specific and require counsel. |
| Neighbourhood-scale housing and services | Sol-Atlas | [CITY-NEIGHBOURHOOD-REFERENCE #596](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/596) | Bounded neighbourhood demonstrator composing housing, service access, public realm and productive systems. |
| Healthcare / humanitarian logistics | Sol-Atlas / Symtropy | [Healthcare access #266](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/266), [medical logistics #5181](https://github.com/Luminous-Dynamics/symtropy/issues/5181), [facility service composition #8134](https://github.com/Luminous-Dynamics/symtropy/issues/8134) | Keep health/safety, facility service and logistics claims domain-scoped; no medical or operational certification from simulation. |
| Sanitation and wastewater | Symtropy | [Whole-chain sanitation #4902](https://github.com/Luminous-Dynamics/symtropy/issues/4902) | Wastewater collection, treatment, discharge/reuse and downstream evidence; not inferred from a potable-water output. |

### A high-value South African integration pathway

A practical cross-domain chain is essential-maintenance work → verified task demand → bottleneck diagnosis → funded artisan/work-based-learning throughput → qualified worker and available tools/parts → authorized work → accepted repair → measured service restoration.

Relevant owners already exist: CityMaker service/building needs; Symtropy physical/repair/service outcomes; Sol-Atlas #267/#271 bottleneck diagnosis, #1026 training pipeline, #1030 employer-offer qualification, #1032 demand/supply comparability, #1034 aggregate projection, #1036 queue/recovery and #276/#282 outcome/conformance; Mycelix Craft #7032/#7033 employer offers/agreements, Identity #7042/#7045 organization authority, EMB-SKILL #3031, production network #4814 and Civic Resilience #2006.

**Current external trigger (14 December 2026):** DHET says colleges identified about 29,000 N6 / NC(V) Level 4 completers who still need workplace placements to graduate or progress, and it is planning a national WIL engagement for March 2027. DHET also says work has begun on “One Learner, One Record”, a record following people from training through workplace learning into employment. This is a policy/data-owner integration opportunity, not permission to access records or evidence of available placements. Sol-Atlas/Mycelix should consume authorised, privacy-preserving interfaces and not recreate learner identity or the national record.

Do not subtract this approximately 29,000 placement need from other annual WIL statistics or equate it with current placement-ready demand without reconciling population, qualification route, period, duration, geography and denominator. An expression of interest is not a qualified offer; a qualified offer is not committed capacity; a commitment is not reservation, acceptance or start; completed WIL is not qualification; qualification is not paid work or retention.

This is a candidate integration experiment, not proof that a real utility, employer, training provider, SMME or municipality is participating.

## 7. Integration maturity snapshot — 18 December 2026

This table prevents an open draft from being mistaken for a merged or end-to-end qualified capability.

| Workstream | Current public state | Interpretation |
|---|---|---|
| CityMaker composed reference case #647 | Open issue; E1 case contract specifies 20 cross-owner challenge families | Composition target is defined; this does not mean the scenario is implemented or owner payloads are all joined. |
| CityMaker scope/envelope PR #624 | Open, draft | Scope binder reference implementation is separate from the other owner artifacts. |
| CityMaker temporal state PR #638 | Open, draft | Temporal-state reference oracle exists as a proposal; not merged into main. |
| CityMaker change-impact PR #644 | Open, draft | Selective change-impact projection is separately proposed. |
| CityMaker restoration PR #646 | Open, draft | Restoration feasibility oracle is separately proposed. |
| CRAFT water repair benchmark PR #6772 | Open, non-draft, not merged | 16 synthetic WSR cases are published in a PR; no municipal integration or field outcome. |
| WIL training pipeline PR #1028 | Open, draft | Aggregate time-expanded pipeline contract; not a live national learner record or forecast. |
| WIL offer qualification PR #1031 | Open, draft | Synthetic offer-qualification contract; not the authoritative employer registry. |
| WIL demand/supply comparison PR #1033 | Open, draft | Non-allocating synthetic comparability receipt; not placement allocation. |
| WIL aggregate projection PR #1035 | Open, draft | Read-only projection contract; no live Craft-to-Sol-Atlas integration. |
| WIL queue/recovery PR #1037 | Open, draft | Synthetic queue and event-prefix recovery benchmark; no solver/runtime qualification claimed in its PR. |
| Craft employer WIL offer PR #7033 | Open, draft | Pure-Rust reference core is proposed; no Rust build/CI or Holochain production integration claimed in PR body. |
| Identity organization authority PR #7045 | Open, draft | 30-case synthetic reference core includes OA-30 stale authority-epoch rejection; schema, Rust evaluator/test, strict Python validator and independent Python oracle bind/check the epoch. Exact-head workflow #50266312940 **passed** on head `c76e703112a30e4f2e6d4da241003a587e2c712b`: Draft 2020-12 schema validation (30 cases), independent oracle (30/30 + 12 metamorphic controls + positive control), `cargo fmt --check`, and `cargo test --locked` (21 passed, 0 failed). Epoch equality only is implemented; trusted epoch issuance and participant-side commit fencing remain separate dependencies. No live Holochain integration is claimed. |
| Identity organization authority workbench PR #7059 | Open, draft | Read-only 30-case synthetic fixture UI synchronized to the parent closed-world schema including OA-30; reports actual authorized, blocked, indeterminate and idempotent-replay counts plus full-corpus expected mismatches. Selected-case view exposes current organization epoch, issuer-proof epoch and match status; OA-30 has explicit remediation. Credential inventory page restored as a read-only view; shared Leptos crate paths and unquoted Unicode separators corrected. Latest head `211c3596229eb3a7368cd8aefa963ce3f3525845`; UI workflow #50274283728 queued. Earlier run #50267377243 passed core tests but failed Leptos parsing before WASM; no current Leptos/WASM pass claimed. |
| SOV-AI-AUTH-017 commit-race issue #4779 | Open issue; research/specification | Canonical Mycelix owner for eight isolated preflight-to-commit races. Now incorporates semantic guard-precision controls (invalidating, predicate-preserving and irrelevant changes), closed dependency manifests, clause-deletion mutants, positive controls and one-effect recovery lineage. Crosswalks Identity PR #7045, Platform PR #542 / issue #544, and CAS owners #1482 / #2281. Executable reference PR #7094 is open/draft; 11 standard-library tests passed locally over the closed 12-case JSON corpus and Draft 2020-12 schema; exact-head workflow #50277554967 queued. No participant/production implementation claimed. |
| SOV-AI-AUTH-017 semantic commit guard PR #7094 | Open, draft | Small Python-standard-library reference model for the canonical #4779 owner. Covers eight invalidating races, predicate-preserving and irrelevant state changes, complete dependency manifest, clause-deletion mutant, unsafe check-then-commit mutant and positive control. Local reference run: 11 tests passed, 0 failed. Closed 12-case JSON matrix + Draft 2020-12 schema. Exact-head workflow #50277554967 queued after adding pinned `jsonschema==4.23.0` Draft 2020-12 schema validation before the Python runner; no production CAS, signature verification or participant transaction proof claimed. |
| Platform authorization-assurance PR #542 | Open, draft | Claim-bound policy/evidence closure and commit/effect dual-oracle profile. At exact head `e52666552cb8076f29ae04ab1230b970d34a673b`, nine contract-validation workflows were completed successfully on 18 Dec 2026; these are schema/fixture/semantic checks, not live PEP enforcement, runtime attacks, field effects or production qualification. See [run 50183028213](https://github.com/Luminous-Dynamics/luminous-platform/actions/runs/50183028213) for the commit-boundary corpus. |
| Business Foundry PR #7065 | Open, draft | Synthetic SME work-package composition; offers remain non-authoritative until source owners confirm them. |
| CCA PR #7078 | Open, draft | Documentation/index only; not merged and not a software capability. |

**Integration implication:** CityMaker's component oracles and the WIL owner chain must be composed from exact, version-pinned artifacts and evaluated together. An open PR, locally reviewed fixture, or separate synthetic pass is not an integration receipt. Any future end-to-end claim must identify exact owner commits, contract/schema versions, payload digests, workflow results and the independent scenario evaluator.

## 8. Status and claim discipline

- An open issue is planned or active research, not a deployed capability.
- A draft PR is not merged.
- A synthetic corpus pass is limited to its exact evaluator and fixtures.
- A parser pass is not physics validation.
- A digest binds bytes; it does not prove publisher authority, source completeness, rights or truth.
- A simulation is not observed service.
- A ledger receipt is not an engineering approval, permit or provider commitment unless the competent owner defines that exact meaning.
- An owner declaration is not independently measured capacity.
- A visualization is not qualification.

Future updates must retain exact source/contract revision, date observed, owner, maturity and limitations.
