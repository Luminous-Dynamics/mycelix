# Civilization Capability Atlas — external landscape and interoperability

**Status:** Research crosswalk; not a claim of superiority  
**Date:** 2026-12-18  
**Parent:** [CCA research index](./README.md)

## 1. Existing SOTA owners

There is no single industry product for “rebuilding civilization”. The problem spans urban GIS, BIM, infrastructure twins, operational ontologies, water engineering, scientific modelling, industrial production, institutions and public-service assurance.

Luminous already has dedicated incumbent-comparison programmes:
- [CityMaker industry crosswalk #600](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/600) owns the AEC design-to-operations comparison.
- [CityMaker industry/assurance comparison #502](https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/502) is a relevant infrastructure/BIM/twin/ontology comparison.
- [CIVDYN engine comparison #3787](https://github.com/Luminous-Dynamics/symtropy/issues/3787) owns fair agent-based modelling runtime/interoperability comparisons.
- [CIV-IMPACT #5046](https://github.com/Luminous-Dynamics/mycelix/issues/5046) owns the incremental value of composed decision systems.
- [LISE Global Water #7017](https://github.com/Luminous-Dynamics/mycelix/issues/7017) owns global water-service assurance crosswalks.

CCA should index these, not launch parallel vendor comparisons.

## 2. Relevant incumbents

### Spatial and urban planning
- City of Johannesburg ISDP/SPMS: the City announced its integrated spatial data and planning systems on 29 August 2025. CCA/CityMaker should use permitted spatial references and metadata rather than imply the municipal data landscape is empty.
- Esri ArcGIS Urban: urban planning, zoning, 3D planning, impact analysis and scenario comparison.
- OGC CityGML 3.0: semantic 3D city-model exchange; consume spatial references without creating a competing geometry system.

### Infrastructure and enterprise twins
- Bentley iTwin: infrastructure engineering, reality and IoT data integration and lifecycle twins.
- Palantir Foundry Ontology: objects, links, properties, actions/functions, security and operational workflows. This is a serious conceptual competitor. An ontology or graph is not itself a differentiator.
- IFC and buildingSMART IDS: built-asset semantic and information-requirement interoperability. IDS does not establish physical geometry or engineering correctness.
- OPC UA: industrial equipment and information-model interoperability.

### Federated digital twins and supply-chain traceability — newly verified December 2026

This is now an essential external comparison for the Luminous owner-native composition strategy.

**ISO 23247-6:2026 — Digital twin composition.** Published July 2026. It defines integrated, unified and federated digital-twin composition, including peer-to-peer coordination across independently developed models. This is a formal industry standard for a substantial part of the proposed cross-owner composition problem. The CCA/CityMaker programme should crosswalk its composition contracts and demonstrate where its service/evidence claims go beyond the manufacturing digital-twin scope—not claim to invent federation or twin composition.

Primary source: https://www.iso.org/standard/87426.html

**NIST IR 8536 — Supply Chain Traceability: Manufacturing Meta-Framework.** Final report published September 2026. It is an industry-neutral framework for organizing, linking and querying traceability records across supply-chain ecosystems, while preserving use of existing standards.

On **December 16, 2026**, NIST released its public [IR 8536 reference implementation](https://github.com/usnistgov/ir8536-reference-implementation). The repository explicitly classifies it as an early-stage research artifact for prototyping and experimentation—not production software. Its three example ecosystems (microelectronics manufacturer, operational-technology integrator, critical-infrastructure acquirer) demonstrate traceability records such as Make → Ship → Receive → Assemble → Employ.

**This is a concrete baseline to test against Mycelix Manufacturing, Production Network #4814, lot/custody #5149 and Business Foundry composition #7069.** The comparison should use the same event set, actor/issuer boundaries, evidence bytes, event-time/record-time, correction/revocation cases and cross-ecosystem query. Do not assume the NIST implementation is superior or complete; inspect its exact revision and supported behaviors. Do not create a second traceability chain if Mycelix already owns the corresponding record semantics.

Primary sources:
- https://csrc.nist.gov/pubs/ir/8536/final
- https://www.nist.gov/news-events/news/2026/12/nist-open-source-reference-implementation-supply-chain-traceability-meta
- https://github.com/usnistgov/ir8536-reference-implementation

**IETF RFC 9943 — SCITT: An Architecture for Trustworthy and Transparent Digital Supply Chains.** Standards Track RFC published June 2026. It defines an architecture for transparency of single-issuer signed statements and receipts, enabling auditability across transparency services. A transparency receipt proves registration of a statement under a service policy; it does not independently prove the statement's physical truth, legal authority or engineering validity.

Primary source: https://www.ietf.org/rfc/rfc9943.html

**W3C Verifiable Credentials Data Model 2.0.** W3C Recommendation published May 15, 2025. It provides an issuer/holder/verifier model for portable claims and credentials, with security and privacy considerations. Credential verification does not establish that a credential is within the relevant occupational scope, still current, or sufficient to authorize a particular real-world task; those are issuer/domain-owner questions.

Primary source: https://www.w3.org/TR/2025/REC-vc-data-model-2.0-20250515/

**CCA's correct response:** use these standards and reference implementations as external conformance and interoperability baselines. Preserve owner-native capability, evidence, authority and operating records; do not replace them with a new global trust ledger or digital-twin composition standard.

### Water and public-service assurance
- EPANET and WNTR: reference hydraulic/network modelling and analysis.
- REWET and BattLeDIM: specialised restoration and leakage/detection research comparators where the task fits.
- WHO/UNICEF JMP: household service ladder, accessibility and lived experience.
- WHO GDWQ: risk management, water safety planning, sampling and surveillance.
- ISO 24510/24512: water-service user and utility management/assessment guidance; not universal numeric thresholds.
- IBNET/IWA water balance: operational and utility-level indicators. Network/system metrics must not substitute for household-level availability, quality, sufficiency or accessibility.

### Civilizational and agent-based modelling
CIVDYN #3787 already identifies Agents.jl, Mesa, NetLogo and other ABM ecosystems for matched workload tests. CCA should focus on domain-specific scientific adequacy, empirical calibration, outcome distribution and cross-owner integration—not assume a Rust runtime is inherently more correct or faster.

### Workforce development, apprenticeship operations and portable learning records

A South African WIL / artisan pathway should not be benchmarked against generic job boards or an LMS alone. Several established systems already solve major parts of the learner-administration problem.

- **Aptem Apprentice** advertises apprenticeship onboarding, programme administration/compliance, eLearning/ePortfolio, learner/employer engagement, progress tracking, funding, reporting, analytics and APIs. Treat it as an incumbent/partner for apprenticeship delivery, not a straw-man system.
- **1EdTech Comprehensive Learner Record (CLR) 2.0** is a published standard for learner-controlled, verifiable records of learning and employment achievements, including courses, competencies, skills and employer milestones. Its Standard 2.0 is final; the portal shows CLR 2.1 as a public draft. Pin the standard version and do not treat a draft as normative.
- **W3C Verifiable Credentials Data Model 2.0** is a W3C Recommendation for issuer/holder/verifier claims. It can carry portable achievements/credentials; it does not establish that a credential is current, matches the exact task scope, confirms a live employer offer or authorizes regulated work.
- **ILO Recommendation No. 208 on Quality Apprenticeships (2023)** is an important quality/protection reference. It addresses remuneration/financial compensation, limits on working hours, leave, social protection, occupational safety and health, protection from discrimination/harassment, injury compensation, complaints/dispute resolution and personal-data protection. It is a recommendation and design benchmark, not a replacement for applicable South African statutes or QCTO/DHET decisions.

**The proposed differentiator is narrower and more testable:** an evidence-qualified cross-system account of *actual committed WIL capacity*—including host employer authority, task/qualification route, safe worksite, supervisor and equipment capacity, funding/support, dates/duration, shared-resource conflicts, accepted agreement, actual start, interruption and completion—with a privacy-preserving aggregate projection into planning. The national “One Learner, One Record” initiative should remain the authoritative learner-record owner; Mycelix/Sol-Atlas should interoperate only through an authorized data-minimized interface and never create another national learner database.

Do not compare against the full Aptem suite unless it is actually configured and evaluated on the same use case. Separate the administration/LMS feature comparison from the cross-employer capacity verification and system-of-systems integration problem.

Primary references:
- Aptem Apprentice: https://www.aptem.co.uk/apprentice/
- 1EdTech CLR specifications and status: https://standards.1edtech.org/clr/
- 1EdTech CLR overview: https://www.1edtech.org/standards/clr
- W3C Verifiable Credentials Data Model 2.0: https://www.w3.org/TR/vc-data-model/
- ILO Recommendation No. 208: https://www.ilo.org/dyn/normlex/en/f?p=NORMLEXPUB:12100:0::NO::P12100_ILO_CODE:R208

## 3. Competitive differentiation to test

The candidate differentiator is not a larger knowledge graph, new ontology, globe, digital twin, general simulator, or AI that writes plans. Those categories are already served by industry and open systems.

The hypothesis worth testing is an evidence-preserving, federated design-to-service-to-outcome loop across independent source owners:

Need/service floor → owner-native evidence → model/design → feasible plan → legitimate human authorization → accepted work → measured service → correction and learning.

The platform must preserve each owner's semantics, scope, data rights, time, units, uncertainty, authority and claim ceiling. If it merely moves data or increases dashboards, it has not created meaningful superiority.

A fair comparison requires the strongest specialist tools, human workflows, siloed-but-competent integration, partial-stack and leave-one-component-out baselines, and the full composition—under identical source data, rights, staffing, compute, budget, horizon and safety constraints. Include integration, training, review and recovery costs. Preserve failed, unknown, invalid and abstained runs.

## 4. Standards currency and interoperability

Use exact published editions and distinguish approved standards from drafts.

- W3C [PROV-O](https://www.w3.org/TR/prov-o/) for provenance relations.
- W3C [DCAT 3](https://www.w3.org/TR/vocab-dcat/) for dataset catalogues and distributions.
- OGC [CityGML 3.0](https://www.ogc.org/standards/citygml/) for semantic city models.
- OGC [SensorThings API 2.0](https://www.ogc.org/standards/sensorthings/) for sensor observations and Things; version 2.0 was published in November 2026. Check actual implementation support and conformance before assuming interoperability.
- buildingSMART [IFC](https://www.buildingsmart.org/standards/bsi-standards/industry-foundation-classes/) and [IDS](https://www.buildingsmart.org/standards/bsi-standards/information-delivery-specification-ids/).
- [OPC UA](https://reference.opcfoundation.org/specs/OPC-10000-1/4) for industrial interoperability.
- ISO 24510:2024 and ISO 24512:2024 for water-service frameworks.
- ISO 37120:2018 remains the published edition in this research snapshot; ISO/DIS 37120 Edition 3 remains draft/enquiry-stage and must not be represented as a published replacement.
- ISO 37123:2019 and ISO 37124:2024 for resilience/smart-city guidance.

## 4A. Authorization and commit-boundary comparators

This comparison is deliberately separate from the supply-chain and credential standards above. Portable credentials and transparency receipts are not, by themselves, a complete authorization or commit/effect assurance system.

### Interoperable policy decision interfaces

- **OpenID AuthZEN Authorization API 1.0 Final** is the protocol-level baseline for interoperable Policy Enforcement Point (PEP) ↔ Policy Decision Point (PDP) evaluation. Mycelix should map its subject, resource, action and context into AuthZEN rather than invent a competing remote decision API. AuthZEN standardizes the decision exchange; it does not establish the truth of an organization-control proof or perform the destination's commit-time enforcement. Source: https://openid.net/specs/authorization-api-1_0-final.html
- **AuthZEN Access Request and Approval Profile (ARAP), Draft 1**, published 16 December 2026, provides a requestable-denial handoff to an Access Request Service. It is a Working Group Draft, not a Final standard. A denial is requestable only when the PDP explicitly supplies the required access-request context; an approval result is not an access grant. The PEP must perform a new, bound PDP evaluation and enforce only a fresh allow. Bind the follow-up to the same subject, resource, action, authorization-relevant context, scope and expiry. Source: https://openid.github.io/authzen/authzen-access-request-approval-profile-1_0.html
- **Cedar** is a strong policy-language / policy-schema validation comparator. Translate the same principal/action/resource/context cases and compare decision parity, schema errors, policy-analysis coverage and decision latency. Cedar's schema validation must not be mistaken for source proof verification, revocation freshness or participant-side effect evidence. Sources: https://docs.cedarpolicy.com/ and https://docs.cedarpolicy.com/validation.html
- **Open Policy Agent (OPA) / Rego** is a strong general-purpose policy engine and policy-test comparator. Use an equivalent normalized input contract and preserve explicit tests, unknown/partial-input semantics and engine version. OPA evaluation alone does not establish organization control, current membership, valid delegation or the truth of a committed effect. Sources: https://www.openpolicyagent.org/docs/policy-language and https://www.openpolicyagent.org/docs/policy-testing
- **Zanzibar-style relationship authorization** is a useful reference for relationship-based authorization, causal ordering and consistency under scale. Google's published system is a system paper, not a directly reproducible public benchmark corpus. Do not compare Mycelix to paper-reported production scale numbers as if they were an independently reproduced lab baseline. Match relationship semantics, consistency model, tenant boundaries, graph size, update/revocation load and freshness requirements before drawing performance conclusions. Source: https://www.usenix.org/conference/atc19/presentation/pang

#### Conformance, consistency and performance caveats

- **AuthZEN certification is protocol conformance, not policy efficacy.** The OpenID Foundation currently describes its production conformance tests as early-stage. Its published fixture validates a small fixed set of decision values; other requests are checked for structure and status codes. It does not evaluate whether an implementer's arbitrary organization, delegation or resource policy is correct. Run it as a transport/protocol gate, then run the separate Mycelix/independent policy and effect corpus. Source: https://openid.net/certification/authzen_testing/ and https://openid.github.io/authzen/authorization-api-1_0-certification-scenario.html
- **SpiceDB supplies a useful consistency baseline.** It exposes per-request `minimize_latency`, `at_least_as_fresh` (via ZedToken), `at_exact_snapshot` and `fully_consistent` modes. The documented default for permission checks is latency-oriented; the vendor documentation warns that exclusive use can create a New Enemy Problem window after relationship changes. The benchmark should compare those modes with a revocation/commit race corpus and report both stale-allow incidence and latency. For consequential effects, the Mycelix destination must bind commit-time evidence/authority epochs or equivalent causal freshness—not merely record that an earlier check allowed. Source: https://authzed.com/docs/spicedb/concepts/consistency
- **OPA performance claims need workload discipline.** OPA documents an approximately 1 ms decision budget as an example for microservice authorization, and describes a linear Rego fragment that can evaluate near-constant time as policy rules grow. This is a design/optimization reference, not a universal observed latency. A candidate Mycelix warm, in-memory policy-core goal of p95 ≤1 ms / p99 ≤5 ms at 1,000 grants is therefore a reasonable stretch target for the *local evaluator only*. Measure source lookup, proof verification, commit revalidation, participant effect and receipt creation separately. Source: https://www.openpolicyagent.org/docs/policy-performance

### What Mycelix must prove to be differentiated

The candidate differentiator is not “another RBAC engine” or a claim to outperform Cedar, OPA or Zanzibar. It is the end-to-end composition of:
1. source-owned organization control and member/key state;
2. exact membership, role, action, resource scope, delegation and revocation;
3. signer identity, idempotency, sequence and authority-epoch binding;
4. fresh commit-time policy/evidence revalidation at the destination PEP/integrity boundary; and
5. an independently resolvable participant-side effect receipt.

Identity owns authority semantics. The destination owns enforcement. The participant/effect owner supplies the independent effect observation. A browser workbench or PDP reference result is not an enforcement point. A correct final state reached via an unauthorized write remains a failure.

### Matched benchmark protocol

For Cedar, OPA/Rego and a Zanzibar-style relationship reference, use the same frozen policy corpus, principal/resource/action inventory, source evidence, key/revocation events, workload distribution, hardware, concurrency, cache rules and resource budget. Publish the policy translation for every engine and report unsupported or non-equivalent cases rather than silently excluding them.

Report separately:
- pure PDP p50/p95/p99 latency and throughput;
- policy load/compile time, memory and allocations;
- source proof lookup and signature-verification cost;
- revocation/update-to-enforcement propagation and observed frontier staleness;
- commit-time revalidation cost;
- participant write/effect and receipt latency;
- timeout reconciliation, replay and duplicate-effect rate;
- false allow, false deny, indeterminate, and coverage by evidence class.

Security gates are non-compensatory: zero unauthorized committed effects; zero stale/revoked authority accepted at the effect boundary; zero cross-organization or scope/delegation widening; zero duplicate consequential effects; zero unknown/conflicting evidence promoted to allow; and independent dual-oracle agreement for both protected-state and authorization/effect correctness. Synthetic success qualifies only the exact corpus and implementation tested. It does not establish production security or superiority.

## 4B. Commit-boundary research comparators — verified 18 December 2026

These are recent research prototypes and controlled studies, not necessarily commercial products or generally available services. They establish substantial prior art. The aim is not to claim that Mycelix invented commit-time authorization; it is to compare its source-owned organization authority, semantic guard precision, evidence closure and participant-side effect lineage against these designs under matched conditions.

| Research comparator | What it demonstrates | Reported evaluation | Limitation / Mycelix opportunity |
|---|---|---|---|
| Santos-Grueiro, [Temporary Authority, Permanent Effects](https://arxiv.org/abs/2607.10487), 11 Jul 2026 | Commit-time authorization; witness freshness, causal priority, exact effect binding and commit eligibility; CommitGuard | 54 tasks / 270 rows; 207 of 216 invalidating rows committed after authority failed in the unguarded condition; 54/54 clean controls remained authorized | Conditional on instrumented commit surfaces and runtime-emitted signals coupled atomically to the effect. Mycelix should compare source-owned organization/delegation semantics and closed policy evidence dependencies. |
| Zheng et al., [Stale Does Not Mean Unsafe](https://arxiv.org/abs/2609.29522), 25 Aug 2026 | Distinguishes invalidating, predicate-preserving and irrelevant races; global epoch, read-set and semantic-predicate guard granularity | 3,456 trajectories; global/read-set guards blocked 92–95% benign races; complete predicate guard blocked none in the simulator; clause deletion caused up to 7.9% unsafe commits | Deterministic single-GPU simulator, not production prevalence. This is the key precision baseline: don't reject harmless changes solely because a version advanced. |
| Tong et al., [AID-Guard](https://arxiv.org/abs/2608.21159), 21 Aug 2026 | Stateful authorization-to-effect closure, reservation lineage, provider commit revalidation, certified-no-effect recovery and delivery fence | 13 live mutations, 3 concurrent histories, 210 Stripe contract trials, 40/30/10 Stripe+Resend lifecycle schedules; 44/44 attacks blocked and 44/44 matched legitimate proposals admitted under proposer compromise | Python/SQLite prototype and declared provider contracts; exact-manifest strict mode incurred 35.4–43.8 percentage-point benign utility loss in one study. Mycelix should compare reservation reuse and utility/precision explicitly. |
| Rathi et al., [Agent Identity Fabric](https://arxiv.org/abs/2612.25435), 15 Dec 2026 | mTLS, DPoP, live introspection, permissioned-ledger delegation/revocation and argument-level policy at a gateway | 7 agents / 75 tools; 7.2–8.0 ms median mediated call; 25.05 s median first reject with 25 s cache versus 4.10 s without cache | Single-server O-RAN testbed with documented deployment and measurement limits. Use as an identity and revocation-latency comparator, not a universal SOTA timing. |

### What this means for the Mycelix architecture

1. **Commit-time authorization itself is prior art.** The proposed differentiator is the composition of Identity's organization/member/key/delegation semantics with Platform's dependency-complete evidence profile and a resource-specific participant transaction/receipt.
2. **Do not use a global epoch as a universal freshness surrogate.** The organization authority epoch is for authority-relevant changes. Resource versions, audit epochs and telemetry sequences are separate. The participant should re-evaluate the declared semantic predicate atomically at the effect boundary.
3. **Manifest completeness is a first-class benchmark property.** A precise predicate is unsafe if one required dependency is silently omitted. Use clause-deletion mutants and a closed manifest validator.
4. **Unknown outcome must preserve one effect lineage.** A timeout after a possible commit is neither success nor certified no effect. Keep the original reservation/idempotency identity until a terminal provider result or certified no-effect plus delivery fence; reuse LEX-NET-040 / CORE-CAP-002.
5. **Measure security and utility separately.** Report unsafe commits, benign false blocks, legitimate completion, exact effect receipts, unknown-outcome recovery and p50/p95/p99 overhead. Never aggregate them into one compensatory score.

The small synthetic reference slice in Mycelix [PR #7094](https://github.com/Luminous-Dynamics/mycelix/pull/7094) currently has 11 local standard-library tests and a closed 12-case JSON matrix with a Draft 2020-12 schema. It is not an implementation competitor to these papers: it is a minimal executable cross-check for the eight #4779 races plus guard-precision and manifest-completeness controls.

Add the following references to the source register:
- Santos-Grueiro, 2026: https://arxiv.org/abs/2607.10487
- Zheng et al., 2026: https://arxiv.org/abs/2609.29522
- Tong et al., 2026: https://arxiv.org/abs/2608.21159
- Rathi et al., 2026: https://arxiv.org/abs/2612.25435
- `tau2-faults`: https://pypi.org/project/tau2-faults/
- Pinned τ²-bench source used by `tau2-faults`: https://github.com/sierra-research/tau2-bench/tree/033bf082f48e4a3c6a1256208e93cf2ce9c3bb6f

## 5. Comparison policy

For any “Luminous beats SOTA” claim, publish the named task/scope, incumbent product/version, tested features, identical input/data rights/budget/operator skill/horizon, ground-truth and evaluator custody, raw results, uncertainty, failures, full operating cost and independent adjudication.

A competitor feature that was not tested or documented is Unknown, not absent. A standard is not conformance. A synthetic oracle is not a field benchmark.

## 6. Source register

- City of Johannesburg ISDP/SPMS announcement (29 August 2025): https://www.joburg.org.za/newsroom/joburg-launches-sas-first-integrated-spatial-data-and-planning-system-2/
- Esri ArcGIS Urban: https://www.esri.com/en-us/arcgis/products/arcgis-urban/overview
- Bentley iTwin: https://developer.bentley.com/itwinplatform/
- Palantir Foundry Ontology: https://www.palantir.com/docs/foundry/ontology
- EPA EPANET: https://www.epa.gov/water-research/epanet
- BattLeDIM: https://battledim.ucy.ac.cy/
- WHO/UNICEF JMP: https://washdata.org/
- WHO GDWQ 2026: https://www.who.int/publications/i/item/9789240121225
- OGC SensorThings: https://www.ogc.org/standards/sensorthings/
- ISO: https://www.iso.org/
