# Global Water-Service Assurance Architecture v0.1

**Status:** Research architecture proposal; not a standard, legal opinion, compliance certificate, or field-validated system.  
**Scope:** Globally portable drinking-water service assurance, with explicit extension points for wastewater, sanitation, hygiene, stormwater and water-resource stewardship.  
**Design rule:** Standardize semantics and evidence contracts globally; keep numeric duties, legal applicability and remedies jurisdiction-specific.

## 1. Executive thesis

The existing South African service-obligation registry is a valuable first jurisdiction adapter, not a global model. The architecture must be built around the proposition experienced by a person or community: whether the water service that reaches them is physically accessible, available when needed, sufficient, safe, acceptable and affordable, and whether failure is detected, remedied and independently verified.

A global system must not export one country's numeric threshold to every country. It must not convert the WHO/UNICEF household service ladder, ISO utility indicators, IBNET utility KPIs, IWA water balance and national legal duties into one interchangeable scalar. These frameworks describe related but distinct layers.

**Proposed architecture:** a small global semantic core + modality-neutral service graph + evidence/claim contract + independently versioned jurisdiction profiles + context-aware benchmark protocol.

The South African Gazette 52814 profile (v0.3) remains an adapter. Its 6 kL/month, 10 L/min, 358 days/year, 48-hour maximum interruption and other legal requirements must not be treated as universal thresholds.

## 2. External landscape and the gap LISE can fill

| Framework | What it does well | What it does not establish alone | LISE relationship |
|---|---|---|---|
| WHO/UNICEF JMP / SDG 6.1.1 | Globally comparable household service ladder. Safely managed drinking water uses an improved source, on premises, available when needed and free from faecal and priority chemical contamination. | A fine-grained operational outage ledger, all national legal duties, utility causal diagnosis, or a single universal numeric meaning of sufficient/affordable. | Treat as the global comparability anchor and preserve the original estimator, denominator, survey frame and confidence. |
| WHO Guidelines for Drinking-water Quality (GDWQ), 4th ed. + first, second and third addenda (17 June 2026) | Health-protective risk management from catchment to consumer, health-based targets, water-safety plans, surveillance, small-supply guidance and risk prioritisation. | A substitute for jurisdictional law, utility engineering diagnostics, or proof that a particular sampled point represents every household and time. | Map risk, WSP, sampling and surveillance claims to the current GDWQ edition; preserve small-supply pathways. |
| ISO 24510:2024 | User needs, service characteristics, assessment criteria and performance-indicator concepts. | A universal regulator, implementation/operating model or statutory threshold. | Use as user/service vocabulary and assessment crosswalk. |
| ISO 24512:2024 | Utility management and assessment across public/private ownership and multiple system development levels, including on-site systems, networks and treatment. | Numeric target values and thresholds; these are expressly outside its scope. | Use as utility-management/service assessment crosswalk, without inventing an ISO pass mark. |
| World Bank IBNET | Large utility benchmarking network: over 5,000 providers in more than 150 countries, with service, operational and financial indicators. | Household-level lived experience, legal applicability, causal diagnosis or proof that the comparison cohort is equivalent. | Preserve IBNET definitions as a distinct utility benchmark; add end-user continuity and cohort context. |
| IWA water balance | Standardized water-input, authorized-consumption, apparent-loss and real-loss accounting concepts. | Safe water at the point of use, adequate household service, equity or affordability. | Keep as the engineering/accounting layer, with measurement uncertainty and explicit system boundary. |
| National law, regulator rules and public-health standards | Binding local duties, thresholds, transition dates, provider responsibilities and remedies. | Global comparability across non-equivalent legal regimes. | Bind as separately versioned, jurisdictional profiles and publish a traceable crosswalk. |

### Important benchmark-design finding

IBNET's published dashboard defines continuity as hours per day the distribution network is supplied, excluding interruptions due to unplanned failures or rehabilitation work. It separately reports the percentage of customers with 24/7 supply. Those are useful utility indicators, but network supply-hours do not prove that a particular household received water, at sufficient pressure/quantity, throughout the day. A service-assurance benchmark must represent the network measure and the customer/household experience as separate propositions.

JMP's 2025 report estimates that in 2024 about 74% of the global population used safely managed drinking-water services; 2.1 billion people did not. The report had safely-managed estimates for 160 countries across six of eight SDG regions. This illustrates both the value of global harmonisation and the need to report data coverage/uncertainty instead of pretending the world is fully observed.

## 3. Global core: common semantics, not common law

The core defines *what kind of proposition is being made*. It does not set the numeric level at which every country must pass.

### 3.1 Service outcome dimensions

Keep these as separate dimensions; never combine them into one weighted score that allows an improvement in one to compensate for a critical failure in another.

1. **Access and physical accessibility** — source type, location relative to dwelling/plot, travel/queue time, delivery-point accessibility, disability and safety barriers.
2. **Availability** — whether water is accessible at the time and in the quantity needed; scheduled supply windows versus observed service.
3. **Continuity and reliability** — outage event frequency, duration, recurrence, predictability, interruptions and time to restoration.
4. **Quantity and sufficiency** — delivered or collected amount per person/household and time period, with purpose, population and local threshold explicit.
5. **Safety and quality** — hazards, parameters, sample design, treatment and risk-management evidence, point/time validity and applicable health standard.
6. **Acceptability** — taste, odour, appearance, cultural and user acceptance where measured; do not conflate acceptability with microbiological safety.
7. **Affordability** — household total cost and payment burden, including tariffs, connection charges, vendor/delivery costs, treatment and collection/storage costs; threshold remains contextual and rights/legal profile-specific.
8. **Equity and distribution** — who benefits and who is excluded; report disaggregated estimates and tails, not only averages.
9. **Resilience and recovery** — ability to sustain/restore service under drought, flood, heat, contamination, infrastructure failure, conflict, displacement and energy disruption.
10. **Remedy and accountability** — complaint accessibility, acknowledgement, action, appeal, compensation/remedy where applicable, and independently verified restoration.
11. **Environmental sustainability** — abstraction, source sustainability, ecological effects, wastewater return/treatment and resource efficiency.

The first eight concern the service experienced by users. The last three concern system resilience, accountability and sustainability. Keep their relationships explicit, not conflated.

### 3.2 Modality-neutral service graph

Represent the service chain as:

`source → treatment → conveyance → access_point → collection → storage → point_of_use`

The graph may omit or branch nodes as appropriate. Attach the responsible actor, geography, evidence source and failure mode to each relevant edge/node.

Supported initial modalities:
- continuous piped household connection;
- intermittent piped connection;
- shared tap/standpipe or community water point;
- borehole/tubewell, protected well, spring or other groundwater source;
- rainwater harvesting;
- delivered, packaged, vendor and tanker supply;
- household/on-site production or treatment;
- community-managed and small water supplies;
- emergency, temporary, seasonal and mixed-source services.

A global model must not require a municipal utility, SCADA, smart meter, internet connectivity or laboratory network as a precondition for describing service. A household survey, structured sanitary inspection or manual delivery log can be valid evidence at a lower or different assurance tier. The tier changes the claim ceiling, not the dignity of the population or the existence of the service.

### 3.3 Observation and claim contract

Each observation or derived claim binds:
- globally stable concept/metric identifier and ontology version;
- subject, population, source/service point and modality;
- spatial scope and geographic boundary version;
- valid time (when the service/event happened) and observed/recorded time;
- expected roster or sampling frame, numerator, denominator and coverage;
- measurement method, unit, aggregation and missing-data rule;
- source/publisher identity assertion, provenance, dependencies and transformation lineage;
- calibration / laboratory quality evidence when relevant;
- uncertainty, quality flags and representativeness;
- source profile and ruleset IDs/digests where a jurisdictional duty is tested;
- claim class and claim ceiling.

Never silently convert: household to connection; people to households; service point to provider coverage; network pressure to delivered quantity; one laboratory sample to year-round area safety; work-order closure to physical repair; physical repair to household service restoration.

### 3.4 Household survey evidence: sufficiency, collection burden and seasonality

The global household layer should include both the W5 core question and the expanded JMP questions, while retaining their distinct reference periods, response codes, eligibility and skip logic.

The W5 question asks whether the household ever lacked sufficient drinking-water quantities when needed during the preceding month. The expanded W3/W4 and XW1–XW11 questions add source location, round-trip collection time including queues, multiple sources, primary collector role, trips, piped-network type, reported availability frequency, the main reason for insufficiency, piped-supply-hour bands, unavailable days, storage capacity/refills/storage sufficiency, small-container observations and wet/dry-season source changes. XW12 point-of-consumption water-quality testing is a separate module.

The LISE implementation keeps these in separate weighted summaries:
- W5 household sufficiency is not an interval uptime percentage.
- W4 "members do not collect" is a valid answer, not zero minutes.
- XW5 is a categorical frequency; XW7 is a categorical hour band, not exact telemetry; XW8 is a reported day count.
- XW6 "too expensive" is one reported reason, not a full affordability or household expenditure estimate.
- XW9 storage is adaptation to intermittency; refill counts for last week and last month cannot be pooled.
- XW11 wet- and dry-season sources remain distinct.
- XW2 collector roles must not be published alongside household member names or line identifiers.

Versioned questionnaire maps preserve W1/W2 routing and structural skips. A national questionnaire adaptation needs its own profile; LISE must not assume every survey uses identical question text, response codes or skip patterns. Survey weights, household-size multipliers, question-specific eligible denominators, missingness and uncertainty remain explicit.

See [JMP W5 household method](JMP_W5_HOUSEHOLD_SUFFICIENCY_EVALUATOR_v0.1.md) and [expanded household water method](JMP_EXPANDED_HOUSEHOLD_WATER_EVALUATOR_v0.1.md).

## 4. Jurisdictional profiles: local rules are first-class

A jurisdiction profile is an independently versioned adapter, never a global default. At minimum it includes:

- issuing authority and authoritative source citation;
- jurisdiction, territorial boundary and affected provider/service class;
- applicable population, connection/source modality and responsible duty holder;
- stable obligation ID, clause/rule, obligation type and normative status;
- threshold, unit, comparator, denominator and measurement method;
- effective-from, effective-to, transition deadline and as-of semantics;
- exceptions/exemptions, enforcement body, grievance/appeal/remedy;
- profile version, source digest, interpretation/review status and change history.

Distinguish:
- **global monitoring definition** (e.g. JMP service ladder);
- **global health guidance** (e.g. WHO GDWQ risk management);
- **international management/indicator framework** (e.g. ISO/IBNET/IWA);
- **national/regional law or regulator rule** (binding only under its scope);
- **provider/customer contract or policy** (contractually scoped);
- **community-defined service objective** (clearly identified as such).

A more stringent local duty can coexist with the global monitoring definition. A local law must not be weakened because a global indicator is easier to satisfy. A global indicator must not be described as a legal compliance certificate.

## 5. Evidence tiers and claim ceilings

Use assurance tiers as a description of evidence quality, not as a ranking of communities:

- **E0 — declared:** provider/community self-report, methodology and scope identified.
- **E1 — structured:** documented household survey, census, administrative export, manual service log or inspection, with roster/sampling frame and quality controls.
- **E2 — instrumented:** operational telemetry, metering or laboratory data with method, calibration/QC, coverage and provenance.
- **E3 — corroborated:** independent cross-source reconciliation or field verification; dependencies and conflicts are disclosed.
- **E4 — independently assured:** independent audit against a published protocol with replicable raw evidence, sampling design, adverse-case disclosure and signed report.

E4 is not automatically “true”; assurance itself can be scoped, wrong or conflicted. No tier upgrades are automatic. A missing sensor or unavailable internet connection must never be silently interpreted as a service failure or a service pass.

Publish separate fields for source reliability, population coverage, time coverage, measurement uncertainty, and independence. Do not hide them in one confidence score.

## 6. Core benchmark suite: GWSA-Bench v0.1

The Global Water Service Assurance Benchmark is proposed as a modular suite. It does not rank all countries or utilities in one table.

| Lane | Main question | Metrics / tests | Required holdouts |
|---|---|---|---|
| G0 Semantic interoperability | Did we preserve the meaning when profiles and evidence cross systems? | Schema-validity; exact profile/digest/unit/scope/time binding; mutation negatives; no silent unit conversion | profile/version and jurisdiction holdout |
| G1 Global access & service level | Does the population receive a JMP-comparable service, with the original assumptions preserved? | JMP ladder mapping; source type; on-premises; availability; contamination; collection/queue time; household survey agreement | country/provider/time and rural/urban holdout |
| G2 Availability & continuity | Does the user receive water when needed, rather than merely observing network supply? | household/source-hour availability; scheduled vs unscheduled outages; outage duration/recurrence; p50/p95/p99 restoration; event and time coverage | time-forward, network zone and modality holdout |
| G3 Quantity & sufficiency | How much reaches each person/household, when and for what purpose? | L/person/day or local unit; household-month volume; delivery trip volume; water-point throughput; uncertainty and missingness | household/cohort/season holdout |
| G4 Safety and public health | Is water safe at relevant points and across the claimed period? | hazard/risk coverage; WSP implementation; sampling-plan completeness; parameter/frequency coverage; laboratory QC; unsafe-event recall; sample representativeness | supply-system, laboratory, parameter and season holdout |
| G5 Equity and remedy | Are failures concentrated in particular groups, and are they remedied? | worst-decile coverage; subgroup gaps; collection burden; complaint resolution and appeal; restoration confirmation | subgroup and geography holdout |
| G6 Engineering and efficiency | How efficiently does the provider operate without sacrificing service? | IWA water balance; NRW components; real/apparent losses; pressure, energy and cost; leak detection/localisation; verified repair and service recovery | topology, site, event and provider holdout |
| G7 Resilience and sustainability | Does service persist through shocks without exhausting the source or shifting harm? | service loss under shock; recovery time; safe contingency coverage; source stress; energy/water intensity; wastewater/environmental indicators | hazard, climate zone and scenario holdout |
| G8 Evidence integrity | Can a claim be reproduced and independently checked? | provenance completeness; source dependency graph; calibration/lab validity; roster reconciliation; uncertainty calibration; tamper/missing-data negatives | independent assessor and source-system holdout |

### 6.1 Required negative controls

At minimum:
- household population replaced by connection count without conversion;
- changed service-area boundary with stale denominator;
- household survey weights omitted or double counted;
- missing days imputed as continuously available;
- scheduled rationing relabelled as no interruption;
- distribution-network supply hours presented as household access;
- one passing sample promoted to annual/zone-wide quality;
- only favourable sample points retained;
- failed or inaccessible households dropped from the expected roster;
- vendor/tanker source treated as on-premises access without collection burden;
- wastewater compliance substituted for drinking-water safety;
- mean service passes while a subgroup/worst-decile fails;
- NRW improves while service availability or quantity deteriorates;
- legal profile expires or is replaced but its digest remains asserted;
- local law threshold imported into another jurisdiction;
- work-order closure represented as verified repair and restored service;
- conflicting source records collapsed without a contest/uncertainty state.

### 6.2 Proposed target gates (not current results)

- **Critical false-green:** zero false safe/compliant dispositions in at least 3,000 frozen high-severity negative controls. Publish sample composition and one-sided confidence bounds; this is a test-set result, not a field guarantee.
- **Critical event detection:** target ≥95% recall at a predeclared alert budget; report precision, false alerts per 1,000 service-point-days and per-modality slices.
- **Uncertainty:** nominal 90%/95% intervals should achieve 90%/95% empirical coverage on genuinely held-out sites/seasons; report width and subgroup conditional coverage.
- **Semantic integrity:** 100% rejection of frozen profile/unit/denominator/scope/valid-time mutation controls; zero silent coercion.
- **Roster and coverage:** report exact completeness and reconciliation rates; no PASS with incomplete or unverified expected population.
- **Equity:** never accept aggregate improvement as a pass if a critical subgroup floor regresses. Publish worst-decile outcomes, confidence intervals and coverage for each subgroup.
- **Operational impact:** only claim improvement against matched baseline and independent post-action check. Initial stretch goal: ≥25% reduction in p95 time-to-restoration while preserving safety, access, quantity and equity.
- **External validity:** every headline result must include leave-one-provider-out, leave-one-jurisdiction-out, forward-in-time and leave-one-modality-out results where the data support those splits.

Thresholds above are aspirational benchmark gates. Before use as acceptance tests, preregister the event definition, denominator, alert budget, confidence method, adjudication oracle, sampling plan and costs.

## 7. How to compare with industry without misleading rankings

Always report three views side-by-side:

1. **Absolute service outcome:** population coverage, users affected, severity, safety, sufficiency, tail and uncertainty.
2. **Context-matched operating comparison:** provider peers matched on size, density, topology, climate/water stress, source modality, income/capacity, age of infrastructure and service mandate. Publish both raw and adjusted values; adjustment must not erase inequity.
3. **Local duty compliance:** exact applicable jurisdiction profile, effective dates, responsible entity, denominator and evidence tier.

Use IBNET for compatible utility operational/financial indicators; JMP for comparable household service levels; WHO GDWQ for risk management and water safety; ISO 24510/24512 for user and utility assessment vocabulary; IWA for water balance and losses; Symtropy #4963 for hydraulic/diagnostic benchmark populations. These are matched complementary baselines, not competitors to be replaced.

Do not create a single “best water utility” leaderboard. Publish cohorts, distributions, data coverage, sample sizes, contextual matching, uncertainty, and non-comparability reasons. An unobserved provider is not a zero and a provider without telemetry is not automatically a poor performer.

### JMP 2025 statistical comparator: implement the method boundary, not a shortcut

The 2025 JMP household report's Annex 1 is the current method comparator for safely managed drinking-water statistics. It is more than a questionnaire mapping:

- **Country coverage gate:** JMP only produces country-level safely-managed estimates when data are available for at least 80% of the relevant population. This is an estimate-publication/coverage rule, not an individual's service threshold and not a universal rule for every LISE study.
- **Country trend estimation:** the report uses linear regression when two or more data points cover at least five years, with its specified extrapolation limits. The exact estimation method, survey rounds, data selection and adjustments must be retained when comparing a LISE microdata summary with JMP.
- **Three separate criteria:** JMP separately estimates the share of improved-source users whose water is (1) accessible on premises, (2) available when needed and (3) free from contamination.
- **Non-compensatory aggregation:** each of those three criterion estimates is multiplied by the proportion of the population using improved drinking-water sources. The safely-managed estimate is the **minimum of the three resulting population shares**, not a weighted average in which strong quality can compensate for poor access or availability.
- **Minimum data for country estimate:** JMP produces a safely-managed country estimate only when water-quality data and at least one of the other two criteria (accessibility or availability) are available.
- **Regional/global evidence coverage:** the report uses separate 30% actual-data coverage conditions for regional/global estimation. The criteria for safely-managed drinking water are estimated as weighted averages among urban, rural and national populations where data cover at least 30% of the regional population using improved drinking water; the criteria are then multiplied by the improved-source share, and the minimum is used for safely-managed service.

Do not confuse the 80% country-level coverage gate with the regional/global 30% data coverage requirements. Nor should these JMP statistical rules be turned into local legal thresholds, an evaluator's arbitrary minimum sample coverage, or universal user rights.

**LISE implementation implication:** keep the three JMP criterion estimates, improved-source share, population denominators, geographic strata, survey data vintage, coverage gates, model/estimation method and uncertainty as separately auditable artifacts. A W5-only microdata summary is not the official JMP availability trend. The W3/W4/XW and operational interval evaluators are diagnostic and complementary evidence, not a reproduction of the full JMP estimate. We should benchmark any eventual SDG 6.1.1-compatible integration against official JMP-derived country/region values, preserving their data coverage and estimation methods.

### 7.1 Current leak-diagnosis frontier (literature checked 17 December 2026)

Recent studies make clear why the engineering lane must not be reduced to headline accuracy:

| Evidence | Result reported | Interpretation / limitation |
|---|---|---|
| Ranganathan et al., *Journal of Water Process Engineering* (May 2026), DOI 10.1016/j.jwpe.2026.110114 | 47,000+ EPANET/WNTR Net3 simulated scenarios; all compared models exceeded 95% binary detection accuracy; RF/XGBoost/LightGBM top-1 localization was about 75–77%. | Strong common-harness simulation baseline; it does not establish cross-network field performance. Localization remains harder than detection. |
| Calibrated Moroccan district study, *AQUA* (2026), DOI 10.2166/aqua.2026.300 | 648 scenarios, 10 pressure and 5 flow sensors; detection PR-AUC 0.901, zone accuracy 0.700, nearest-sensor accuracy 0.423 and top-5 pipe accuracy 0.122 over 171 candidate pipes. | Spatial precision collapses as the question moves toward the actual pipe. This points to sensor layout and physical identifiability, not only model selection. |
| Pipe-level Net2 simulation study, *Water Supply* (1 Oct 2026), DOI 10.2166/ws.2026.205 | 16,000 simulated single-leak cases; reported 98.09% validation accuracy. | One benchmark network and simulated leakage; field and cross-network validation were identified as future work. |
| Farah & Shahrour systematic review (11 Sep 2026), DOI 10.3390/w18182267 | 90 studies reviewed; substantial variation in datasets, scenario definitions, metrics and validation. The review found that high reported accuracy across papers is rarely directly comparable. | A reporting and evaluation-protocol gap remains even with many models and datasets. |

**Benchmark consequences**

- Binary point-level accuracy is not the primary frontier. Report event recall, precision, false alarms per month or per 1,000 service-point-days, detection lead time, event duration, severity, and operator workload.
- Localization must report Top-1/Top-5, pipe-distance error, uncertainty/calibration, and the fraction of the network physically observable. Do not score a model as poor for a physically unidentifiable location without also reporting identifiability; do not allow it to guess anyway.
- Separate conditional model skill from coverage/observability. Publish `P(correct | identifiable)`, identifiability coverage, abstention rate and action coverage separately.
- Use leave-one-network-out, topology/site holdout, time-forward holdout, sensor-removal/noise tests and real operational populations. Random splits over windows from the same network can overstate transfer.
- Evaluate the full action chain: detection → localisation → field inspection → authorised repair → independent repair verification → household/source service restoration. A model metric is not an end-user outcome.
- The practical frontier for Symtropy + LISE is therefore not merely beating 95% simulated detection. It is better calibrated, observability-aware decision support, lower false dispatch cost, verified restoration and measurable non-regression in affected households.

## 8. Paradigm shifts and research hypotheses

1. **From utility-centric scorecards to person-centred service graphs.** Hypothesis: linking source, access-point and household evidence will reveal failure modes concealed by network-level averages.
2. **From universal thresholds to portable semantics plus local rules.** Hypothesis: explicit jurisdiction adapters improve global comparability without exporting inappropriate thresholds.
3. **From scalar ranking to non-compensatory outcome vectors.** Hypothesis: separating rights/safety floors from operating efficiency prevents a utility from “scoring well” while some households receive unsafe or insufficient service.
4. **From snapshots to bitemporal event histories.** Hypothesis: valid-time/observed-time reconstruction reduces hindsight bias and permits auditable historical decisions.
5. **From detect-and-report to verify-the-restoration.** Hypothesis: independent confirmation at the point of service improves the link between engineering activity and user benefit.
6. **From sensor supremacy to evidence pluralism.** Hypothesis: structured surveys, manual logs and sanitary inspections can support useful claims in low-resource settings when their limitations and claim ceilings are explicit.
7. **From pooled model accuracy to observability-conditioned performance.** Hypothesis: diagnosis should abstain when the sensor/data configuration cannot distinguish faults; report identifiability and value-of-information separately.
8. **From average coverage to distributional service assurance.** Hypothesis: worst-decile and subgroup monitoring detects exclusion sooner than national/provider averages alone.
9. **From static efficiency to resilience and remedy.** Hypothesis: measuring safe contingency and recovery yields a more useful account of service performance under shocks than NRW or cost alone.

These are falsifiable research hypotheses, not findings.

## 9. Integration with Luminous systems

- **Mycelix LISE:** global concept vocabulary, jurisdiction profile versions, denominator semantics, evidence/claim ceilings, rights/remedy and institution/service outcome assurance.
- **Symtropy / CivBench #4963:** hydraulics, sensor observability, event detection/localisation, active sensing, leak/repair diagnostics and engineering populations. Continue as the diagnostic owner; do not duplicate the solver or dataset.
- **Symthaea:** hypothesis generation, anomaly triage, planning and human-readable explanations. It cannot self-authorize actions or establish physical truth.
- **Sol-Atlas:** spatial boundaries, source/access-point/service graph and provenance. Geospatial location must not disclose household-sensitive data by default.
- **Mycelix source/authority/evaluator owners:** retain canonical identity, evidence, authority, bitemporal and independent evaluator controls. Do not fork them into LISE.

Operational loop:

`observe → qualify → diagnose → deliberate → authorize → act → independently verify → confirm service restored → measure distributional outcome`

Unknown or unsupported status blocks a strong claim; it does not silently become pass or fail.

## 10. Global pilot sequence

**Phase A — Semantics and synthetic controls**
- Freeze the core vocabulary and profile schema with zero jurisdiction-specific numeric defaults.
- Crosswalk JMP, GDWQ 2026, ISO 24510/24512:2024, IBNET, IWA and South African v0.3.
- Build modality/household/network negative controls and semantic mutation tests.

**Phase B — Multimodal data pilots**
- Recruit a diversity-first pilot, not only well-instrumented utilities: continuous and intermittent piped, shared points, rural/small supplies and delivered/emergency supply across at least three distinct regions and legal systems.
- Aim initially for 6–10 consenting service providers or community systems across at least 3 regions; this is a pilot design goal, not a representative global sample.
- Pair provider records with sampled household experience and independent water-quality/field verification where ethically and practically feasible.

**Phase C — External validity**
- Expand toward 100+ providers/community systems across 20+ jurisdictions and at least five service modalities, subject to consent, data quality and capacity. This is a scale ambition, not an inference about statistical representativeness.
- Publish data dictionary, sampling frame, protocol, exclusion log, uncertainty, independent review and reproducible aggregates.

**Phase D — Intervention evaluation**
- Preregister stepped-wedge, matched-zone or other suitable causal evaluation where ethical and operational constraints permit.
- Evaluate service improvement, not just model accuracy: did unsafe exposure fall, did interruptions shorten, did access/quantity improve for underserved cohorts, and was the restoration sustained?

## 11. Governance, privacy and safeguards

- Household-level service data can expose location, income, health risk, tenure, displacement and political vulnerability. Minimise data, pseudonymise identifiers, use coarse/public geographies by default and keep sensitive microdata under local governance and access controls.
- Do not publish maps that enable targeting or retaliation against vulnerable water points or communities.
- Community members must be able to contest a provider record, add counter-evidence and see how a claim was derived.
- Never let a model decide legal applicability, tariff eligibility, indigent status, service cut-off or enforcement by proxy.
- An independent reviewer must be able to reproduce the aggregate from source manifests and frozen transformations without receiving unnecessary personal data.
- Report failures, missingness, conflicts of interest and adverse outcomes; do not optimise only the visible KPI.

## 12. Immediate implementation priorities

1. Keep the 50-obligation South African v0.3 registry as a jurisdiction adapter.
2. Add global-core vocabulary and profile schema without numeric defaults.
3. Extend evaluator coverage in a principled order: availability/continuity, quantity by modality, collection burden, safety sampling coverage, then affordability/equity/resilience/remedy.
4. For each evaluator, require a separate oracle, frozen boundaries, complete denominator, missingness semantics, time semantics and mutation negatives.
5. Integrate service outcomes with Symtropy #4963's diagnostic evidence without duplicating the diagnostic stack.
6. Do not call the system globally conformant, globally representative, field effective or SOTA-beating until independent multi-jurisdiction field evaluation demonstrates it.

## References
- WHO/UNICEF JMP, *Progress on household drinking water, sanitation and hygiene 2000–2024: special focus on inequalities* (2025), Annex 1, country and regional estimation methods, pp. 108–110: https://data.unicef.org/wp-content/uploads/2025/08/jmp-2025-wash-households-launch.pdf

- WHO/UNICEF JMP, *Progress on household drinking-water, sanitation and hygiene 2000–2024: Special focus on inequalities* (26 Aug 2025): https://washdata.org/reports/jmp-2025-wash-households
- UNICEF data, SDG 6 / household drinking-water definitions: https://data.unicef.org/topic/water-and-sanitation/drinking-water/
- WHO, *Guidelines for drinking-water quality*, fourth edition with first, second and third addenda (17 Jun 2026): https://www.who.int/publications/i/item/9789240121225
- WHO, *Drinking-water* fact sheet (19 Nov 2026): https://www.who.int/news-room/fact-sheets/detail/drinking-water
- ISO 24510:2024: https://www.iso.org/standard/81484.html
- ISO 24512:2024: https://www.iso.org/standard/82490.html
- World Bank, New IBNET overview: https://newibnet.org/about-ibnet
- World Bank, New IBNET dashboard definitions: https://newibnet.org/sites/default/files/2023-10/1.%20Dashboard%20Definitions-%20All.pdf
- Ranganathan et al. (2026), *Benchmarking Diverse Learning Architectures for Leak Detection and Localization in Water Distribution Systems*, DOI: https://doi.org/10.1016/j.jwpe.2026.110114
- Farah & Shahrour (2026), *Standardization and Benchmarking of Datasets and Evaluation Protocols for Machine Learning-Based Water Leak Detection*, DOI: https://doi.org/10.3390/w18182267
- Moroccan sparse-monitoring diagnostic benchmark (2026), DOI: https://doi.org/10.2166/aqua.2026.300
- Pipe-level Net2 localization benchmark (2026), DOI: https://doi.org/10.2166/ws.2026.205
- IWA water-balance terminology background: https://www.wateraid.org/et/sites/g/files/jkxoof401/files/2024-07/M2-Key%20Performance%20Indicators%20%26%20Benchmarking%20-WaterAid-%20EWTI.pdf
- South African Government Gazette 52814 / GN 6292 (6 Jun 2025): https://www.gov.za/sites/default/files/gcis_document/202506/52814gon6292.pdf
