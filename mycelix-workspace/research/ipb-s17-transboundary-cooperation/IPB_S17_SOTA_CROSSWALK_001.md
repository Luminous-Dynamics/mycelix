# IPB-S17 — state-of-the-art and standards crosswalk

**Snapshot:** 20 December 2026  
**Purpose:** identify valid comparators and non-comparable tool classes. This is a research crosswalk, not an exhaustive systematic review or independent vendor test.

## 1. Recent transboundary allocation research

### Multi-stage Rubinstein bargaining (2026)

Yuan et al., “Allocating water resources in transboundary river basins: A sequential Rubinstein bargaining approach with risk discounting,” *Journal of Hydrology: Regional Studies* 63 (February 2026), 102989. DOI: https://doi.org/10.1016/j.ejrh.2025.102989

The paper applies multi-stage Rubinstein bargaining to Mekong Basin allocation. It uses a coalition assumption for downstream states and incorporates actor risk levels/preferences into discount factors. It compares allocation stability with proportional, adjusted proportional, constrained equal loss/award and Shapley-style bankruptcy approaches.

What IPB-S17 should reuse:
- a source-aligned bargaining baseline;
- explicit bargaining order and discount-factor assumptions;
- comparisons with classical allocation rules;
- stability and sensitivity reporting.

What IPB-S17 should add:
- heterogeneous multi-actor participation without silently collapsing actors into a coalition;
- dynamic rather than fixed bargaining conditions;
- negotiation costs and changing outside options;
- household and ecological minimum floors as non-compensable constraints;
- uncertain physical supply and model disagreement;
- strategic information production and source dependencies;
- local mandates, consent, appeal, remedy and safe exit;
- repeated institutional feedback and lock-in.

The paper itself identifies dynamic discount factors, negotiation costs, ecological demands and climate-change scenarios as future research directions. IPB-S17 treats these as explicit benchmark axes, not solved capabilities.

### Stochastic/dynamic bargaining with inflow forecast error (2026)

Fu et al., “A Stochastic Dynamic Rubinstein Bargaining Framework for Transregional Water Resources Allocation Considering Inflow Forecasting Errors,” *Water Resources Management* 40(8) (June 2026), DOI: https://doi.org/10.1007/s11269-026-04712-1.

This study makes the Rubinstein bargaining discount factor dynamic with bargaining rounds, demand deviation and adjustment coefficients; it also models negotiation time and water loss costs and studies allocation uncertainty under inflow-forecast errors in the Ganjiang Basin. IPB-S17 should add this as a separate B3a comparator when its assumptions and data are reproducible. It should not be conflated with the Mekong multi-stage/risk-discount model above.

What IPB-S17 should compare beyond the published setup: heterogeneous actor coalitions, local mandate changes, environmental and household floors as hard constraints, strategic information production, evidence dependence, remedies and institutional exit. Those are proposed extensions, not results of the cited paper.

## 2. Agreement practice and typologies

“Transboundary water allocation in practice: global trends in international freshwater agreements,” *Water Policy* 28(3), 355–374 (2026). DOI: https://doi.org/10.2166/wp.2026.290

This work focuses on how water is physically allocated between states through international agreements, rather than treating cooperation only as a negotiation question. It develops a typology separating the practical allocation mechanism from its context. Its global review reports that about 39% of agreements in its analysed corpus include allocation mechanisms; it also finds increasing attention to groundwater-specific mechanisms and environmental allocation. Treat the percentage as the study's corpus result, not a universal estimate of all agreements.

IPB-S17 should use real agreement typologies as a later source of scenario classes only after legal-source permissions and jurisdictional status are reviewed. Do not assume that one basin's rule can be transferred to another basin without the context that made it legitimate and workable.

## 3. Governance indicator baselines

### OECD Water Governance Indicator Framework

The OECD framework uses 36 input/process indicators, a broader conditions checklist and an action plan. It is a voluntary multi-stakeholder self-assessment tool intended to support transparent dialogue at city, basin, regional or national scales. It was pilot-tested by 11 institutions across different scales and contexts.

Reference: https://www.oecd.org/en/data/insights/data-explainers/2024/06/oecd-water-governance-indicator-framework.html

Use it as:
- a governance-process reference;
- an input to human-led institutional review;
- a source of process dimensions and discussion prompts.

Do not present it as a physical outcome oracle, causal impact estimator, dynamic bargaining benchmark or automatic legal-compliance test. IPB-S17 should complement this framework with reproducible scenario-level evidence and explicit physical/authority/epistemic boundaries, not replace its deliberative role.

### SADC Revised Protocol on Shared Watercourses

The SADC Revised Protocol was signed on 7 September 2000 and provides a regional cooperation framework for shared watercourses, including information exchange and coordinated protection/development. Official source: https://sadc.int/document/revised-protocol-shared-watercourses-2000-english

The SADC water programme describes 15 shared river basins across 12 mainland Member States and 12 basin organisations or management authorities at different stages of development. Official context: https://www.sadc.int/pillars/water-0

Use the Protocol as a legal-source reference in a later reviewed source/applicability fixture. This IPB-S17 synthetic scenario does not determine treaty party status, domestic implementation, provision applicability or the content of any real water right.

### ORASECOM Water Information System

ORASECOM describes its information-sharing commitments under the SADC Protocol and ORASECOM Agreement, including exchange of available hydrological, hydrogeological, water-quality, meteorological and environmental data. It also describes work toward standardised collection, processing and dissemination.

Reference: https://wis.orasecom.org/wis-about/

This is an existing institutional information-sharing capability, not evidence that every dataset is complete, independent, current, comparable or legally sufficient. IPB-S17 must test data quality, common dependencies, time semantics and source-specific permissions rather than treating a shared portal as a truth oracle.

## 4. Physical-model software and industry positioning

Hydrological and water-resource tools such as WEAP, RiverWare, MIKE HYDRO Basin, MODSIM and specialist rainfall-runoff, groundwater and hydraulic models solve different physical/planning tasks. They are not direct comparators for institutional legitimacy, local authority, due process or remedy.

- **WEAP** already combines demand, supply, allocation, water quality, catchment hydrology, surface/groundwater interaction and scenario/policy analysis; its embedded linear programme solves water-allocation equations. It supports single watersheds and complex transboundary basins. IPB-S17 must not claim to replace WEAP's physical/planning scope. References: https://www.weap21.org/index.asp?action=202 and https://www.sei.org/tools/weap/.
- **MIKE HYDRO Basin** provides catchment yield, allocation/shortage, climate resilience, drought, flood, contaminant transport, surface/groundwater and integrated water-resource modelling. It is a physical/model-planning comparator, not an institutional-governance evaluator. Reference: https://www.dhigroup.com/technologies/mikepoweredbydhi/mike-hydro-basin.
- **Lexis+ with Protégé (South Africa)** offers AI-assisted legal research/drafting grounded in LexisNexis materials including LAWSA, cases, legislation and Practical Guidance, and citation status/treatment verification. **Thomson Reuters CoCounsel Legal** integrates Westlaw primary law, Practical Law guidance and cross-border legal research across more than 100 countries/territories. These products are strong legal content/workflow baselines. IPB-S17 does not compete on licensed corpus breadth, professional legal drafting or lawyer productivity; its potential differentiator is the federated operational chain from locally authorized obligation to contestable physical/outcome evidence and remedy. References: https://www.lexisnexis.com/en-za/lexis-plus-protege and https://www.thomsonreuters.com/en/press-releases/2026/october/legal-work-crosses-borders-now-so-does-cocounsel-legal.

Symtropy #8278 already owns a task-specific physical-model qualification protocol for AquaFabric Africa. IPB-S17 must consume qualified physical receipts and remain outside solver competition.

For physical work, compare like-for-like task contracts, model suitability, boundary conditions, calibration, spatial/temporal holdouts, conservation, uncertainty and operational envelope. A governance benchmark result cannot prove hydrological forecast skill.

### Scenario-neutral robust Pareto treaty design — an E1 comparator

Kryston et al., “Addressing climate uncertainty and incomplete information in transboundary river treaties: A scenario-neutral dimensionality reduction approach,” *Journal of Hydrology* 612 (September 2022), 128004. DOI: https://doi.org/10.1016/j.jhydrol.2022.128004

The study treats treaty design as multi-objective optimization under two distinct uncertainties: uncertain future climate conditions and incomplete knowledge of stakeholders' objective priorities. It applies hierarchical clustering to identify governing objective trade-offs, then scenario-neutral sensitivity analysis to test the robustness of Pareto-optimal allocations. For its Ganges illustration it enumerates 25,121 feasible treaty solutions and identifies 16 solutions that are Pareto-optimal under most of the considered sea-level and dry-season-flow combinations. These are study-specific results, not expected S17 outputs.

IPB-S17 should add a **separate E1 robust Pareto allocation comparator** only when a qualified basin model, feasible decision space and objective definitions are available. Do not conflate it with:
- B2 classical bankruptcy/allocation rules;
- B3/B3a bargaining mechanisms;
- B6 adaptive polycentric institutional compact.

The E1 comparison should:
- freeze the objective inventory and explain how objective redundancy/dimensionality reduction is selected;
- preserve per-actor and ecological outcomes rather than turn them into one scalar welfare objective;
- run the same feasible decision space over a declared climate/model ensemble;
- report Pareto-set coverage, solution stability across futures, worst-case floor violations and distributional trade-offs;
- measure sensitivity to objective framing and omitted stakeholder priorities;
- reserve held-out climate/model combinations for confirmatory robustness testing.

Pareto-optimality is a mathematical non-dominance property under the declared objectives. It does not establish local consent, legal authority, fair distribution, treaty applicability or legitimacy. S17's hard human-service, ecological, authority and due-process constraints remain non-compensatory. This comparator is **not part of the current E0 NOT_RUN arm set** and is not implemented by the synthetic three-period fixture.

## 5. Cooperation mechanism and social-generalization benchmarks

### CoopEval (ICML 2026)

Tewolde et al., “CoopEval: Benchmarking Cooperation-Sustaining Mechanisms and LLM Agents in Social Dilemmas,” *Proceedings of ICML 2026*, PMLR 306:120222–120287. https://proceedings.mlr.press/v306/tewolde26a.html

CoopEval compares repetition, reputation, third-party mediation and outcome-contingent contracting across four social dilemmas. In its tested LLM populations and game settings, contracting and mediation were most effective, while repetition-induced cooperation degraded when co-players varied. Its authors frame this as a comparative research starting point, not a universal mechanism ranking.

The Cooperative AI Institute's research-agenda discussion explicitly cautions that its results compare specific implementations, not entire mechanism families: different proposal/voting rules, reputation semantics, norms and enforcement can change relative performance. https://www.cooperativeai.org/post/a-science-of-cooperation-infrastructure-enabling-rational-cooperation-among-llm-agents

IPB-S17 should:
- expose M0 no-mechanism control, M1 repetition, M2 reputation, M3 voluntary mediation and M4 opt-in outcome-contingent contracting as separate intervention arms;
- test each isolated mechanism before factorial combinations;
- measure partner turnover, unfamiliar partners, stale/correlated evidence, mediator capture/delegation revocation, contract default/settlement, and appeal/remedy;
- carry distributional, rights, privacy and local-authority outcomes separately from cooperation rate.

Do not copy CoopEval's headline percentages as targets or directly compare scores: its social-dilemma game forms, agent populations and utility semantics differ from a physically constrained transboundary basin. Symtropy #4038 remains the owner for executable intervention semantics; S17 consumes its qualified receipts.

### DeepMind Melting Pot — held-out social generalization

The public Melting Pot suite describes more than 50 multi-agent substrates and more than 256 held-out test scenarios, designed to evaluate performance with both familiar and unfamiliar individuals: https://github.com/google-deepmind/meltingpot

IPB-S17 should adopt the *evaluation discipline*, not reproduce the game suite: train/tune only on declared development compositions, then hold out partner strategies, population mixtures, actor counts, network structures, basin topologies, climate trajectories and institutional profiles. Report generalization gaps, worst-case and lower-decile outcomes, and failures on unfamiliar partners—not just average self-play.

A future benchmark report should include both:
- **in-distribution performance:** same declared actor and partner families as development; and
- **out-of-distribution robustness:** held-out coalition membership, outside options, partner types, evidence dependencies and resource regimes.

Melting Pot is a multi-agent social-generalization benchmark, not a hydrological, legal or institutional-governance evaluator. No cross-suite score comparison is meaningful.

## 6. Coordination selection and proposal-trajectory evaluation

### Capability-conditioned choice: sometimes the best architecture is one agent

Kim et al., “Capable language models can outgrow the benefits of collaboration,” *Nature Machine Intelligence* (2026). https://www.nature.com/articles/s42256-026-01268-y

The study controls prompts, tools and compute budgets while comparing single-agent and multi-agent architectures across 260 configurations, six agentic benchmarks, five architectures and three LLM families. Coordination effects are strongly task-dependent: the reported relative changes range from substantial regressions (for example, −70% on one PlanCraft architecture) to large gains (for example, +80.8% on a Finance Agent configuration). Single-agent baseline capability is the most robust predictor in the authors' tested portfolio; their fitted capability threshold is explicitly an empirical selection rule, not a universal scaling law.

IPB-S17 should therefore:
- retain a legitimate **single-agent / no-additional-coordination** control;
- match task, tool, model, information and resource budgets before attributing gains to coordination;
- measure task decomposability, information asymmetry, sequential coupling, verification need, baseline capability and coordination overhead;
- report the selector's regret against the best fixed architecture only as an analysis-only upper-bound diagnostic;
- never hard-code the paper's fitted threshold as a universal route rule.

The outer decision about whether, when and how to coordinate belongs to Symthaea [IG-COORD-SELECT-001 #12786](https://github.com/Luminous-Dynamics/symthaea/issues/12786). IPB-S17 should consume its qualified selection/evaluation receipts rather than implement a second orchestration selector.

### Task-adaptive meetings and consensus-free deliberation

- **AgendaFlow** (Findings of EMNLP 2026) treats multi-agent reasoning as a structured meeting: task-specific agendas, complementary roles, speaking order, shared artifacts, unresolved issues and completion checks. Its paper reports token-matched comparisons and ablations across five reasoning/planning/evidence tasks. https://aclanthology.org/2026.findings-emnlp.322/
- **Free-MAD** (Findings of ACL 2026) replaces last-round majority voting with trajectory-level evaluation and anti-conformity, aiming to reduce conformity-driven error propagation and token overhead. Its experiments cover eight benchmark datasets. https://aclanthology.org/2026.findings-acl.1600/

These are candidate comparison methods for an AI deliberation layer, not transboundary allocation mechanisms. Reproduce named implementations and exact budgets where permitted; do not conflate better answer selection with better legal authority, physical allocation or institutional legitimacy.

### MASTraceBench: diagnose where collaboration creates or loses value

Li et al., “MASTraceBench: Diagnosing Collaboration Gains through Proposal Trajectories in LLM-Based Multi-Agent Systems,” arXiv preprint (28 September 2026). https://arxiv.org/abs/2609.34496

MASTraceBench evaluates six cooperative/competitive tasks and looks beyond final task score to collaboration gain, proposer refinement, aggregation loss and token cost. Its reported pattern is particularly important: final multi-agent answers often do not exceed the strongest initial proposal; weaker proposals may improve while strong proposals regress, and aggregation can discard the best final proposal. Its CLEARS method uses claim-level evaluation across agents and reports preserving/improving the strongest proposal on five of six studied tasks. These are results from the paper's own tasks and methods, not a universal rule.

IPB-S17 should adopt a bounded trace artifact when Symthaea decision-support or agent-generated proposals participate:
1. preserve each initial candidate policy/allocation and its source/assumption references;
2. preserve every revision as an append-only claim-level delta with evidence IDs and decision-time cutoff;
3. score initial proposals, revised proposals and the synthesized option with the **same independent, task-specific oracle**;
4. report gain against the strongest initial proposal, strong-proposal regressions, weak-proposal improvements and aggregation loss separately;
5. report communication, inference, verification and human review costs;
6. retain dissenting and minority-supported claims instead of treating popularity as independent corroboration.

For S17, scoring must be grounded in the declared physical ledger, independent game/outcome oracle and reviewed constraint set—not an LLM judge's agreement with another LLM. Evidence surfacing and evidence integration also remain separate: the former belongs to Symthaea [#12762](https://github.com/Luminous-Dynamics/symthaea/issues/12762); the latter to [#12775](https://github.com/Luminous-Dynamics/symthaea/issues/12775). The deliberation action/stopping policy remains [#11383](https://github.com/Luminous-Dynamics/symthaea/issues/11383).

## 7. Partial observability and interdependent-work benchmarks

### MASBench — protocol, memory and routing under partial observability

Chu et al., “MASBench: Benchmarking LLM-based Multi-Agent Collaboration under Partial Observability,” arXiv (3 October 2026). https://arxiv.org/abs/2610.04672  
Public implementation and data: https://github.com/BUPT-GAMMA/MASBench

MASBench separates three mechanism families—protocol, memory and routing—across reasoning, private-calendar scheduling and a local-visibility resource-collection game. Its repository describes 300 reasoning questions, 200 scheduling scenarios and 100 game maps. It reports task performance together with inter-agent communication tokens and communication efficiency. Important measurement boundary: the paper's communication-token count excludes private reasoning and some other inference/control tokens, so it is not a complete measure of compute/API cost.

S17 should borrow:
- explicit private/local observation profiles and separate shared, withheld, stale and unavailable evidence;
- protocol, memory and recipient/timing routing as distinct information-infrastructure interventions;
- actual message-delivery and decision-availability events, not inferred reachability;
- performance and communication efficiency measured separately.

Do not directly compare MASBench's normalized scores with S17's basin or institution outcomes. The task domains, action spaces, scoring and cost accounting differ. S17's existing M0–M4 intervention set remains the mechanism plan; MASBench is a protocol/memory/routing design comparator, not an additional E0 arm.

### MAC-Bench — collaboration requires interdependent branches, not just a difficult long task

Chen et al., “MAC-Bench: Benchmarking Multi-Agent Collaboration via Interconnected Tasks,” arXiv (1 November 2026). https://arxiv.org/abs/2611.01728  
Paper and implementation links are exposed from the paper page.

MAC-Bench composes executable workflows from local task patterns and global task structures, preserving dependency edges, interface constraints and shared-resource couplings. It evaluates six categories spanning business operations and software engineering, with 48 test tasks and private outcome verifiers for both partial progress and complete resolution. In its reported evaluated configurations, multi-agent designs show mixed effects in verified progress, and no configuration resolves more than 6.25% of the 48 tasks. The study argues that a long task is not necessarily a collaboration task: genuine collaboration requires substantial interdependent branches or shared-resource contention.

S17 should use this distinction to improve scenario construction:
- model each institution's work as an explicit branch with owned inputs, outputs, mandate and shared-resource read/write boundary;
- include dependency edges such as source observation → verification → negotiation → local ratification → implementation readiness → remedy/review;
- model shared-resource coupling (water/storage/conveyance/monitoring budget) separately from information-flow edges;
- verify partial progress and terminal obligations independently; a successful subtask cannot conceal an unresolved dependency;
- stress-test branch failure, stale handoffs, resource contention, partner exit and recomposition.

This is a benchmark-construction and verification methodology, not a water-allocation or legal-governance baseline. S17 should not reproduce MAC-Bench's business/software tasks or import its task scores. It can borrow the dependency-graph discipline for future richer E1/E2 scenarios once owner-native water, authority and evidence receipts are available.

## 8. What is and is not a fair SOTA claim
A meaningful contribution would be a reproducible benchmark that composes, in one matched experiment:

1. physical basin state and service constraints;
2. multi-party allocation/bargaining mechanisms;
3. strategic evidence production and source-dependency limits;
4. legally and locally scoped authority;
5. participation, dissent, appeal, remedy and exit;
6. repeated adaptation and long-run institutional feedback.

This is a research hypothesis about a useful integration gap, not proof that no other system or paper does it. Before a novelty claim, conduct a systematic literature and product review with search strings, inclusion/exclusion criteria and a dated evidence table.

Do not claim that IPB-S17 is better than commercial hydrological platforms. Its proposed comparison is with assumption-compatible allocation and governance mechanisms on the dimensions above. Commercial physical tools remain specialist baselines for the physical layer.

## 9. Primary references

- Yuan et al. (2026), DOI 10.1016/j.ejrh.2025.102989.
- Kryston et al. (2022), DOI 10.1016/j.jhydrol.2022.128004.
- Tewolde et al. (2026), CoopEval, https://proceedings.mlr.press/v306/tewolde26a.html.
- Chu et al. (2026), MASBench, https://arxiv.org/abs/2610.04672 and https://github.com/BUPT-GAMMA/MASBench.
- Chen et al. (2026), MAC-Bench, https://arxiv.org/abs/2611.01728.
- Kim et al. (2026), Nature Machine Intelligence, https://www.nature.com/articles/s42256-026-01268-y.
- Sun et al. (2026), AgendaFlow, https://aclanthology.org/2026.findings-emnlp.322/.
- Cui et al. (2026), Free-MAD, https://aclanthology.org/2026.findings-acl.1600/.
- Li et al. (2026), MASTraceBench, https://arxiv.org/abs/2609.34496.
- DeepMind Melting Pot, https://github.com/google-deepmind/meltingpot.
- “Transboundary water allocation in practice” (2026), DOI 10.2166/wp.2026.290.
- OECD Water Governance Indicator Framework: https://www.oecd.org/en/data/insights/data-explainers/2024/06/oecd-water-governance-indicator-framework.html
- SADC Revised Protocol on Shared Watercourses: https://sadc.int/document/revised-protocol-shared-watercourses-2000-english
- SADC Water programme: https://www.sadc.int/pillars/water-0
- ORASECOM WIS: https://wis.orasecom.org/wis-about/
