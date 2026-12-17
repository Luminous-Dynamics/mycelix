# FSRE dependency-aware service substitutability profile v0.1

**Status:** research composition protocol. Synthetic conformance only; not an operational scheduler, simulator, authority service, service-obligation implementation, certification or field-validated resilience method.

**Tracking:** [Mycelix issue #6938](https://github.com/Luminous-Dynamics/mycelix/issues/6938). This work starts from current `main`, not the large and diverged [FSRE draft PR #6104](https://github.com/Luminous-Dynamics/mycelix/pull/6104).

## Research question

When a provider, institution, route, platform or critical resource fails, can a declared alternative maintain a named service for a named cohort over a required interval, under the same failure scenario, with enough uncommitted capacity, reachable access, valid authority and (when responsibility transfers) acceptance by the intended recipient?

A nominal alternative is not necessarily a credible substitute. Two named providers may share an upstream manufacturer, power feeder, payment processor, transport corridor, cloud/identity provider, specialist workforce pool or controlling institution. Conversely, a shared dependency in an unrelated domain does not necessarily invalidate a scenario-specific alternative. Dependency domains must remain typed and scoped.

The civic/economic relevance is meaningful exit: alternatives must be reachable, usable, available at the required time and able to accept outstanding obligations. This work does not identify, rank or profile families or individuals.

## Canonical owners — compose, do not duplicate

| Concern | Existing owner | Input consumed here |
|---|---|---|
| Declared dependency lineage / temporal closure | Mycelix #5923, draft PR #5929; ORSE-18 #6917 | Owner-qualified, typed, time-scoped dependency disposition |
| Undeclared common-cause discovery | EMSR-CAUSAL-001 #5981 | Intervention-scoped finding, where controlled interventions exist |
| Seven-predicate recovery-option qualification | FSRE recovery-option qualifier in draft PR #6104 | Existing owner-qualified option disposition |
| Reachable option-space | CIV-RES-001D #3831 and corpus #3832; parent #2006 | Evidence of reachability for declared service/cohort/time |
| Obligation owner, transfer, dispute, residuals | CivOS #6929 and support/lifecycle owners #2030/#2049/#2151 | Current owner, recipient, accepted handoff and residual components |
| Service trajectories / resource-constrained recovery | FSRE time-expanded recovery profile | Time-indexed demand/floors, resources and missingness |
| Physical/operational simulation and optimization | Symtropy, including BANK-RES-SIM-001 #2330 | Scenario/allocation receipts; no new simulator or scheduler |
| Spatial access | Sol-Atlas | Owner-qualified reachability, not proximity alone |
| Causal discovery / information gathering | Symthaea | Hypotheses and falsification proposals; no authority |
| Outcome evaluation | Praxis/NRES | Observed or simulated trajectories with explicit claim status |
| Multi-scale institutional/economic context | CIV-ECON-006 #4816 and existing Economics/Craft | Upstream context; no second economy model |

This profile creates no second dependency graph, evidence ledger, source registry, temporal ledger, option-space schema, authority resolver, service-obligation state machine, simulator, scheduler or universal resilience scalar.

The currently open FSRE draft PR #6104 is 522 commits ahead and 88 behind main (at review time). Reconcile it before runtime integration; do not stack this work on that branch.

## Scoped dispositions

The composition checker returns exactly one of:

- `QUALIFIED_STANDBY_OPTION_WITHIN_DECLARED_SCOPE`: supplied owner-qualified predicates hold; no obligation transfer is asserted.
- `QUALIFIED_ACCEPTED_HANDOFF_OPTION_WITHIN_DECLARED_SCOPE`: the intended recipient accepted a scoped handoff and residual obligation components remain attached. This does not establish delivery or need resolution.
- `UNKNOWN`: dependency, time, capacity, access, authority, allocation or source evidence is incomplete, stale, conflicted or unavailable.
- `UNAVAILABLE_FOR_SCENARIO`: a known condition prevents this option serving under the declared scenario.
- `INVALID_INPUT`: malformed, contradictory or wrong-scope evidence.

Never emit `INDEPENDENT`, `RESILIENT`, `SERVICE_FULFILLED`, `NEED_RESOLVED`, `SAFE` or a composite trust/resilience score.

### Dependency semantics

- `SHARED_DEPENDENCY`: a declared common dependency exists in the queried typed failure domain and relevant interval.
- `UNKNOWN_DEPENDENCY`: lineage is missing, stale, conflicting, outside the evidence frontier or inventory-incomplete. It cannot pass.
- `NO_DECLARED_COMMON_DOMAIN`: no common dependency is declared in the complete, current, scoped inventory for this query. This is not proof of physical/statistical independence and does not exclude hidden causes.

A clock-domain answer cannot satisfy a power-domain query. The hidden-cause question remains with #5981 and requires interventions capable of distinguishing shared causes from coincidence and shared measurement artifacts.

## Non-compensatory composition

For an option, service, cohort, scenario and interval, qualification is a conjunction:

`recovery-qualified AND dependency-query-admissible AND capacity-sufficient AND access-reachable AND authority-current AND resource-allocation-feasible`

No weighted average is permitted. Excess capacity cannot compensate for a shared failure dependency; low cost cannot compensate for expired authority; a pending handoff cannot release the current owner.

All consumed records bind the same service, cohort, scenario, interval, time basis and applicable failure-domain type/ID. The interval is half-open `[start,end)`; each receipt must cover the whole interval. As-of replay excludes future evidence.

Capacity is owner-qualified confirmed capacity minus valid reservations, in matching units. Negative amounts, over-reservation, boolean-as-integer values and unit mismatch are invalid. A future order is not received inventory; a budget is not installed capacity; installed equipment is not operating capability. Shared resource pools cannot be counted twice; the allocation owner must provide a feasible scoped receipt.

Presence is not reachability, reachability is not usability, and usability is not acceptance. Spatial proximity does not establish a safe route or access for a cohort.

Authority must be current, purpose-bound and valid throughout the interval. A transfer request or pending message does not release the current owner. Only acceptance by the intended recipient changes the handoff disposition; residual components must be preserved. The accepted-handoff event is reported separately from service-substitutability disposition: a valid accepted transfer may coexist with UNKNOWN or UNAVAILABLE service evidence, and it must not make the option credible. Invalid/out-of-scope composition data cannot project an owner transition. Accepted transfer does not prove delivery. Provider completion assertions do not establish independently verified service or resolution of the underlying need.

## Public synthetic corpus and falsification

The v0.1 development corpus has 20 cases covering:
1. complete scoped standby;
2. shared dependency;
3. unknown dependency;
4. incomplete inventory;
5. insufficient capacity;
6. capacity expiry;
7. inaccessible route;
8. revoked authority;
9. pending handoff;
10. rejected handoff;
11. accepted handoff with residuals;
12. wrong recipient;
13. lost residual obligation;
14. double allocation;
15. cohort mismatch;
16. time-basis mismatch;
17. dependency-domain mismatch;
18. capacity-unit mismatch;
19. authority expiry during interval;
20. unknown allocation.

This public set is not blind. A future sealed set must include hidden transitive causes, overlapping dependency hyperedges, partial inventories, shared transport/energy/supplier/identity failures, shared workforce pools, late replenishment, multi-cohort shortage, stale authority, partial handoff and service-quality relapse.

The prototype includes a Python composition checker and a separately authored Go standard-library verifier. They derive dispositions/reasons independently and are compared for semantic report equality. They share the same written contract and public fixtures under the same repository ownership: this is implementation diversity, not independent organizational review or independent specification.

## Baselines and benchmarks

Compare under identical evidence, scenario, resource and human-review budgets:

- count-only alternative enumeration;
- capacity-only feasibility;
- existing FSRE seven-predicate qualification;
- dependency-hypergraph-only closure;
- time-expanded RCPSP recovery planning;
- robust/distributionally robust portfolio optimization;
- domain-specific simulators/operator runbooks;
- an expert/operator panel;
- the composed FSRE/Mycelix profile.

Report separately: false qualified-option rate (this precondition profile does not yet qualify service substitutes); false pass with unknown/incomplete lineage; capacity double-count; authority/time/scope mismatch; premature owner release; residual-obligation loss; per-cohort deficit area; time to accepted handoff and stable service; UNKNOWN/abstention rate; coverage; latency; reviewer effort and total cost. No scalar may hide a hard-gate failure.

Proposed software gates: zero false qualified-option passes on frozen hard negatives; zero UNKNOWN-to-pass promotions; zero transfer before intended-recipient acceptance; zero residual loss; zero future/stale evidence admission; exact agreement with a separate implementation over the public corpus. For zero observed false passes, publish sample size and exact-binomial upper confidence bound. As a future sealed-set planning target, 0/1,000 independently adjudicated hard negatives gives an approximate one-sided 95% upper bound of 0.3% (rule-of-three approximation), while 0/3,000 approaches 0.1%. These are targets, not achieved results or guarantees outside the sampled threat distribution. The current 20-case public corpus is a development fixture, not a statistical safety study.

### Industry position

A 2026 comparative review catalogued 24 energy, water and transport infrastructure interdependency tools, seven with explicit cross-sector interdependency modelling; it found no single tool dominates every dimension and noted limited comparable runtime/hardware benchmarking. FSRE should therefore be a portable qualification layer over incumbent tools, not another universal simulator. [Shamsi et al. (7 Nov 2026)](https://doi.org/10.1007/s10669-026-10162-2).

A December 2026 critical-transport resilience study defines Flow Realization Ratio (FRR) and Minimum Mean Flow Time (MMFT) for realized demand and critical-flow preservation under multilayer disruption scenarios. It evaluates 5,000 Monte Carlo disruption states and reports close agreement between a shortest-path approximation and multicommodity linear-programming results, while retaining the higher-fidelity solver for consequential or closely ranked decisions. This is a domain-specific simulator/optimizer baseline. FSRE should consume domain outcome receipts rather than reproduce the transport flow engine; our contribution is the cross-owner qualification and claim-bounded composition layer. [Nesterov (Dec 2026)](https://doi.org/10.1016/j.ijcip.2026.100920).

Water restoration has task-specific baselines: the 2025 REWET paper compares 15 restoration plans, and a 2024 NHESS paper frames recovery as resource-constrained project scheduling. These are appropriate schedule/resource comparators, not authorities for evidence or handoff. [Naeimi & Davidson (2025)](https://doi.org/10.1061/JWRMD5.WRENG-6452); [NHESS (2024)](https://nhess.copernicus.org/articles/24/2285/2024/).

OECD's 2026 procurement framework says no single metric captures competition; market concentration, entry/exit, qualified bids, barriers, supplier capacity and procurement design must be examined together. OCP's December 2026 registry/Cardinal work already maps fields to 71 indicators across 100+ datasets. We should not reproduce its usability checker; this profile addresses whether available alternatives can jointly preserve a scoped service under a declared failure. [OECD (26 Oct 2026)](https://www.oecd.org/en/publications/competition-in-public-procurement_fcc81703-en.html); [OCP (10 Dec 2026)](https://www.open-contracting.org/2026/12/10/we-track-over-100-open-contracting-datasets-heres-how-to-tell-what-you-can-do-with-them/).

A 2026 South African community-health study describes fragmented cross-sector referrals and limited ability to track referral outcomes or escalate unresolved issues. This is contextual motivation, not evidence that this software solves those problems. [BMC Health Services Research (2026)](https://doi.org/10.1186/s12913-026-16401-1).

## Claim ceiling

The current corpus and local checkers establish only synthetic recovery-option precondition composition conformance. The service-trajectory floor is not yet bound, so no service-substitutability or service-continuity claim is qualified. They do not establish physical/statistical independence, hidden-cause absence, truth/authenticity of owner evidence, real capacity, legal authority, service delivery, need resolution, causal impact, operational readiness, security certification or SOTA superiority. `UNKNOWN` and `INCONCLUSIVE` are valid outcomes; unknown is never silently promoted.


## Exact local qualification update — 2026-12-16

Python reference: 24/24 tests passed. Go reference: 14/14 tests passed; `go vet` and `gofmt` passed. Strict Go decoding rejects unknown fields and trailing JSON values. Both implementations agree on all 20 public synthetic cases. These results are software conformance only, not external organizational independence, sealed-set performance, operational readiness or SOTA superiority.


## Required follow-on — service-floor trajectory binding

The existing `tools/fsre-service-trajectory` evaluator calculates known/unknown interval coverage, safe-degraded time, below-floor service, quality non-compliance, service deficit and stable recovery. Its own contract says it is not a physical simulator or source-authenticity verifier. The current composition profile does not consume this report. Therefore v0.1 only qualifies recovery-option preconditions and handoff evidence; it cannot establish service substitutability. The typed trajectory binding, scenario/cohort/floor digest, evidence-kind distinction (simulation vs forecast vs observed) and per-cohort floor gate are tracked in [issue #6941](https://github.com/Luminous-Dynamics/mycelix/issues/6941). Until that work is implemented and independently tested, option-precondition results must not be presented as proof of credible continuity.
