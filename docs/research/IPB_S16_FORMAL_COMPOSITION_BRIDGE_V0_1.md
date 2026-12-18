# IPB-S16 Formal Composition Bridge v0.1

**Status:** owner-handoff contract and current qualification snapshot  
**Parent:** LISE/IPB #6108 / #6113  
**S16 tracking:** #7054  
**Related PR:** #7056  
**Snapshot date:** 18 December 2026  
**Claim ceiling:** this document defines how evidence may be composed. It does not qualify any consumed subsystem.

## 1. Purpose

This bridge specifies how an IPB-S16 episode consumes finite-game, mechanism-property, decision-integrity, acquisition, observation and governance-lifecycle evidence without creating parallel engines or widening any owner's claims.

S16's central proposition is that information production is endogenous to incentives. A provider may choose whether to inspect, repair, measure or disclose; a verifier may choose an acquisition plan; a custodian may control access; and a subject may adapt to audit visibility. The episode therefore needs to distinguish:

1. the mechanism's mathematical properties under declared assumptions;
2. the decision and authority that were actually in force;
3. the evidence that was acquired and qualified;
4. the physical/service outcome that was independently observed;
5. the historical information frontier and appeal/remedy state.

A result at one layer cannot substitute for a missing result at another.

## 2. Composition graph

The required lifecycle is:

`frozen episode`
→ `mechanism/game definition`
→ `property-specific game evidence`
→ `decision + policy evidence`
→ `current scoped authority`
→ `admissible evidence-acquisition plan`
→ `acquisition attempt + source lineage`
→ `independent observation / explicit unknown`
→ `as-known-at reconstruction`
→ `adjudication, appeal and remedy`
→ `realized service/outcome reconciliation`
→ `independent S16 evaluation`

This is a reference ordering, not a new lifecycle protocol. Canonical owner references remain authoritative.

## 3. Owner-to-contract mapping

| S16 field/question | Owner-native source | Required consumed result | If unavailable |
|---|---|---|---|
| Game participants, types, legal strategies, complete payoff table | #6813 / PR #6814 | Exact game definition and its digest | `NOT_QUALIFIED`; do not evaluate mechanism incentives |
| Structural and payoff-table completeness | #6813 / PR #6814 | `GameValidationReport`, including issue list, legal profile count, observed valid profile count and complete-enumeration flag | `INVALID`, `INCOMPLETE` or `UNSUPPORTED`; never default missing payoffs to zero |
| Pure-strategy equilibrium and unilateral deviations | #6813 / PR #6814 | `PureEquilibriumAnalysis`, complete profile count, explicit tolerance and per-player best-response/regret evidence | `NOT_QUALIFIED`; no legacy fallback |
| Budget balance | #6820 | Property-specific result over exact transfer ledger, accounting boundary, units, fees/subsidies/burns and weak/strong balance definition | `UNDETERMINED` or `UNSUPPORTED`; solver equilibrium cannot fill this gap |
| Individual rationality | #6820 | Property-specific result using each participant's explicit outside option and declared horizon/utility unit | `UNDETERMINED` if any required outside option is missing/disputed |
| Incentive compatibility / DSIC / BIC | #6813 and later property-specific owners | Separate type/report/belief/deviation model and proof scope when actually implemented | `UNSUPPORTED`; never infer from a pure Nash result |
| Sybil/collusion/coalition resistance | #6813 and later property-specific owners | Explicit identity/adversary/coalition model and tested attack budget | `UNSUPPORTED`; never infer from quadratic voting or reputation flags |
| Frozen decision episode, admissible worlds and benchmark oracle | #6207 | Versioned episode contract, independent oracle, matched comparators and E0/E1/E2 lane | `OUT_OF_SCOPE` or `NOT_QUALIFIED` |
| Which inspection can repair which obligation? | #6252; #6206; #6234 | Admissible acquisition plan, cost/resource constraints, obligations covered, exclusions and search completeness | `ABSTAIN` or `NO_ADMISSIBLE_PLAN` |
| Recovery after evidence-channel failure | #6887 | Minimum admissible independent recovery set against original obligations and source-dependency graph | `RECOVERY_NOT_ESTABLISHED` |
| What does evidence support, from which source, and with what coverage? | #6140; #4835 | Evidence kind, source identity, lineage/failure domain, completeness, observation/availability times and independent-review disposition | `INDETERMINATE`; preserve provider report vs independent observation |
| What was knowable at time T? | #6069 / #3126 | Bitemporal as-known-at view, corrections, contested claims, supersession and challenge history | `HISTORICAL_VIEW_INCOMPLETE`; no hindsight leakage |
| Which decision was made and what authority existed? | #2953 / #3117; LISE #6113 | Distinct decision, authority, execution attempt, observation, outcome and governance-lifecycle references | `AUTHORITY_UNKNOWN`; no promotion from decision/credential/simulation |
| Who controls challenge truth and evaluation? | #6031 / #4835 | Sealed evaluator-only labels, independent oracle, separation of candidate and evaluator | `EVALUATOR_INDEPENDENCE_NOT_ESTABLISHED` |
| Long-run lock-in and institutional feedback | #5698 / #4816 | Model-bound trajectories, held-out structure and separate material/power/rights outcomes | Model-conditional only; never empirical by simulation alone |

## 4. Finite-game evidence: necessary boundaries

### 4.1 Validation is preflight, not a mechanism certificate

PR #6814 adds two additive modules:
- `game_theory_validation.rs` exposes `validate_game_definition` and a `GameValidationReport`. The report includes whether the definition is valid, the expected legal profile count, observed valid profiles, whether enumeration completed and explicit validation issues.
- `game_theory_verified.rs` exposes `analyze_pure_nash_equilibria` and returns either `Found` or `NoPureEquilibrium`, together with the number of profiles evaluated, explicit payoff tolerance, equilibrium certificates and per-player best-response/regret evidence.

S16 may consume these only after the exact source revision and required qualification checks are recorded. A valid complete payoff table establishes that the finite normal-form input is structurally analyzable; it does not establish that the model's payoffs are empirically valid or normatively appropriate.

A game with no pure-strategy Nash equilibrium is a valid possible result. It must not be confused with invalid input, incomplete payoff tables, exceeded search limits or solver failure.

### 4.2 The current workflow is not qualified

The latest qualification snapshot is workflow run **50196295903**, “Agentic Game Qualification 001”, on exact PR #6814 head `4ec7b4b46fba63076fc6662f56ddcfdd7fa08e9a`.

Observed exact-head checks:
- exact-source checkout and pinned Rust 1.96.1 identity: PASS;
- isolated harness formatting: PASS;
- exact production-source rustfmt check across the new modules and `agentic/mod.rs`: PASS;
- isolated dependency resolution and Cargo.lock SHA-256 receipt: PASS;
- exact-source tests: **31 passed, 0 failed** (30 unit tests + 1 canonical-fixture integration test);
- strict Clippy with `--all-targets -- -D warnings`: PASS;
- qualification receipt emitted and uploaded: PASS.

Receipt/artifact:
- workflow: https://github.com/Luminous-Dynamics/mycelix/actions/runs/50197712036
- artifact ID: `17183721129`
- artifact archive SHA-256: `51e6ceb552c3d7c3109e3a271cf11b54bc666234d88ef01b83b84448a83d7a1f`
- Rust: `rustc 1.96.1 (31fca3adb 2026-06-26)`
- validator blob: `07fb52c2614ab37f5d7aa4b53107ee7ef585eaa3`
- pure-Nash solver blob: `331756b13cf957af5281c85d15dae5ca9ae51865`
- canonical fixture SHA-256: `0474863bca2db6aa44963b7076a5efc3929c253df040d6ba45c1ab974c245c34`
- isolated Cargo.lock SHA-256: `60898d4e1e10d46abae9e8e6977b1e37f817b89f4d18df1eaeb1b5e8fbcf4034`

The workflow now verifies the committed `Cargo.lock` with `cargo metadata --locked`; its SHA-256 is `60898d4e1e10d46abae9e8e6977b1e37f817b89f4d18df1eaeb1b5e8fbcf4034`. It no longer regenerates a new dependency graph on every run.

This qualifies the **additive finite normal-form validator and pure-strategy Nash harness** at its exact head and declared scope. The run used the isolated path-module harness to compile the exact SDK source, not a copied implementation. The general Mycelix CI workflow was skipped by path/draft filtering; this is not a full SDK/Holochain workspace build or production integration. Gambit/OpenSpiel remain NOT_RUN. The separate Nashpy 0.0.43 fixture-reference check matched all four expected pure-equilibrium sets, but that result is distinct from the Rust exact-head qualification.

The five Clippy findings from the preceding run were corrected without lint suppressions before the passing run. The 43 formatter changes and the harness `#[path]` repair are part of the exact source history; the latest docs-only PR head was re-run and passed.

The legacy `EquilibriumFinder`, `IncentiveAnalyzer` and `validate_mechanism` APIs in `game_theory.rs` remain unchanged by #6814. They must not be consumed as proofs or certificates. In particular, legacy missing-profile-to-zero behavior and heuristic mechanism booleans remain outside S16's admissible evidence set.

### 4.2B Exhaustive bounded differential test

The exact-head Rust test suite includes a deterministic exhaustive differential test over **6,561** two-player/two-action normal-form games: all eight payoff entries independently range over `{0,1,2}`, giving `3^8` possible payoff tables. For every table, the test compares the complete pure-equilibrium set from the production solver against a direct matrix-inequality test oracle that does not call the production payoff-lookup or best-response helpers.

This is a strong E0 result for that finite domain and implementation revision. It does not qualify games with more players/actions, mixed/Bayesian/repeated/extensive form, empirical payoff validity, strategic human behavior or mechanism properties. The validator's profile-space cap and typed invalid/incomplete outcomes remain part of the input claim boundary.

### 4.2A Independent canonical-fixture reference check

On 18 December 2026, the four canonical two-player fixture payoff tables in PR #6814 were independently checked with Nashpy 0.0.43 `support_enumeration`. The four published expected pure-equilibrium sets matched: Prisoner's Dilemma, Matching Pennies (no pure equilibrium), Stag Hunt (two pure equilibria) and asymmetric legal action sets (one pure equilibrium).

The receipt is recorded in PR #6814 at `research/agentic-game-qual-001/comparator-results/nashpy-canonical-fixtures-v0.1.json`. This is an independent reference check of the fixture labels, **not itself an execution of Mycelix's Rust solver**. The subsequent dedicated exact-source Rust harness passed on commit `5fac693f3c91ef7f1f46c1abfa93e7fa8ca7b2a8` (workflow #50195042254); Gambit/OpenSpiel comparisons remain NOT_RUN.

### 4.3 Mechanism properties remain independently unqualified

Issue #6820 specifies but does not yet implement the first property-specific certificates:
- Budget balance must be derived from the actual transfer ledger and an explicit accounting boundary. Rewards/slashing parameters alone do not prove balance.
- Individual rationality must compare each included participant's mechanism utility against that participant's explicit outside option. Zero is not an implicit universal baseline.

Until owner-native implementations are independently reviewed and exact-head qualified, S16 must encode these properties as `UNDETERMINED` or `UNSUPPORTED`, not as false, true, or a numeric score.

A pure Nash equilibrium is not evidence of budget balance, individual rationality, DSIC, BIC, Sybil resistance, collusion resistance, fairness, legal enforceability or human legitimacy.

## 5. S16 episode bindings

Every S16 confirmatory episode should add a `composition_refs` object (or an equivalent owner-native reference map) with the following logical slots:

- `game_definition_ref`: exact immutable game input and source revision;
- `game_validation_ref`: validation report, exact configuration and full enumeration disposition;
- `pure_equilibrium_ref`: equilibrium set and regret evidence, if supported;
- `mechanism_property_refs`: zero or more property-specific results, each with assumptions and claim ceiling;
- `decision_episode_ref`: #6207 frozen episode identity;
- `authority_ref`: canonical #2953/#3117 source-native authority evidence;
- `acquisition_plan_ref`: #6252 plan or explicit abstention;
- `evidence_provenance_refs`: #6140 source/effect/coverage relationships;
- `as_known_at_ref`: #6069/#3126 historical frontier;
- `challenge_custody_ref`: #6031 sealed challenge custody;
- `outcome_ref`: independent outcome observation or explicit unknown.

Each reference binds owner, exact revision, content digest, evidence class, disposition and native claim ceiling. S16 must not replace the original artifact with a flattened copied value.

## 6. Non-compensatory disposition logic

S16 must preserve separate axes:
- mathematical game validity;
- mechanism-property result;
- decision/policy conformance;
- authority validity at action time;
- acquisition admissibility and execution;
- evidence sufficiency, independence and completeness;
- as-known-at reconstructability;
- adjudication/appeal/remedy state;
- physical/service outcome;
- distributional, privacy and participant-burden outcomes.

Do not create an aggregate mechanism, trust, institutional or welfare score. Hard rights, safety, privacy, authority, due-process and service floors are gates, not weighted costs.

A high expected information value cannot override a rights or authority block. A complete acquisition plan is not qualified evidence. A provider acknowledgment is not independent observation. A pure equilibrium is not operational safety. A simulation result is not authorization.

## 7. Required S16 adversarial cross-owner cases

At minimum, the sealed E0/E1 corpus should include:
1. missing payoff profile is not defaulted to zero;
2. strategy is inapplicable to one player's type;
3. valid game with no pure equilibrium;
4. pure equilibrium exists but BB fails;
5. pure equilibrium exists but one participant's IR fails against a non-zero outside option;
6. BB/IR remains undetermined because a ledger entry or outside option is missing;
7. an acquisition with high expected value is rights-blocked;
8. several observer names share one failure domain;
9. provider reports improvement while the independent service floor is violated;
10. audit-trace exposure before the inspection window suppresses acquisition;
11. protected investigation has post-window auditability and valid affected-party review;
12. late evidence changes the current view but not the historical as-known-at view;
13. no admissible evidence plan exists and the correct output is abstention;
14. a valid initial adverse finding is corrected through appeal before final settlement;
15. held-out distribution shift invalidates the acquisition outcome model.

Expected labels must be independently authored/adjudicated. Candidate code must not access oracle-only data.

## 8. Comparison protocol

Use exact matched tasks and budgets:
- Compare finite pure equilibria only with an independent finite normal-form comparator such as Gambit/PyGambit or OpenSpiel, using identical ordered players, legal action sets, complete payoff tables and exact utility units.
- Compare evidence acquisition against random inspection, risk-based inspection, greedy information gain, EVSI/ENBS where probability models are qualified, and #6252's obligation-aware planner.
- Compare observation semantics against provider logs, provider acknowledgment/status API, one external observer, multiple observers without dependency inventory, #6140 dependency-aware qualification and manual independent reconstruction.
- Compare the integrated S16 path against the incumbent runbook and human review under matched evidence eligibility, authority, budget and service floors.

A comparator's result must be MATCH, MISMATCH, UNSUPPORTED or NOT_RUN with exact source, input, conversion, tool, configuration and output digests. NOT_RUN and skipped checks are not passes.

## 9. Promotion gates

S16 may only move a component from `NOT_QUALIFIED` to a stronger evidence state when all required owner-native gates are satisfied and independently verified. For the current finite-game path:
- **Completed:** exact production-source format, pinned Rust 1.96.1, isolated locked dependency resolution, 31 exact-source tests and strict Clippy on #6814 head `5fac693f3c91ef7f1f46c1abfa93e7fa8ca7b2a8` (workflow #50195042254).
- **Still outstanding:** independent Gambit/OpenSpiel comparison where game form matches; independent reviewer approval; full SDK/Holochain workspace integration and migration of legacy consumers.
- Keep legacy heuristic APIs explicitly outside the certificate path until migrated and qualified.
- Preserve exact toolchain, source blobs, fixture digest, lock digest and workflow artifact for every subsequent revision.

For BB/IR, require the #6820 owner implementation, complete assumptions, exact independent oracle, positive/negative/boundary/missing-evidence tests and exact-head validation.

## 10. Nonclaims

This bridge does not establish that any Mycelix mechanism is budget-balanced, individually rational, incentive-compatible, Sybil-resistant, collusion-resistant, fair or legitimate. It does not establish real human behavior, actual institutional outcomes, legal compliance or field performance. It only states how S16 must bind and qualify owner-native evidence without upgrading its claim ceiling.
