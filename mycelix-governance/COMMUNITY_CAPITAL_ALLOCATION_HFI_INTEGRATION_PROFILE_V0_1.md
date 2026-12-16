# Community Capital Allocation — HFI Integration Profile v0.1

**Status:** Proposed integration contract; documentation-only.
**Source baseline:** Mycelix `main` at `85e00d2a225169e878032b14357f43b723dd4657` (2026-12-16).
**Related work:** [#5996](https://github.com/Luminous-Dynamics/mycelix/issues/5996), [#2545](https://github.com/Luminous-Dynamics/mycelix/issues/2545), [#3517](https://github.com/Luminous-Dynamics/mycelix/issues/3517), [#3546](https://github.com/Luminous-Dynamics/mycelix/issues/3546), [#3548](https://github.com/Luminous-Dynamics/mycelix/issues/3548), [#1190](https://github.com/Luminous-Dynamics/mycelix/issues/1190), [#309](https://github.com/Luminous-Dynamics/mycelix/issues/309) / [draft PR #312](https://github.com/Luminous-Dynamics/mycelix/pull/312), [#330](https://github.com/Luminous-Dynamics/mycelix/issues/330), [#331](https://github.com/Luminous-Dynamics/mycelix/issues/331), [#332](https://github.com/Luminous-Dynamics/mycelix/issues/332), [#1411](https://github.com/Luminous-Dynamics/mycelix/issues/1411), [#1268](https://github.com/Luminous-Dynamics/mycelix/issues/1268), [#1269](https://github.com/Luminous-Dynamics/mycelix/issues/1269), [#1467](https://github.com/Luminous-Dynamics/mycelix/issues/1467).

## 1. Purpose

This document maps the Human Flourishing Infrastructure (HFI) v0.7 participatory-budgeting research prototype onto Mycelix's existing Governance and Finance architecture.

The objective is **not** to add a second budgeting zome, treasury, identity system, voting authority, settlement ledger, or general-purpose governance engine.

The objective is to make allocation research and reproducible decision evidence usable by the existing Mycelix institutions without upgrading a benchmark result into authority.

Core separation:

```
community mandate
  != ballot dataset
  != allocation algorithm output
  != governance authorization
  != Finance acceptance / capacity reservation
  != payment settlement
  != delivered public benefit
```

Every transition needs its own authority and evidence. A digest, signed claim, vote tally, or allocation receipt is not a substitute for the next transition.

## 2. Source-grounded Mycelix architecture

The inspected `main` source already has the relevant domain boundaries:

| Concern | Existing owner | Integration rule |
|---|---|---|
| Budget cycles, projects, deliberation/voting phases and project milestones | `mycelix-governance/zomes/budgeting` | Keep the community mandate and project lifecycle here. |
| Proposal types, including `Funding`, and governance decision lifecycle | `mycelix-governance/zomes/proposals`, `voting`, `execution` | Do not create a second proposal or voting authority. |
| Monetary allocation, treasury control, capacity and settlement | `mycelix-finance` | Governance may request/authorize; Finance remains authoritative for money. |
| Identity, principal, credentials and authorization | Existing Identity / institutional authority primitives | Do not infer eligibility or authority from a dataset row, DID string, score or index link. |
| Evidence, challenges, appeals and verification | Existing Mycelix evidence / governance primitives | HFI receipts are references and claims, not truth or authority by themselves. |

### Exact source observations at the stated baseline

The following are source observations, not allegations about a live deployment:

1. `mycelix-governance/zomes/budgeting/integrity/src/lib.rs` at blob `cf1101785e5b34377c8fdc819757ac366547d276` currently has a `validate(_op)` callback that returns `ValidateCallbackResult::Valid` unconditionally with a TODO for budget and milestone checks.
2. `mycelix-governance/zomes/budgeting/coordinator/src/lib.rs` at blob `b47c1bde6b51a8ad57defa81ed5a1253b7280ef2` contains a `require_consciousness_tier` stub that returns `Ok(())`; it is not an effective identity or eligibility gate.
3. The current Governance budgeting model uses quadratic vote-credit records and effective weights. That is a distinct mechanism from approval-based Method of Equal Shares (MES); the two must not be silently conflated.
4. The current budgeting coordinator and Finance boundary require the hardening and settlement work already tracked in [#2545](https://github.com/Luminous-Dynamics/mycelix/issues/2545). In particular, a Governance disbursement record is not proof that Finance accepted or settled a payment.

The old branch `gov-budget-auth-001a-integrity-validation` is not proposed as a merge target: it is 236 commits behind the inspected `main` and uses the older Holochain action/FlatOp API. Its static-validation work should be reconciled through the current toolchain and semantic qualification sequence, not merged blindly.

## 3. HFI's role: benchmark and evidence adapter, not an authority domain

HFI v0.7 contains a local reference implementation of one narrow allocation profile:

- approval ballots;
- one global discretionary budget;
- equal virtual budget endowment per valid ballot;
- uncompleted approval-MES;
- exact rational arithmetic;
- deterministic tie handling with a separately committed/revealed seed input;
- pre-screened project eligibility references;
- privacy-minimized public receipts.

The implementation is advisory and research-only. It must not ration statutory benefits, emergency assistance, essential services, or individual eligibility for support. It must not execute payments or change Governance/Finance state.

The profile is named `hfi-mes-approval-uncompleted-v0.1`. It is **not** interchangeable with Mycelix's current quadratic voice-credit mechanism. It is also not automatically equivalent to every Pabulib `equalshares`, `equalshares/add1`, or comparison rule. Exact replay requires the same completion variant, tie-breaking, costs/units, eligibility rules and other constraints. Otherwise the output is a counterfactual comparison, not a reproduction of the recorded outcome.

### Pabulib data boundary

The Pabulib `.pb` format describes one instance using `META`, `PROJECTS`, and `VOTES` sections. The format supports approval, ordinal, cumulative and scoring ballots, and may contain voter metadata. HFI's current parser supports a restricted approval/single-global-budget profile and explicitly rejects unsupported ballot/constraint families rather than flattening them.

The upstream benchmark adapter must:

- preserve exact source bytes and SHA-256, source URL, retrieval date, source dataset identifier, parser version and normalized digest;
- preserve unknown/non-authoritative fields as source metadata, but reject unknown fields if they may alter authority, eligibility, budget or allocation semantics;
- exclude or separately review experimental/artificial instances;
- never place voter IDs, raw ballot patterns or sensitive demographic data in public result receipts;
- report offline, paper, assisted and online ballot coverage where source evidence exists;
- distinguish missing/unknown recorded winners from a zero-selection result;
- report unsupported and excluded cases, not silently omit them.

Official format reference: https://pabulib.org/format

## 4. Proposed evidence flow

The integration should be staged as follows.

### 4.1 Mandate and budget-cycle record — Governance

Governance remains the authority for:

- who may initiate a budget cycle;
- the source and amount of the discretionary mandate;
- the eligible community and participation channels;
- the proposal and deliberation period;
- the selected decision rule and its version;
- quorum, tie and appeal rules;
- any geographic, thematic or project-group envelopes.

Freeze the mandate before accepting ballots. The electorate/eligibility snapshot and ballot denominator must be explicit. Do not infer one-person-one-vote or equal civic standing merely from the number of rows in a Pabulib file.

### 4.2 Eligibility and feasibility screening — bounded human review

Screening criteria must be versioned and frozen before review. Conflicts, recusals, reviewer competence, reasons and appeals are recorded.

Screening may enforce a published minimum eligibility/safety rule only under the mandate that authorized it. It must not silently add evaluator preference to ballot weights or project ranking.

An eligibility decision is not proof that a project will succeed. An evaluator score is not a voting credential.

### 4.3 Allocation recommendation — HFI reference tool

A supported allocator consumes a frozen manifest and returns a reproducible recommendation with:

- exact algorithm/profile ID, version and digest;
- source dataset digest and parser profile;
- approved budget and exact currency/base unit/scale;
- valid-ballot denominator and its definition;
- proposal IDs bound to existing Governance project references;
- eligibility/constraint manifest digest;
- deterministic tie-break rule and commitment/reveal evidence;
- selected projects, amounts, unspent budget and explicit infeasibility/exclusion reasons;
- metric vector, warnings, unsupported cases and uncertainty;
- private replay result and a privacy-minimized public receipt.

No individual voter identifiers or ballot patterns appear in the public receipt.

The allocation output is a **recommendation/evidence artifact only**. It does not itself set `BudgetProject.allocated_amount`, advance a `BudgetCycle`, approve a proposal, create a Treasury allocation, reserve capacity, or authorize a payment.

### 4.4 Governance ratification — existing authority

The community's authorized process accepts, rejects, amends or re-runs the recommendation according to its declared rules.

Any amendment creates a new decision subject and must preserve the prior result and rationale. An administrator must not silently edit a result after the tie-break seed is revealed or after the decision is closed.

### 4.5 Finance acceptance and execution — Finance only

A ratified Governance decision may produce an exact Finance allocation intent. It must consume Finance's existing qualified types and authorities; it must not recreate monetary accounting in HFI.

The live path remains gated on the existing Finance work, including canonical `SapAmount` (#1268), Treasury V2 representation/migration (#1269), immutable control/approval evidence (#1411), and allocation-to-conserved-capacity binding (#1467), plus the applicable public-fund authorization/execution dependencies.

```
Governance decision reference
  + exact project / recipient / amount / purpose
  + qualified Treasury control and approval evidence
  + exact capacity reservation
  -> Finance acceptance
  -> Finance settlement evidence
```

A Governance `Disbursement` record, HFI allocation receipt, successful inter-zome call, or project milestone flag must not be presented as proof of settlement.

### 4.6 Delivery, covenants and benefit — post-award

After Finance acceptance, existing project milestones and future Community Benefit Covenant evidence can track delivery and remedies. Report these separately:

- allocated;
- accepted by Finance;
- reserved;
- paid/settled;
- delivered;
- independently verified;
- outcome observed;
- causal contribution assessed;
- sustained over time.

No stage is implied by the previous one.

Community ownership and distributional accounting should separately report legal title, beneficial ownership, voting/control, surplus, liabilities, maintenance obligations and exit rights. Local procurement spend is not identical to local value retained.

## 5. Civic-rights and power constraints

Do not invent a second constitutional voting model in HFI. Compose the existing Mycelix constitutional work:

- [#1190 — equal-civic constituent ratification plane](https://github.com/Luminous-Dynamics/mycelix/issues/1190) defines equal baseline political weight for its reserved constituent decision classes, while keeping eligibility, voice and decision authority distinct.
- [#309 / draft PR #312](https://github.com/Luminous-Dynamics/mycelix/pull/312) separates baseline civic standing from consciousness-, reputation- and stake-derived influence. The core invariant is that a model assessment of a person is not authority over that person.
- [#330 — authorized voice-credit issuance and monotonic spend](https://github.com/Luminous-Dynamics/mycelix/issues/330), [#331 — delegated civic-mass conservation](https://github.com/Luminous-Dynamics/mycelix/issues/331), and [#332 — delegated ballot lineage and uniqueness](https://github.com/Luminous-Dynamics/mycelix/issues/332) contain important unresolved safeguards for weighted/delegated paths.
- [#1185](https://github.com/Luminous-Dynamics/mycelix/issues/1185) is the constitutional authority programme umbrella; [#1191](https://github.com/Luminous-Dynamics/mycelix/issues/1191) covers runtime branch-capability enforcement.

The applicable profile must be chosen by the legitimate mandate and constitutional/jurisdictional scope. A budget cycle must not be assumed to be a reserved constituent decision, but neither may an implementation silently route a public/constituent decision through a weighted path.

For a constituent/equal-civic profile:

- eligibility evidence establishes whether a person may participate; evidence quality, reputation or confidence does not multiply that person's baseline civic weight;
- base civic standing is equal within the applicable constituency;
- duplicate-vote/Sybil resistance is a separate proof problem, not a reason to introduce wealth or model-derived weighting;
- automated agents do not count as human constituents or satisfy human quorum;
- if a constitution requires multiple constituencies or a double-majority, each tally and denominator remains separately visible.

For a quadratic or otherwise weighted allocation profile, it must be explicitly selected and justified in the mandate. It remains a different mechanism from equal-civic ratification and MES. Where existing voice-credit or delegation primitives are used, qualify the relevant authority and conservation requirements in #330–#332; do not infer that a budget's `voice_credits_per_voter` field is automatically covered by a separate governance credit system.

The HFI comparative benchmark should include counterfactual invariance tests: holding eligibility and the declared policy constant, changing wealth, stake, Phi, reputation, contribution or AI-assigned merit alone must not alter baseline equal-civic weight. For quadratic/delegated profiles, separately test authorized issuance, period uniqueness, monotonic spend, ballot uniqueness and scope-aware delegation conservation.

Minimum protections:

- accessible offline, paper and assisted participation where feasible;
- clear notice, deliberation, language access and correction windows;
- secret ballot where required; no public ballot-pattern exports;
- contestability, appeal and independent recount;
- no AI-generated eligibility, fraud or trust verdict;
- no universal fairness, charity, community or human-worth score;
- no algorithmic allocation for essential or statutory service eligibility.

## 6. Benchmark and SOTA comparison contract

The benchmark work belongs under [#5996](https://github.com/Luminous-Dynamics/mycelix/issues/5996), not in a new production zome.

For each compatible instance, compare only rules whose semantics actually match:

1. documented recorded outcome and documented historical rule, if known;
2. a pinned Pabutools implementation/profile, where license and semantics permit;
3. greedy/utilitarian baselines where applicable;
4. MES and explicitly named completion variants where applicable;
5. a Mycelix candidate only when its input and objective contract match the instance.

Pabustats is a discovery/summary comparator, not ground truth. Reproduce selected reference outputs from pinned source bytes and an independent method implementation. Pabutools is GPL-3.0-or-later; keep it outside the product dependency graph unless a deliberate licensing review approves another arrangement.

Report a metric vector, not a universal winner:

- budget feasibility, spend, unspent and infeasibility;
- voter representation/coverage with precise denominators;
- approval satisfaction only for compatible ballot types;
- project and cost distributions;
- group/geographic representation only when source data supports it;
- worst-group outcomes with privacy thresholds;
- sensitivity to tie-breaking, costs, eligibility and missing data;
- strategic perturbation, clone, agenda-order and cost-shock robustness;
- runtime, memory, optimality bounds and timeout/failure state;
- offline/assisted participation parity;
- recipient/donor/verifier time and total cost including unpaid labour;
- downstream delivery and participant-defined outcomes, measured separately from ballot outcomes.

A ballot record does not establish project quality, public benefit, causal impact, or democratic legitimacy.

### Proposed initial acceptance gates for the benchmark

- At least 25 independently checked golden/negative fixtures spanning every supported ballot/constraint family.
- 100% exact agreement with the pinned reference on fixtures for which semantics and tie-breaking match.
- 100% budget arithmetic reconciliation; zero unexplained allocation deltas.
- 100% of unsupported or ambiguous profiles explicitly rejected or classified.
- Zero voter identifiers/ballot patterns in public exports.
- Every report binds source bytes, parser version, algorithm manifest, environment, limits and failures.
- No aggregate fairness score.
- No production policy or live Finance behavior changes in the benchmark tranche.

These are proposed qualification gates, not claimed achievements. HFI v0.7 currently has two checked-in reference `.pb` fixtures; it has not yet run the public Pabulib corpus, the official checker, or a pinned Pabutools differential suite.

## 7. Required sequencing

1. **Constitutional civic-rights profile:** reconcile with #1185/#1190 and the baseline-standing work #309/PR #312. The budget process must declare whether it is a reserved constituent decision, a member economic decision, or another mandate class before choosing its voting profile.
2. **Complete and review the existing Governance integrity/toolchain sequence:** #2545, #2579/#3548 and the Holochain 0.7 migration path (#3546 and related work). Do not merge the old 0.6-era feature branch by fast-forward or force.
3. **Qualify weighted/delegated paths where applicable:** #330–#332 must establish voice-credit authorization/conservation and ballot/delegation lineage before HFI composes with those mechanisms.
4. **Advance the external PB benchmark:** #5996 owns immutable Pabulib intake, supported ballot profiles, reference comparisons and reproducible reports.
5. **Qualify lifecycle/authorization separately:** #3517 owns exact predecessor-bound transitions; subsequent role/policy authorization and milestone verification remain separate gates.
6. **Compose with Finance only after prerequisites:** #1268, #1269, #1411 and #1467 plus their qualification dependencies.
7. **Run a shadow pilot** with a consenting community partner and independent evaluators before any live funding influence.

## 8. Standards and interoperability

- Pabulib's `.pb` format is the source format for the benchmark adapter, not an authority format.
- Use W3C Verifiable Credentials Data Model 2.0 (Recommendation, 15 May 2025) for appropriate issuer/holder/verifier exchanges. Track VC Data Model 2.1 as a Working Draft dated 13 December 2026; do not treat the draft as final.
- Integrate with existing deliberation/participation systems such as Decidim, CONSUL or Loomio through adapters; do not recreate their front ends as a prerequisite.
- Credential signature validity establishes tamper-evidence and issuer attribution under a verification method; it does not establish factual truth or legal authority by itself.

## 9. Claim ceiling

A completed benchmark run may establish only:

> For this exact source manifest, supported ballot profile, candidate/reference implementations, constraints, tie-breaking rules and environment, the reported allocation results and metric vector are reproducible.

It does not establish fair representation in the real community, legitimacy of the mandate, truth of eligibility claims, project feasibility, public welfare, causal impact, Finance acceptance, legal authority, or payment settlement.

**This profile is a composition contract. It adds no zome, entry type, production allocation algorithm, voting rule, identity primitive, treasury, payment route or live funding behavior.**
