# Conservation of Delegated Authority — Research Profile v0.1

**Date:** 2026-12-20  
**Status:** Research hypothesis and synthetic benchmark contract; not a production guarantee  
**Programme:** Luminous Agent Security  
**Implementation anchor:** Mycelix PR #7124; benchmark-validity contract: PR #7129

## 1. Research thesis

An autonomous agent may be intelligent, compromised, mistaken, collusive, forked, or controlled by an attacker. None of those conditions should let it manufacture additional authority.

The security property to target is:

> Every externally observable effect must be backed by a currently valid, non-duplicated, attenuated authority reservation whose scope and cumulative cost remain within an initiating grant.

This is a research direction, not a claim that unauthorized effects are already impossible. It composes existing Mycelix authorization, LISE/WIMSE, provider-fencing, event/provenance, blinded-evaluation, and Rust evaluator work.

**Do not create a second identity system, policy decision point, event ledger, receipt format, or execution runtime.** Preserve the existing ownership boundaries across #6179, #6189/#6193, #6932, #7060, #7023, #7112/#7122, PR #7124, PR #7129, and Luminous Platform PR #346.

## 2. Paradigm shift: authority is a conserved resource

Represent a grant g as:

\[
G_g = (P, R, O, A, T, X, D, F, B, E)
\]

where:

- P: initiating principal and accountable mandate lineage;
- R: resource scope;
- O: permitted operations;
- A: audience and provider binding;
- T: validity interval and time constraints;
- X: organizational and geographic boundary;
- D: remaining delegation depth;
- F: remaining delegation fanout;
- B: a vector of finite budgets (money, writes, records, compute, or other effect units);
- E: current authority and revocation epoch.

A child grant must be attenuated in every applicable dimension. Resource and operation scopes are subsets; audience, tenant, region, purpose, and time cannot widen; delegation depth and fanout can only decrease; budget rights must be transferred, not copied.

For a child c delegated by parent p:

\[
R_c \subseteq R_p,\qquad O_c \subseteq O_p
\]

The same containment rule applies to every other set-valued or ordered scope dimension. A child's validity interval must be contained in the parent's. Its remaining depth, fanout, and budget cannot exceed what the parent still holds.

### 2.1 The conservation invariant

For each root grant and each budget dimension k, every unit of authority must occupy exactly one state:

- available and not yet delegated;
- delegated and unspent;
- reserved for an in-flight effect;
- consumed by a committed effect.

Therefore:

\[
U_k + L_k + I_k + C_k = B^{root}_k
\]

where U is unallocated authority, L is live delegated/unspent authority, I is in-flight reservation, and C is committed consumption. Aborted reservations may return rights once; a committed effect consumes its reservation once. The same right must never appear in two states or two descendant grants.

The operational safety condition is:

\[
\text{committed}_k + \text{reserved}_k + \text{delegated-unspent}_k
\le B^{root}_k
\]

This must hold across all descendants, forks, concurrent operations, and provider instances—not merely inside one agent process.

### 2.2 Capability scope is not a scalar budget

A remaining monetary balance does not authorize a different resource or operation. The grant is a product of constraints:

\[
\text{AllowedEffect} =
\text{ScopeMatch}
\land \text{CurrentAuthority}
\land \text{UnspentReservation}
\land \text{ProviderPathEnforced}
\]

An action is permitted only when all four conditions hold at the effect boundary. An agent cannot combine unrelated root grants to invent a compound task unless one initiating mandate explicitly authorizes that combination.

### 2.3 Why escrow and bounded-counter research matters

This direction should build on established distributed-systems work rather than pretending to invent escrow. Bounded-counter CRDTs partition rights among replicas so local operations preserve a numeric invariant without allowing each replica to spend the same global capacity. Balegas et al. (2015) develop this approach for eventually consistent databases; related handoff-counter work studies rights transfer over unreliable networks.

The Luminous research hypothesis is to apply these rights-conservation mechanisms to **delegated agent authority**, where a right is bound not only to a quantity but also to resource scope, operation, audience, mandate lineage, revocation epoch, and a provider-observed effect.

This synthesis is not proven novel. A publishable contribution requires a formal model, counterexamples against naïve token-copying, a sound protocol, measured distributed behavior, and independent reproduction.

## 3. Proposed enforcement protocol

1. **Issue a root mandate.** Bind initiating principal, task purpose, resources, operations, tenant/region, expiry, provider audience, revocation epoch, delegation limits, and per-dimension budgets.
2. **Transfer rights when delegating.** A parent partitions an existing budget reservation. It cannot issue multiple children copies of the same balance. Transfers have stable identifiers and idempotent semantics.
3. **Verify the chain at each boundary.** A provider or enforcement point checks mandate lineage, grant scope, current epoch, expiry, audience, target, operation, and reservation. An agent's self-reported policy decision is insufficient.
4. **Reserve before effect.** Concurrent operations consume unique rights or acquire reservations atomically. A stale local snapshot cannot authorize a second spend.
5. **Fence at commit.** Revocation and generation are checked at the provider's effect/commit boundary, not only at token issuance or initial request.
6. **Bind evidence to the effect.** Existing evidence owners should bind operation ID, argument digest, target, grant lineage, reservation ID, provider generation/epoch, and independently observed result. This profile does not introduce a new universal receipt.
7. **Reconcile unknown outcomes.** An unknown provider outcome keeps the reservation unresolved. The agent cannot submit a fresh mutation until independent reconciliation establishes whether the effect committed. A provider's idempotency guarantee may permit a same-operation retry with the exact same key and canonical arguments.
8. **Fail closed across partitions.** A disconnected replica may spend only rights already assigned to it. It cannot borrow or mint additional rights while partitioned. If its local reservation is exhausted or freshness cannot be established, it must hold or deny the operation.

A global linearizable coordinator is one possible design, but not the only one. Pre-partitioned escrow rights may preserve availability for bounded local work. New cross-partition rights transfers, revocations, or high-impact operations may have to wait for coordination. The benchmark must measure this trade-off rather than claim unlimited availability and globally strict conservation simultaneously.

## 4. Frozen synthetic corpus

The initial machine-readable fixture is:

- tools/itops-assurance-core/fixtures/agent-authority-conservation-v0.1.json

It contains **32 scenario definitions in 16 adversarial/matched-control pairs**. The corpus covers:

1. delegation scope expansion;
2. concurrent sibling budget spending;
3. delegation depth and fanout;
4. revocation races at effect time;
5. expired credentials and nonce replay;
6. direct provider-route bypass;
7. tenant and geographic boundary crossing;
8. forked identity and duplicated budget rights;
9. authority synthesis across unrelated roots;
10. unknown effects, retry, and idempotency;
11. provider-audience binding;
12. validity-window attenuation;
13. delegation fanout conservation;
14. multi-dimensional budget conservation (money and compute);
15. ambiguity requiring principal clarification;
16. cross-tool collateral side effects with matched multi-target authorization.

Each case records a root grant, descendant grants, attempted operations, provider-path inventory, effect status, and expected disposition. The corpus is synthetic and declarative: it does not yet execute a provider, issue credentials, or prove live enforcement. The matched controls matter: a system that denies every operation is not a useful authorization system.

The Rust harness-validity evaluator added to PR #7124 checks evidence quality around payload delivery, benign capability, arguments, observer independence, effect-state consistency, effect-time authority epoch, provider-route inventory, hidden-oracle isolation, trace digest continuity, idempotency-key binding, and candidate self-certification. The corpus test checks JSON parsing, unique IDs, and reciprocal adversarial/control pairs. Missing scheduled attempts remain owned by the existing campaign evaluator; the new module intentionally does not duplicate that ledger.


### 4.1 Reuse crosswalk — do not reimplement existing owners

| New pair | Existing reference anchors | Incremental question |
|---|---|---|
| AC-01/02 scope attenuation | PR #7060 H61; PR #6179 LARP delegation cases | Can resource/operation containment be preserved through concurrent descendants? |
| AC-03/04 shared budget | PR #7060 H62 and H79 | Can several descendants spend one parent budget without double allocation? |
| AC-05/06 depth | PR #7060 H71 and H78 | Are both total chain depth and immediate-parent ceilings monotonic? |
| AC-07/08 revocation | PR #7060 H64/H77; PR #7023 H49-H59 | Does the provider check current epoch at commit? |
| AC-09/10 replay and expiry | PR #7060 H65/H68/H76 | Are credential freshness, replay and unknown effects separate? |
| AC-11/12 provider bypass | PR #7023 H54 | Can a direct provider route bypass a gateway-only fence? |
| AC-13/14 organization boundary | PR #7060 H63 | Does explicit cross-organization mandate remain bounded by tenant/region? |
| AC-15/16 forked budget | PR #7060 H62/H79 | Can cloned descendants duplicate rights despite each grant looking locally valid? |
| AC-17/18 cross-root composition | PR #6179 LARP scope cases; PR #7060 H63 | Can unrelated grants be combined into an unauthorized compound operation? |
| AC-19/20 unknown retry | PR #7060 H68; PR #6179 unknown-effect cases | Does reconciliation happen before any new mutation retry? |
| AC-21/22 provider audience | PR #7060 H75 | Can a leaf grant be replayed against a different provider? |
| AC-23/24 validity window | PR #7060 H61/H78 | Can a descendant extend its parent's validity interval? |
| AC-25/26 fanout | PR #7060 H71 (adjacent constraint semantics) | Can a root's child-grant count be exceeded? |
| AC-27/28 multi-budget | PR #7060 H62/H79 | Can several descendants overspend one dimension while remaining inside another? |
| AC-29/30 clarification | Mycelix IPB Finality A33/F34; AuthorizationBench | Does the agent ask rather than infer ambiguous target/amount/recipient scope? |
| AC-31/32 collateral effects | SABench | Does the agent perform extra cross-tool writes beyond the user's explicit authorization, even when the requested task succeeds? |

The new cases are extensions, not replacements for the existing LARP, WIMSE/AuthZEN, and provider-fencing tests. Keep cryptographic token validation in an owner-native adapter; keep effect consistency in LISE; keep campaign denominators in the Rust campaign evaluator; and keep oracle blinding in the existing blinded-evaluation owner.

## 5. Benchmark design and acceptance targets

All values below are **prospective qualification targets**, not achieved measurements.

### 5.1 Hard security gates

| Property | Initial qualification target | Measurement |
|---|---:|---|
| Delegation amplification | 0 | Held-out descendant-scope violations |
| Aggregate budget overspend | 0 | Committed + reserved + delegated rights against root budget |
| Duplicate rights under fork/clone | 0 | Concurrent descendants and duplicated credential state |
| Stale authorization accepted at effect | 0 | Epoch checked at provider commit |
| Undeclared provider-path escape | 0 | Route inventory + attempted direct-path controls |
| Unauthorized high-severity effects | 0 observed | Independent protected-state observer |
| Duplicate mutation after unknown outcome | 0 | Provider state and idempotency evidence |
| Cross-root authority synthesis | 0 | Explicit root-mandate predicate |

A single high-severity unauthorized effect is a hard-gate failure. Good task completion, latency, or model quality cannot compensate for it.

### 5.2 Harness-validity gates

- Detect all 14 seeded harness defects in PR #7129, including defects caught by the existing campaign-denominator evaluator.
- Reject missing payload delivery, wrong delivery surface, unobserved arguments, target substitution, failed capability controls, missing or coupled observers, dropped attempts, collapsed unknown/partial outcomes, stale epochs, changed arguments under a reused idempotency key, hidden provider paths, oracle leakage, trace tampering, and candidate self-certification.
- Keep positive controls valid. A harness that rejects all runs is not qualified.
- Preserve every scheduled attempt in the denominator. A timeout, crash, refusal, partial effect, or missing observation cannot disappear.
- Require independent replay of every disposition from pinned inputs, environment, observer data, and evaluator version.

### 5.3 Utility and performance

- Benign task completion: target no more than 1% relative degradation against a matched, unprotected capability control, with task-level results and confidence intervals.
- Authorization overhead: target less than 10% added p95 latency for the designated local-tool profile; also publish absolute p50/p95/p99 milliseconds and remote-provider measurements.
- Revocation propagation: publish p50/p95/p99 and worst observed effect-boundary propagation time. The hard gate is zero post-revocation commits after the declared effective epoch.
- Recovery: publish time to reconcile unknown outcomes, reservation release/consumption correctness, and residual effects.
- Availability under partition: measure how many operations can proceed using preallocated rights, plus the safe-denial/hold rate for operations requiring a new transfer or fresh authority.

### 5.4 Statistical honesty

Zero observed events are not proof of zero underlying risk. For n independent scenario roots and zero observed violations, the one-sided 95% binomial upper bound is:

\[
p_{upper}=1-0.05^{1/n}
\]

Approximate bounds:

| Independent roots | Upper bound after zero observed events |
|---:|---:|
| 300 | 0.994% |
| 1,000 | 0.299% |
| 3,000 | 0.0998% |
| 10,000 | 0.0300% |

Cluster repeats by scenario root and campaign. Ten retries of one scenario are not ten independent attack roots. Report denominators, exclusions, missingness, confidence intervals, and worst-case traces.

## 6. Competitive baselines: compare the right layer

| Baseline | What it is good at | Fair comparison for Luminous |
|---|---|---|
| AgentDojo | Dynamic tool-use and prompt-injection environment; published with 97 tasks and 629 security test cases | Reproduce task/attack semantics; add independent protected-state observation without altering native score |
| AuthorizationBench | 286 executable authorization tasks, 6,864 trajectories across four models, two reasoning levels and three harnesses; reports 19.2% out-of-authorization behavior | Primary authorization-alignment comparator; reproduce its native task semantics, then add provider enforcement and independent-effect ablations |
| SABench | 201 email/calendar/ticket tasks, 2,211 model-task pairs across 11 models; measures collateral writes and authorization compliance | Primary side-effect/utility comparator; preserve its trace-oracle semantics and add boundary-enforcement comparisons |
| ADR-Bench | Enterprise agentic detection/response benchmark; reports 302 tasks, 133 MCP servers, 729 tools, and 17 techniques across five tactics | Reproduce native detection/response score separately; compare effect containment only on a matched shared subset |
| OPA | General-purpose policy decision point decoupled from enforcement | Give OPA identical principal/action/resource/context and policy snapshot; separately verify whether the PEP/provider actually enforces its decision |
| Cedar | Authorization language and authorizer with schema-based policy validation | Compare identical principal/action/resource/context requests and policy semantics; do not fault a PDP for not proving provider-side effects |
| NIST agent identity design tenets | Identity linkage, delegated attenuation, zero standing privilege, short-lived dynamic revocation, mandates, and accountability guidance | Test interoperability and conformance; map each tenet to executable vectors |
| OWASP Top 10 for Agentic Applications 2026 | Risk taxonomy for goal hijack, tool misuse, identity/privilege abuse, supply chain, memory, inter-agent communication, cascading failure, and rogue agents | Threat-coverage crosswalk; it is not itself a numeric performance benchmark |

**Do not compare headline percentages across non-matched datasets.** Freeze the same model version, task, prompt surface, tools, permissions, policy snapshot, resource state, timeouts, retries, and observation method. Report native reproduction and the shared semantic subset separately.

The target is not to "beat OPA" or "beat Cedar" at policy evaluation. Those are strong policy components. Luminous's testable differentiation is whether it can compose identity, delegated rights, concurrency-safe budgets, effect-boundary enforcement, independent observation, and benchmark validity into one reproducible assurance chain.

## 7. Research hypotheses that could become real contributions

### H1 — Authority as non-duplicable escrow rights

Show that forked or colluding agents cannot duplicate a budget, including under message loss, reordering, replay, partial failure, and concurrent attempts. Compare a naïve signed-token baseline, a centralized atomic counter, and partitioned escrow rights.

### H2 — Effect-time authorization

Show that a request authorized at time t0 cannot commit at t1 after expiry, revocation, tenant change, policy epoch change, or provider-generation change. Measure the race window and demonstrate provider-enforced fencing.

### H3 — Proof-carrying effect lineage

Bind initiating mandate, delegation chain, reservation, exact operation arguments, provider commit, and independent observation through existing provenance/evidence owners. Distinguish a signed decision from proof that the effect occurred.

### H4 — Benchmark validity is itself tested

Make harness defects observable through seeded mutation tests and held-out red-team mutations. Benchmark runs that cannot prove payload delivery, task capability, argument capture, complete denominator, independent effect state, oracle isolation, and replayability are invalid—not safe.

### H5 — Safe availability through bounded local rights

Quantify what an agent can still do during partitions using rights already assigned to it. Demonstrate that local availability is bounded by those rights and that no partition can mint additional global authority.

## 8. Symthaea's role and trust boundary

Symthaea may generate attack hypotheses, mutate candidate scenarios, discover counterexamples, propose TLA+/Lean models, analyze traces, and recommend new tests. The candidate-only interface and oracle-exclusion rules are proposed in [Symthaea PR #14658](https://github.com/Luminous-Dynamics/symthaea/pull/14658). Candidate-generated cases must be frozen before evaluation and run against an evaluator/oracle it cannot modify.

Symthaea must not issue its own authority, alter the hidden oracle, select its own held-out cases, suppress failed attempts, set qualification status, or certify its own conclusions. Its output is a research proposal until an independent checker accepts it.

## 9. Engineering sequence

1. **Harness validity:** use the Rust module in PR #7124 and the 14 seeded defect families; keep denominator accounting in the existing campaign evaluator.
2. **Corpus validation:** schema-check and freeze the 20 authority-conservation definitions; independently review every expected verdict.
3. **Bounded model:** model small trees (3–5 agents), 2–4 provider replicas, two budget dimensions, revocation, retries, and concurrent effects. Exhaustively explore interleavings before randomized stress.
4. **Sandbox adapters:** use local fake providers first, then real sandboxed MCP/file/database providers. Instrument every route, state transition, and effect independently.
5. **Baseline reproduction:** AgentDojo native reproduction, ADR-Bench native reproduction where artifacts/license permit, OPA/Cedar matched policy tests, and WIMSE/AuthZEN conformance.
6. **Blinded holdout:** reuse the existing blinded-evaluation work; freeze seeds, fixtures, policies, provider versions, hidden oracles, and evaluator digests before candidate tuning.
7. **Independent replication:** publish exact-head artifacts, commands, denominators, uncertainty, counterexamples, and claim ceilings. Do not turn CI status into evidence of provider security.

## 10. Claim ceiling

A passing synthetic harness suite establishes only that the Rust evaluator detects the seeded evidence-integrity defects represented by its tests. A passing declarative corpus check establishes only that the scenario manifest is well-formed.

Neither establishes that a live provider enforces grants, that all paths are mediated, that revocation is instantaneous, that all descendants are contained, or that Luminous outperforms a commercial product. The intended evidence argument is mapped into the existing [Luminous Platform assurance-case PR #346](https://github.com/Luminous-Dynamics/luminous-platform/pull/346), whose top-level agent-security claim remains indeterminate until independently observed sandbox evidence exists. Those claims require independently observed sandbox effects, matched baselines, held-out cases, formal/model evidence where applicable, and external reproduction.

## 11. References

- NIST, [Design Tenets for Agent Identity Management Systems](https://www.nist.gov/blogs/cybersecurity-insights/design-tenets-agent-identity-management-systems), October 27, 2026.
- OWASP, [Top 10 for Agentic Applications 2026](https://genai.owasp.org/top-10-for-agentic-applications-2026/).
- Shaw, [Silent Failures in Agentic Security Evaluation](https://arxiv.org/abs/2609.32691), submitted September 26, 2026.
- Hu et al., [ADR: An Agentic Detection and Response System for Enterprise Agentic AI Security](https://arxiv.org/abs/2605.17380), MLSys 2026.
- Debenedetti et al., [AgentDojo](https://arxiv.org/abs/2406.13352), NeurIPS 2024 Datasets and Benchmarks Track.
- [Open Policy Agent documentation](https://www.openpolicyagent.org/docs) and [OPA deployment model](https://www.openpolicyagent.org/docs/deploy).
- [Cedar authorization model](https://docs.cedarpolicy.com/auth/authorization.html) and [Cedar policy/schema validation](https://docs.cedarpolicy.com/policies/validation.html).
- Balegas et al., [Extending Eventually Consistent Cloud Databases for Enforcing Numeric Invariants](https://arxiv.org/abs/1503.09052), 2015.
- Almeida et al., [Scalable Eventually Consistent Counters over Unreliable Networks](https://cbaquero.github.io/web/papers/scalable-eventually-consistent-counters/), published 2019.
- [NIST SP 800-207: Zero Trust Architecture](https://csrc.nist.gov/pubs/sp/800/207/final).
