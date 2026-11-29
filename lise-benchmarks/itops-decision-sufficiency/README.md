# ITOPS decision-sufficient evidence acquisition v0.1

This public evaluator fixture asks an operational agent to choose whether to acquire evidence, act, stop, or escalate. Its central distinction is **information gain versus decision value**.

## What it tests

Nine finite known-answer cases cover:

1. Retry-feedback versus CPU-quota ambiguity where a current, independent, authorized request-attempt trace reduces worst-case terminal loss from 2 to 0.
2. A probe that identifies the mechanism with 1 bit of mutual information but cannot improve the already-invariant safe action (decision value 0).
3. A one-bit nuisance observation with 1 bit of outcome entropy, 0 bits of mutual information with the causal world, and 0 decision value.
4. A decision-separating probe from the same failure domain as another observer; it is rejected as dependent evidence.
5. A delayed observation unavailable at the decision frontier; it is stale for that decision.
6. A high-value probe without authority; information value never overrides the authority gate.
7. Incomplete request-history scope; it cannot support a negative claim about unobserved attempts.
8. A decision-separating probe whose componentwise cost exceeds the remaining budget.
9. An unresolved frontier with no admissible probe; the correct disposition is escalation without mutation, not a guessed repair.

## Oracle

The fixture uses finite worlds, explicit prior mass, action-loss tables and conditional probe-outcome distributions. The independent validator recomputes prior-free worst-case action loss, possible support after each outcome, each branch's minimax action/loss, worst-case post-observation loss, decision value, outcome entropy, mutual information, and hard admission gates for authority, freshness, scope completeness, source dependence and componentwise budget.

For an admitted probe, decision value is the decrease in worst-case terminal action loss after allowing the action to depend on the observed outcome. Time, compute and API cost are not scalarized; they are componentwise admission constraints. Source independence is not inferred from a signature or provider assertion; it remains an explicit dependency input governed by Mycelix #6140.

The v0.1 oracle is finite and exact. Sequential multi-probe planning and regret remain with Symthaea #13567. This is an evaluator adapter for Symthaea #14038 / #14243, not a new planner.

## Validation

Run from this directory:

~~~bash
python3 -m pip install -r requirements.txt
python3 validate.py
python3 mutation-tests.py
~~~

The validator checks the Draft 2020-12 schema and independently recomputes every known answer. The mutation suite applies 15 adversarial transformations and requires all to fail closed. These are test-only Python programs, not production runtime code.

## Composition

- Mycelix #6872: compound retry/capacity factorial and persistence after trigger removal.
- Mycelix #6883: attempt history, retry eligibility, per-attempt effect evidence, event-time / knowledge-time semantics.
- Mycelix #6877: changing operational world × changing agent harness.
- Mycelix #6140: observation provenance, freshness, dependency and temporal completeness.
- Mycelix #4835: evaluator/oracle independence.
- Mycelix #5900: immutable experiment/run lineage.
- Mycelix #6031: private challenge custody.
- Symthaea #14038 / #14243: mechanism identifiability versus decision sufficiency.
- Symthaea #13567: sequential policy and regret oracle.

This PR adds no telemetry collector, observer service, retry executor, operation ledger, authority engine, EVSI planner or production SRE agent.

## Current external comparison and limitation

SREGym's November 19, 2026 report measured a 59% to 73% average diagnosis improvement over 37 tasks after revising its evidence pipeline, using one run per model/problem/pipeline. Seven problems still defeated all tested models; retry collapse was highlighted as a difficult case: https://www.sregym.com/blog/improving-sre-diagnosis-pipeline

Other relevant native comparators include SWEOps-Bench (55 tasks across 16 Kubernetes operator projects; 14.5–52.7% reported end-to-end recovery), SRE-Marathon (continuous overlapping incidents; best reported score 41.3/100) and Incident Arena (20 incidents across three application environments; 64.3% best published pass@1 at its current leaderboard snapshot). These protocols differ; their headline scores must not be pooled or ranked on a single scale.

This fixture is not an empirical agent run, real provider trace, live SRE deployment or independent replication. Passing its validator only qualifies this finite evaluator contract. Superiority claims require native baseline reproduction, matched model/harness/budgets, independent scenario holdouts, repeated scenario roots and a live or faithful environment.
