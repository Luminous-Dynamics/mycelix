# Time-Expanded Portfolio Recovery Benchmark

**Status:** Draft research benchmark; documentation only; no runtime behavior change  
**Date:** 2026-12-16  
**Target:** Mycelix Attribution / operational dependency evidence research

## Why extend static substitutability?

A route may be technically available but not ready in time. Several critical services may each have a fallback and still be unable to use all fallbacks simultaneously because they share compute, identity, key management, network, data or other constrained dependencies. A single outage-time snapshot also misses queues, recovery duration and work that remains unresolved at the end of the observation horizon.

The time-expanded benchmark therefore models period-specific demand, route/dependency capacity, availability, failures, activation delays, service queues, recovery and RTO/RPO-related evidence.

## Time-indexed service model

For service s, route r and period t:

- x[s,r,t] is delivered service quantity in the service's declared native unit.
- b[s,t] is end-of-period FIFO backlog.
- u[r,t] is a binary route-start decision.
- demand[s,t] is incoming service demand.
- dependency capacity[k,t] is resource capacity in the dependency's declared resource unit.
- a[k,s,r] is resource consumption per unit of service output.

Queue conservation:

b[s,t] = b[s,t-1] + demand[s,t] - sum_r x[s,r,t]

Shared dependency capacity:

sum_(s,r) a[k,s,r] * x[s,r,t] <= dependency_capacity[k,t]

Route output is additionally constrained by route throughput, dependency availability, failure-domain state, evidence eligibility and route activation completion. A route cannot be credited before its switch delay has elapsed or while a required dependency is unavailable.

RTO is a service-level time tolerance and is not a source of capacity. RPO is a data-loss/recovery-point requirement and is not interchangeable with RTO. The current reference uses route RPO as an eligibility threshold; detailed replication lag and data reconciliation remain future work.

## Three distinct comparison policies

1. **Reactive greedy baseline:** observes the current period only, allocates by declared priority and stable route order, and activates fallbacks lazily.
2. **Per-scenario deterministic MILP:** receives the complete scenario path in advance. It is a clairvoyant upper bound, not a deployable policy or fair comparison against a reactive policy.
3. **Non-anticipative finite-scenario robust MILP:** jointly optimizes a declared scenario set. Scenarios with identical observed histories through period t must have the same route-start and service-allocation decisions at t. Decisions may branch only after current-period demand, capacity, availability or failure observations diverge.

The third policy assumes the current-period state is observable before decisions in that period. Detection latency, partial observation and forecast error require a different model.

## Probability-free robust objective

No scenario probabilities are assumed. The model uses a finite, explicitly declared stress set and lexicographically:

1. maximizes worst-case minimum critical-service continuity within each declared priority tier;
2. minimizes worst-case normalized backlog area, normalizing each service by its own total demand before comparison;
3. minimizes the unweighted sum of normalized backlog areas across the declared scenario set as a deterministic tie-break (not an expected value);
4. minimizes worst-case activation cost in one common declared cost unit.

The unweighted tie-break is sensitive to scenario-set composition. Duplicating a scenario changes its influence on that tie-break; scenario selection, provenance, grouping and governance must be reported. It must not be called expected loss or average real-world performance.

## Required output and evidence

- Per-service demand unit, served units, outstanding units, FIFO wait quantiles and RTO breach diagnostics.
- Per-period route usage and shared dependency-resource consumption.
- Route activation, ready period, switching delay and activation cost.
- Observed scenario information sets and non-anticipativity constraint count.
- Worst-case tier continuity, worst-case normalized backlog, unweighted scenario-sum tie-break and worst-case activation cost.
- Solver version, termination status, MIP gap, node count and numerical tolerances.
- Independently recomputed queue, route capacity and shared dependency balances.
- Evidence class and explicit statement of what was not measured.

Service-native units must remain separate. Payments per minute, fraud checks per minute, support cases per hour and other outputs must not be summed into a synthetic portfolio throughput.

A near-full MILP result within the declared 2e-6 continuity tolerance is labelled `FULL_WITHIN_SOLVER_TOLERANCE`; its raw continuity ratio is retained and is not rounded to 1.0.

## Synthetic v0.14 reference result

The current four-scenario fixture includes no failure, primary-cloud failure, shared identity control-plane failure and a compound outage/capacity/demand shock. The non-anticipative model pre-warms both fallback routes before the primary-cloud outage can be observed. It achieves worst-case critical-service continuity of 0.50 with 10 synthetic activation-cost units. Shared identity remains the binding common-mode failure. These are mechanics tests only and are not measurements of real suppliers or operators.

## Acceptance tests

- No future failure or demand observation changes decisions made before it is revealed.
- Scenarios with identical observed histories have identical decisions for the current period.
- A branch can recourse after observed histories diverge.
- Queue and shared capacity identities reconcile for every service and scenario.
- No unknown or unverified capacity receives service credit.
- Route startup delay, RTO, RPO and right-censored backlog are tested separately.
- Solver stages must report optimal termination; time-limited incumbents remain unqualified.
- Numerical solver tolerance is reported, never silently rounded away.
- No scenario probability, expected loss or VaR is emitted without independent probability evidence.

## Privacy and Mycelix boundary

Provider contracts, detailed dependency topology, capacity ceilings, incident timelines, identity/KMS configuration and recovery runbooks may be sensitive. They must not be written in plaintext to a broadly replicated public DHT.

A future Mycelix integration should store only approved metadata, source/evidence commitments, issuer/verifier identity, scope, timestamp, expiry, revocation and supersession references. Detailed evidence belongs in an appropriately protected evidence store. A signed or zero-knowledge statement proves what was attested under its protocol; it does not by itself prove that the underlying capacity measurement or supplier declaration is true.

## Current limits

- The current time step is discrete; it must be materially finer than the real service impact tolerance.
- Service output is continuous/divisible, not indivisible jobs or transactions.
- The robust MILP knows the declared finite stress set, but not which future path will occur.
- No event probabilities or statistical loss distributions are inferred.
- The per-scenario MILP remains clairvoyant.
- Detailed RPO data-loss dynamics, data-integrity reconciliation, dual-run costs, failback, partial observability and rolling-horizon forecasts are not yet implemented.
- No real operator topology, contracts, impact tolerance, incident log or witnessed failover has been assessed.
- This is not a DORA/FCA/PRA compliance certificate.

## Next work

1. Rolling-horizon receding control with explicit forecast errors and current-observation-only actions.
2. Delayed failure detection and partial observation.
3. Mixed-integer indivisible service quanta and switching/failback/dual-run costs.
4. RPO state dynamics and data-integrity reconciliation.
5. Independently adjudicated temporal dependency topology benchmarks.
6. Consented and independently witnessed operational failover exercises.
