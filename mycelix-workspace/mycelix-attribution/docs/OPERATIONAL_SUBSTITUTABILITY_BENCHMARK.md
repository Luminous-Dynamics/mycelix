# Operational Dependency and Substitutability Benchmark

**Status:** Draft benchmark proposal; no runtime change  
**Date:** 2026-12-16  
**Target:** mycelix-attribution

## Problem

A dependency registry or provider inventory can show which components an organization uses. It does not establish that a fallback can actually preserve service. Two alternatives may share an upstream foundation model, update channel, cloud region, identity provider, KMS, data store, network, energy source, or constrained compute pool. Several services may each claim a fallback yet be unable to use those fallbacks simultaneously.

The Bank of England/FCA Artificial Intelligence Consortium Report 2026 identifies these common-dependency and correlated-risk mechanisms and recommends supply-chain visibility, tested switching and continuity arrangements. This benchmark proposes an executable test boundary for one part of the problem: joint service continuity under shared capacity and declared failure-domain combinations.

## Service and resource contracts

Each critical service declares:
- service ID and owner;
- native demand unit (for example, payments per 60 seconds or fraud checks per 60 seconds);
- measurement window;
- priority set by an authorized owner;
- recovery time objective (RTO);
- recovery point objective (RPO), where relevant;
- criticality and explicitly allowed degraded states.

Each dependency declares:
- stable dependency identifier;
- failure-domain identifier;
- resource unit and capacity per measurement window;
- capacity evidence, issuer, scope, timestamp and expiry.

Each route declares:
- the service it can provide and its service unit;
- dependency IDs it consumes;
- resource-use coefficient for each dependency (resource units per service unit);
- route throughput capacity and measurement window;
- switch time;
- evidence for legal/contractual exit, data portability, interoperability, current failover test and capacity verification.

Custom validation must ensure the coefficient map keys exactly match the declared dependency IDs. A service-specific quantity must never be summed with another service's different unit.

## Qualification states

- **FULL:** verified eligible routes jointly meet the service's full demand within RTO.
- **PARTIAL:** known eligible routes provide some but not all demand and no unknown route evidence could change the result.
- **NONE:** no credited service is available.
- **REVIEW_REQUIRED:** unknown or missing evidence could change the conclusion.

Unknown capacity, unknown lineage, missing portability evidence, stale failover evidence or unverified capacity receives no green credit. A cryptographic proof of a source assertion does not prove that the source measurement is truthful; witness and source-quality review remain necessary.

## Allocation policies

The transparent baseline allocates services by descending authorized priority and stable service ID, then routes by declared route order and stable route ID. It is replayable but not globally optimal; route-order sensitivity must be published.

A separate small-instance max-min LP challenger can test whether a better feasible allocation exists under divisible service units, linear resource coefficients, static verified capacities and known routes. Its objective is to maximize minimum normalized continuity within each priority tier while preserving higher-priority guarantees. It is a benchmark oracle, not the production allocator and not a model of uncertain, integer, nonlinear or time-varying capacity.

## Required adversarial cases

1. Two nominally independent vendors sharing one upstream model or cloud region.
2. Multiple fallback routes consuming one identity/KMS/data/network control plane.
3. Different service units sharing constrained compute capacity.
4. Fallback demand greater than aggregate available capacity.
5. Switch time exceeding the service RTO.
6. Unknown or expired capacity evidence.
7. Data not portable or formats not interoperable.
8. A current failover test missing a recent provider/model update.
9. Route-order greedy allocation starving a service despite a feasible alternative.
10. Scenario enumeration truncated before all requested failure combinations are tested.

## Benchmark targets

- Zero false-green classifications on frozen common-mode, missing-evidence, stale-test and RTO-breach controls.
- At least 95% precision and recall on a future independently adjudicated dependency-topology dataset of at least 1,000 graphs.
- 100% reconciliation of service demand, served quantity and shortfall; route capacity; and shared dependency consumption.
- 100% explicit service units and measurement windows.
- LP challenger: solver-certified optimality only on its stated linear model; report feasibility, primal/dual residuals, tolerances and runtime.
- Real failover qualification: independently witnessed RTO/RPO, quality, throughput, error rate, data integrity, degraded service and recovery evidence.
- Statistical false-positive rates are calibrated to a declared level; zero false positives is not a valid universal statistical target.

## Privacy and evidence handling

Sensitive contract clauses, exact capacity, route topology, security configuration and recovery runbooks should remain in an appropriately access-controlled encrypted evidence store. Shared DHT records should carry only approved metadata, evidence commitments/digests, issuer and verifier identity, scope, expiry and revocation/supersession references. Selective-disclosure or zero-knowledge attestations may be explored for bounded predicates, but must not be represented as substitutes for trustworthy source measurement.

## Current status

The research package contains a Python synthetic reference allocator, an optional SciPy/HiGHS LP challenger, a Rust reference module not yet compiled, synthetic adversarial fixtures and tests. No live supplier data, contract, failover exercise or institutional service is assessed. This document proposes future Mycelix integration; it does not claim that the hApp currently implements these records.
