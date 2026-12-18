# Fault-logic benchmark protocol v0.1

## Objective

Compare exact minimal failure cut-set enumeration for monotone portfolios with nested ALL_OF, ANY_OF and AT_LEAST(k,n) gates and canonical shared fault-domain identities.

## Matched baselines

Run the same frozen formulas and semantics against:

1. MOCUS-style expansion.
2. Bottom-up antichain/cut-set enumeration.
3. Binary decision diagram construction and cut-set extraction.
4. SAT/MaxSAT-based minimal-cut-set enumeration with equivalent encoding.
5. This dependency-free reference.

Do not compare headline scores from different formula populations, fault semantics or hardware.

## Frozen corpus

Include:
- atom, ALL_OF, ANY_OF, and every threshold boundary from 1-of-N through N-of-N;
- nested mandatory dependencies and alternatives;
- shared transitive atoms under different node IDs;
- partial common-cause overlap;
- same digest under distinct dimension IDs;
- duplicate child attacks;
- cycle, dangling child, orphan, stale/revoked and unknown evidence;
- incomplete inventory and budget exhaustion;
- output-size explosions and serialization permutations.

The Python test suite creates 240 deterministic nested models with 2–5 atomic fault keys and compares the cut-set algorithm with a separately evaluated 2^N Boolean oracle.

## Non-compensatory gates

- Zero missing minimal cut sets against the exact oracle in the frozen bounded panel.
- Zero non-minimal cut sets.
- Zero false common-cause separation from aliased node IDs.
- Zero false key merging across dimensions.
- Zero threshold inflation from duplicated child references.
- Zero numeric cut-set claims with incomplete inventory or unknown currentness.
- Zero partial results on budget exhaustion.
- Deterministic outputs under node and child serialization permutations.

## Performance measurements

Record p50/p95/p99 runtime, peak RSS, node/edge/atom count, gate arity, output cut-set count, maximum cut cardinality, candidate extensions, and early-exit reason.

Scale formula size and output cardinality separately. Exact minimal-cut enumeration is output-sensitive; never reward truncation or weakened semantics as a performance gain.

## Current execution status

The Python reference has been executed locally. Rust is compiled/tested only by the exact-head GitHub Actions workflow after PR creation. No MOCUS/BDD/SAT matched baseline has been run yet, so no performance or SOTA superiority claim is made.

## Claim ceiling

The generated corpus qualifies only the declared small formulas and the finite oracle comparison. It does not establish unbounded correctness, real-world dependency completeness, reliability probability accuracy, operational independence, or production readiness.


## Standards and research comparators

- IEC 61025:2006 (Edition 2) remains the published valid edition on the IEC product page; IEC TC 56 lists Edition 3.0 as in progress. Track the revision rather than freezing terminology to the 2006 edition.
- WAP (2017 IEEE ISSRE) demonstrates SAT-based minimal-cut-set computation using DPLL and blocking clauses, compared with a commercial fault-tree tool.
- Tolo & Andrews (ESREL 2026) study dependency-aware minimal-cut-set culling for BDD construction within dependent fault/event trees. This is especially relevant to the scalability and dependency-aware comparison lane.

These sources show that MOCUS, BDD and SAT are established method families and dependency-aware BDD culling is active research. The Mycelix contribution is the integration boundary: monotone ALL/ANY/K-of-N semantics over canonical, dimension-qualified Mycelix fault-domain identities with fail-closed incomplete-evidence and resource-budget behavior. No novelty claim is made for the gate algebra itself.
