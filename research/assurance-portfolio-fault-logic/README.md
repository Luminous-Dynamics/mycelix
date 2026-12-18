# ASSURE-PORTFOLIO-LOGIC-001 — Monotone fault-logic reference

**Status:** independent, dependency-free research model; proposed child extension to #5762. Not integrated into the canonical portfolio engine or production risk assessment.

## Problem

The #5765 multi-valued/transitive dependency model correctly refuses numeric cut sets for Optional and RedundantOrFallback dependencies under its existing any-one-compromise assumption. That avoids a false result, but it leaves mandatory, alternative, and quorum topologies without a qualified shared failure semantics.

This reference defines:

- **Atom(x):** one canonical fault-domain identity fails.
- **ALL_OF:** all child components are required; failure of any child fails the parent.
- **ANY_OF:** at least one child path must work; every child must fail to fail the parent.
- **AT_LEAST(k,n):** at least k children must work; at least n-k+1 child failures fail the parent.

A portfolio with multiple roots requires every root; failure of any root fails the portfolio.

## Paradigm shift

A flat list cannot distinguish a required database from an alternative provider or a 3-of-5 witness quorum. Treating every dependency as mandatory overstates single-point-of-failure exposure; omitting alternatives understates common-cause risk.

The reference computes exact minimal failure cut sets over canonical `(dimension_id, identity_digest)` keys. Different node IDs with the same key remain one common cause; the same digest in different dimensions remains distinct. Duplicate child references are rejected so one signer cannot count twice in a threshold.

## Resource and evidence discipline

- Incomplete coverage or unknown currentness returns no numeric cut-set result.
- Stale or revoked evidence is rejected.
- Node, edge, gate arity, atom, output and candidate-extension ceilings are explicit.
- K-of-N combinations are generated lazily; the full binomial set is never preallocated.
- Budget exhaustion returns no partial cut sets and no minimum cardinality.
- Ordering of nodes and child serialization must not change the result.

## Validation

The Python reference has 29 tests, including 240 deterministic generated formulas compared against a separately evaluated 2^N Boolean truth-table oracle. Twelve frozen known-answer examples are included.

The dependency-free Rust crate has 23 test functions authored. Rust compilation, formatting, tests and Clippy are delegated to the exact-head workflow; no Rust pass is claimed locally.

Run local Python checks:

```sh
./run-reference-checks.sh
```

## Owner boundaries

- #1371 / QUAL-001E owns canonical fault-domain dimensions and independence profiles.
- #1243 / LEX-NET-030 owns source/evidence dependency and corroboration relations.
- #5695/#5696 own the canonical portfolio policy and current cut-set API.
- #5762/#5765 own multi-valued/transitive dependency projection.
- #6882 owns decision proof-obligation compilation and safe evidence minimization.
- #6763 owns Craft-specific impact/support sufficiency.
- This crate owns only monotone component-failure gate algebra and a bounded cut-set reference. It does not replace a proof-obligation compiler, support evaluator, or dependency graph.

The same gate names can mean different propositions in evidence sufficiency and reliability analysis. Any adapter must declare and verify the exact semantics; syntactic similarity is not equivalence.

## Industry positioning

IEC 61025:2006 is the current valid edition of the international fault-tree-analysis standard. Established approaches include MOCUS-style expansion, binary decision diagrams (BDDs), and SAT-based minimal-cut-set enumeration. A 2026 ESREL paper studies dependency-aware minimal-cut-set culling for BDD construction.

This project does not claim a faster or more scalable algorithm. Its initial contribution is explicit ALL/ANY/K-of-N semantics, canonical common-cause identity, deterministic bounded enumeration, an independent truth-table oracle, and fail-closed handling of incomplete evidence. See `docs/BENCHMARK-PROTOCOL.md`.

## Claim ceiling

This is qualitative monotone Boolean analysis. It does not establish probability, statistical independence, repair/failover timing, temporal sequences, source completeness, physical truth, production assurance, or SOTA superiority.
