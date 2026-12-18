# ASSURE-PORTFOLIO-LOGIC-001 — Monotone fault-logic reference

**Status:** independent, dependency-free research reference; proposed child extension to #5762. It is not integrated into the canonical assurance portfolio engine or a production risk/safety assessment tool.

## Problem

The #5765 multi-valued/transitive dependency reference correctly leaves Optional and RedundantOrFallback cut-set semantics unsupported under its existing any-one-compromise assumption. That avoids false numeric risk claims, but it leaves mandatory, alternative and quorum topologies without an explicit shared fault interpretation.

This crate defines:
- **Atom(x):** one dimension-qualified fault-domain identity fails.
- **ALL_OF:** all child components are required; failure of any child fails the parent.
- **ANY_OF:** at least one child path must work; all children must fail to fail the parent.
- **AT_LEAST(k,n):** at least k children must work; at least n-k+1 child failures fail the parent.

A portfolio with several roots requires every root; failure of any root fails the portfolio.

## Paradigm shift

A flat dependency list cannot distinguish a required database from an alternative provider or a 3-of-5 verifier quorum. Treating every dependency as mandatory overstates single-point-of-failure exposure; dropping alternatives understates common-cause risk.

The model computes minimal failure cut sets over canonical `(dimension_id, identity_digest)` keys. Different node IDs with the same key remain one common cause; identical digest bytes in different dimensions remain distinct. Duplicate child references are rejected so a single witness cannot count twice.

## Safety and resource rules

- Incomplete inventory or unknown currentness returns no numeric cut-set result.
- Stale or revoked evidence is rejected.
- Node, edge, gate-arity, atom, output and candidate-extension ceilings are explicit.
- K-of-N combinations are generated lazily; the full binomial expansion is never preallocated.
- Candidate budget is capped at one million extensions.
- Budget exhaustion returns no partial cut-set list or minimum cardinality.
- Node/child serialization order must not change the output.

## Validation

The Python oracle suite contains 14 focused tests, including 240 deterministic generated formulas compared with a separately evaluated exhaustive Boolean truth-table oracle. Frozen known-answer examples are included.

The dependency-free Rust reference contains 11 unit-test functions. Rust formatting, compilation, tests and Clippy are executed by the exact-head GitHub Actions workflow; no Rust pass is claimed until that workflow reports success.

Run local Python checks:

```sh
python3 -m unittest discover -s oracle -p 'test_*.py' -v
```

## Owner boundaries

- #1371 / QUAL-001E owns canonical fault-domain dimensions and independence profiles.
- #1243 / LEX-NET-030 owns source/evidence dependency and corroboration relations.
- #5695/#5696 own the canonical portfolio policy and current cut-set API.
- #5762/#5765 own multi-valued/transitive dependency projection.
- #6882 owns decision-specific proof-obligation compilation and safe evidence minimization.
- #6763 owns Craft-specific impact/support sufficiency.
- This crate owns only monotone component-failure gate algebra and bounded minimal-cut enumeration.

A fault tree asks when a modelled component/portfolio becomes unavailable. A proof-obligation model asks whether a decision claim is sufficiently supported. Similar ALL/ANY/K-of-N syntax does not make these propositions interchangeable. An adapter must bind exact semantics; this crate does not add a second dependency graph or alter the #5765 API.

## Industry positioning

IEC 61025:2006 remains the current valid edition of the international fault-tree-analysis standard. Established techniques include MOCUS-style expansion, binary decision diagrams (BDDs), and SAT-based minimal-cut-set enumeration. A 2026 ESREL paper studies dependency-aware minimal-cut-set culling for BDD construction.

This project does not claim a faster or more scalable algorithm. Its contribution is explicit ALL/ANY/K-of-N fault semantics, canonical common-cause identity, deterministic bounded enumeration, an independent truth-table oracle and fail-closed handling of incomplete evidence. See `docs/BENCHMARK-PROTOCOL.md`.

## Claim ceiling

This is qualitative monotone Boolean analysis. It does not estimate probabilities, establish statistical independence, model repair/failover timing or dynamic sequences, prove dependency inventory completeness, or claim production readiness or SOTA superiority.
