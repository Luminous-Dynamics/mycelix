# Industrial Capability Composition Benchmark v0.1

**Status:** executable synthetic reference / proposed cross-owner conformance benchmark.  
**Owner:** Mycelix Manufacturing benchmark contribution.  
**Scope:** composition semantics across product/process requirements, evidence-scoped capability claims, temporal capacity snapshots, owner-authorized reservations and disruption dependency paths.

## Why this benchmark exists

The current Luminous work already has distinct owners for:

- manufacturing feasibility semantics (Mycelix #6992 / draft PR #7011);
- temporal-capacity arithmetic and the separate booking-authority problem (Mycelix #6993 / #6997);
- evidence-scoped machine/lab/process capability passports (Mycelix #6995);
- capability closure and disruption resilience (Mycelix #7006 / draft PR #7007);
- intent-to-qualified machine/production routes (Symtropy #6786 / draft PR #6790).

Those components are deliberately separate. This benchmark tests whether their **outputs compose without semantic promotion or scope drift**. It does not create a parallel MES, scheduler, DID/VC stack, capability registry, inventory authority or product-passport ontology.

## Core invariants

1. A capability claim is bound to exact legal entity, site, resource, process, product revision, method, unit, claim type, issuer role and structured scope digest.
2. Self-declaration, attestation, independent verification, qualification, current availability, reservation, execution and product acceptance remain distinct states.
3. A throughput rate (e.g. pieces/hour) is not a concurrent occupancy capacity (e.g. test bays or machine slots).
4. A capacity snapshot is not a reservation. A feasible snapshot without a current owner-authorized committed booking bound to the same capacity revision remains Unknown for a schedule-dependent route.
5. A booking must bind the exact resource, unit, scope, order, interval, quantity, resource-owner authority and capacity revision.
6. Half-open intervals [start,end) apply: a booking ending at t does not overlap one beginning at t.
7. AND prerequisites compose within a route; OR alternatives exist between routes. A failed route does not suppress a valid OR alternative.
8. Unknown, expired, revoked, stale or incomplete evidence never becomes a positive result by default.
9. Two qualified suppliers are not independent alternatives when their critical upstream dependency roots are shared; pairwise overlaps matter even without one root shared by every path.
10. A route-feasibility result does not itself establish broad capability closure, disruption probability, investment bankability, product certification or physical performance.

## Included fixture corpus

The frozen 24-case corpus covers:

- valid cross-owner composition;
- wrong site and scope;
- expired passport and self-declaration;
- missing owner booking and pending hold;
- capacity overbooking and unit mismatch;
- throughput-rate / concurrency confusion, including a pool incorrectly typed as a throughput rate;
- stale capacity evidence;
- valid and invalid OR route alternatives;
- half-open interval boundaries;
- duplicate reservation references, including a duplicate outside the requested window;
- incomplete capacity horizons;
- revoked reservations;
- incomplete AND prerequisites.

Separate resilience micro-fixtures test single-supplier claims, duplicate supplier identity, missing dependency evidence, disjoint paths and pairwise shared upstream cut sets. They do not estimate disruption probability or claim a general graph-theoretic reliability solution.

## Baselines and evaluation protocol

Compare under the same corpus and the same admitted evidence:

1. **Naive weighted readiness score:** diagnostic baseline for compensatory false-ready behavior.
2. **Independent component checks without exact joins:** validates each record in isolation but does not bind entity/site/resource/process/scope/order/time across records.
3. **Exact composition reference:** this benchmark's deterministic oracle.
4. **Human adjudication:** two independent reviewers for expected labels, with disagreements retained and adjudicated before a frozen release.

Report a metric vector, not one blended score:

- exact-scope false acceptance;
- critical false-ready rate;
- false-block rate on adjudicated positives;
- Unknown recall for missing/stale/conflicted evidence;
- OR-route recovery accuracy;
- reservation identity/scope mismatch detection;
- over-capacity accepted booking count;
- shared-cut-set detection;
- critical-evidence provenance coverage;
- runtime and memory by graph/case size;
- reviewer effort and disagreement.

The current 20-case corpus is a smoke/conformance corpus, not statistically sufficient for accuracy claims. A promotion benchmark should contain at least 200 independently adjudicated negative and 200 positive cases, with site/family-separated holdouts and a pre-registered challenge set.

## Proposed acceptance gates

- 100% expected disposition agreement on frozen synthetic known-answer cases.
- Zero false-ready on enumerated critical adversarial cases.
- Zero accepted capacity overuse.
- 100% critical-scope binding on positive cases.
- Deterministic output under irrelevant evidence-array permutations.
- Correct distinction between route-level feasibility and system-wide resilience claims in the frozen counterexamples.
- A larger adjudicated holdout before any false-acceptance or false-rejection rate is claimed.

These are proposed gates, not current industry benchmarks or demonstrated superiority.

## Limits and non-goals

The Python reference uses synthetic claims and owner receipts. It checks structural fields and authored trust flags; it does **not** validate real issuer signatures, accreditation databases, calibration records, legal rights, Holochain authority, transaction serializability, scheduling optimality, buyer specifications or physical manufacturing.

The owner-authoritative concurrent booking problem remains a separate distributed-systems benchmark (#6997). The machine route compiler and capacity module remain authoritative owners of their own semantics; this harness checks a narrow composition contract.

## Run

From this directory:

```bash
python -m unittest -v
```

The runtime evaluator/tests use only the Python standard library. The optional CI fixture audit uses pinned `jsonschema==4.26.0` to validate scenario descriptors and materialized evaluation inputs. Fixtures, evaluator version and test source should be pinned by a reproducibility receipt when this benchmark is promoted beyond v0.1.
