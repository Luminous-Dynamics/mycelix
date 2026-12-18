# EXTREL-SOURCE-DEPENDENCY-001 — provenance overlap without false independence

**Version:** 0.2.0  
**Class:** synthetic research/reference evaluator  
**Claim ceiling:** declared dependency overlap only; not truth, statistical independence, authority, legal status or field validation.

## Design

Distinct authors, institutions, signatures or timestamps do not by themselves establish independent evidence. Reports may share samples, sensors, calibration records, operators, custody routes, analysts, software, funders or governance controllers.

The evaluator compares dependency closure independently across five typed axes: observation lineage; measurement process; chain of custody; analysis process; and governance influence. Edges cannot silently propagate between axes. The output is conservative:

- `declared_shared_dependency`: a shared dependency is explicitly present in the reviewed graph, even if its inventory is incomplete.
- `no_declared_shared_dependency_in_reviewed_scope`: no overlap is declared and that axis has a complete reviewed inventory, reviewer reference and timestamp, with no unresolved references.
- `unknown_or_incomplete`: inventory is incomplete, unknown, disputed or unresolved.

No result is `independent=true`. A complete, disjoint graph establishes only that no shared dependency was declared within the bounded reviewed scope. Missing edges are not proof of absent common causes.

## Synthetic fixture

Reports A and B use distinct transformation artifacts but share raw sample `raw-water-sample-17`, sensor `sensor-4`, calibration record `calibration-2026-11` and operator `operator-9`. The fixture deliberately leaves custody, analysis and governance inventories incomplete/unknown/disputed. Reports C and D use distinct raw-data lineages but share a sensor and calibration record; the model keeps these axes separate.

## Local benchmark

Five-run medians on Python 3.13.5 / Linux x86-64, one local host:

| Shared dependency nodes | Graph nodes | Dependency edges | Validation median | Assessment median | Peak traced allocation |
|---:|---:|---:|---:|---:|---:|
| 100 | 102 | 200 | 0.438 ms | 7.594 ms | 75,122 B |
| 1,000 | 1,002 | 2,000 | 3.893 ms | 60.208 ms | 281,722 B |
| 10,000 | 10,002 | 20,000 | 39.642 ms | 696.520 ms | 5,624,052 B |

This is a structural microbenchmark, not an SOTA or vendor comparison. It excludes dependency discovery, network, storage, signature verification, DHT validation, human review, statistical inference and provenance authentication.

## Acceptance targets

- 100% detection of explicit shared dependency nodes in a frozen typed suite.
- 0 promotion of incomplete, unknown, disputed or unresolved inventories to no-shared-dependency.
- 0 positive independence claims from graph absence alone.
- 100% rejection of cycles, dangling references, duplicate IDs and untyped/cross-axis relations.
- Deterministic output under input permutations.
- Known shared dependencies remain visible even when other axes are unknown.

## Structural microbenchmark and long-chain robustness (local, not SOTA)

Five-run medians on Python 3.13.5 / Linux x86-64:

| Shared dependency nodes | Graph nodes | Dependency edges | Validation median | Assessment median | Peak traced allocation |
|---:|---:|---:|---:|---:|---:|
| 100 | 102 | 200 | 0.275 ms | 6.717 ms | 45,792 B |
| 1,000 | 1,002 | 2,000 | 3.794 ms | 55.375 ms | 273,148 B |
| 10,000 | 10,002 | 20,000 | 63.906 ms | 758.781 ms | 5,624,188 B |

The benchmark is a single-host Python structural microbenchmark. It excludes network, storage, signatures, DHT validation, human review, dependency discovery and statistical inference. Cycle detection uses iterative traversal; local stress checks at 10,000-edge acyclic and cyclic chains passed without recursion-depth failure. The committed suite includes 1,500-edge acyclic and cyclic regressions. These results are not an SOTA/vendor comparison.

## Research limitations

A dependency graph is not a causal model, likelihood ratio or evidential weight. Statistical evidence assessment requires explicit competing propositions, source-level hypotheses and an appropriate background population. The graph only assists provenance review.

The vocabulary is an application profile over general provenance concepts, not a claim that W3C PROV-O defines evidential independence. No live or protected data is included; all fixture content is synthetic.


## Oracle-separated hidden-common-cause results

The companion benchmark has 804 cases and 4,020 axis checks: 800 seeded adversarial cases plus two identical-input/opposite-truth twin pairs. On this generated corpus:

- Explicitly visible shared dependencies: **802/802 detected (100%)**.
- Hidden common causes absent from the graph: **0/378 detected**; **378/378 abstained (100%)** because no externally verified scope binding is provided.
- Deliberately false complete-review claims: **105**; **0** were cleared by the default evaluator.
- False declared overlap from injected entity-identity collisions: **48/2,840 true negatives (1.69%)**.
- Known overlap detected despite incomplete/disputed inventory: **346/346 (100%)**.
- Median / p95 evaluator time across the 804 generated cases: **0.142 ms / 0.475 ms** on one local Python 3.13.5 host; not a production or comparative performance claim.

The two twin pairs have byte-equivalent observed graph inputs and opposite oracle truth. The evaluator returns identical predictions in each pair. This establishes an identifiability limit: hidden common causes cannot be recovered from a graph that does not encode them. Entity-resolution evidence, independent audits or new observations must be added upstream. The public generator and oracle are synthetic and known-seed, not an external blinded validation set.
