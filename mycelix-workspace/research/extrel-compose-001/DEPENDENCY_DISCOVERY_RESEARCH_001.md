# EXTREL dependency discovery 0.2.0 — beyond declared provenance

## Paradigm shift

Keep three tasks distinct: provenance recording, dependency discovery/entity resolution, and evidential evaluation. Graph intersection can identify declared overlap; it cannot find a common cause omitted from the graph or repair an incorrect identity merge. A separate evaluator must not turn graph absence into an independence claim.

## Oracle-separated synthetic benchmark

`benchmark_dependency_blind_001.py` generates 800 seeded mixed adversarial cases plus two pairs of observationally equivalent worlds: 804 cases / 4,020 axis checks. Each prediction is produced from the observed dependency graph alone; latent truth is stored separately and read only by the scorer. The public deterministic generator and oracle make this reproducible, but it is not an independent blind trial.

The default engine requires an external review-digest binding before it returns `no_declared_shared_dependency_in_reviewed_scope`. Metadata fields alone produce `unverified_complete_claim`. The digest binds the external attestation to the exact reviewed graph snapshot and manifest metadata; it does not authenticate the verifier or prove that all sources were discovered.

## Results

| Metric | Result |
|---|---:|
| Cases / axis checks | 804 / 4,020 |
| Visible shared dependencies detected | 802 / 802 (100%) |
| Hidden common causes detected from graph alone | 0 / 378 (0%) |
| Hidden common causes abstained | 378 / 378 (100%) |
| False complete-review claims cleared without trusted context | 0 / 105 (0%) |
| False declared overlap due to injected identifier collisions | 48 / 2,840 true-negative axes (1.69%) |
| Known overlap retained under incomplete inventory | 346 / 346 (100%) |
| Predictor median / p95 latency | 0.142 ms / 0.475 ms (local host, single-process) |

The twin pairs have identical observed inputs and opposite hidden truth; their predictions are identical. This is a non-identifiability witness, not a graph-algorithm bug. Additional independent observations or entity-resolution evidence are needed.

## Industry and research comparison

- **W3C PROV-O / PROV-DM / PROV-CONSTRAINTS** already define the generic entities/activities/agents model, derivation, responsibility, and consistency/ordering constraints. EXTREL should map to PROV rather than fork its vocabulary.
- **OCEL 2.0** provides object-centric event logs, relationships and time-dependent object attributes, and exchange formats. EXTREL should use it as an event-history interchange where useful; the extension is the diplomatic/assurance meaning and owner authorization boundary, not a competing event-log format.
- **SLSA provenance v1.2 and in-toto** provide established signed software-supply-chain attestation patterns and tiered completeness/authenticity/accuracy requirements. EXTREL should reuse attestation envelopes and verification policies, while recognizing that software build lineage is narrower than physical measurement, chain of custody or governance.
- **IETF RFC 9943 / SCITT** addresses transparency of issuer-signed statements. A transparent receipt can show that a statement was registered; it is not proof that its contents are true. EXTREL needs both traceability and an explicit claim/evidence review path.
- **Forensic common-source frameworks** use competing propositions, population assumptions and Bayesian networks to evaluate dependence among observations. EXTREL must not substitute a graph intersection score for a likelihood ratio or evidential weight.

These are adjacent layers, not head-to-head substitutes. The fair benchmark is matched workloads: schema/round-trip conformance, bitemporal replay, dependency-graph consistency, entity-resolution precision/recall with abstention, review completeness audit miss-rate, hidden-cause recovery when additional independent discovery evidence is supplied, and end-to-end latency/storage/signature costs.

## Proposed qualification targets

1. 100% detection of explicitly represented shared dependencies across all typed axes.
2. 0 clear-scope conclusions from unverified, incomplete, disputed, digest-mismatched or unresolved review records.
3. 100% rejection of digest replay after relevant graph or manifest mutation.
4. 100% detection of known alias/identity collisions in a frozen adjudicated corpus, with explicit abstention for uncertain matches.
5. At least 95% recall for *recoverable* hidden common causes when independent discovery evidence is present in the input; publish precision/recall by axis and source type.
6. At most 1% false entity merges on a held-out adjudicated corpus, while maintaining at least 95% recall and calibrated abstention.
7. At least 99% detection of deliberately false completeness attestations in independently adjudicated scope audits.
8. If probabilistic evidence models are introduced: calibration, Brier score, log loss and proposition-specific evaluation against domain-expert labels.

Targets 4–8 are proposed; the current synthetic benchmark does not demonstrate them. The generator seed and labels are public, so this is not independent qualification. A production benchmark requires an external sealed set, domain reviewers, pre-registered sampling and reported confidence intervals.

## Performance position

Current measurements are Python reference-implementation microbenchmarks on one host, not vendor/SOTA comparisons. The graph-intersection engine has a narrow role. A Rust implementation target could be 1M dependency nodes / 5M edges, p95 validation under 10 seconds and under 2 GiB memory on a documented workstation, but these are proposed engineering targets. Do not claim superiority until the same fixture generators, graph shapes, hardware, versions, semantics and trust operations are compared with PROV validation, OCEL tooling, SLSA verification and relevant property-graph engines.

## Claim ceiling

No output establishes statistical independence, source reliability, evidence weight, truth, legal recognition, authority, causal attribution or field effectiveness. Everything in this benchmark is synthetic. The trust-context mapping is an integration boundary; a production adapter must derive it from an authenticated verifier, not caller-controlled input.
