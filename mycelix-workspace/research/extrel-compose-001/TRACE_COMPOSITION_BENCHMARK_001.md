# EXTREL-COMPOSE-001 — Partial-order composition trace benchmark

**Version:** 0.1.0  
**Date:** 2026-12-17  
**Status:** synthetic research/evaluation profile; not a canonical event store, Holochain integrity zome, authority engine, legal interpretation or field deployment.

## 1. Paradigm shift: do not invent one global diplomatic timeline

A federation of independent institutions does not naturally produce one globally ordered event log. Governments, communities, recognition services, providers, resource owners and observers have their own histories. Messages arrive late, clocks drift, records are corrected and some events are concurrent.

The composition layer should preserve a **partial order**:

- each owner retains its own sequence;
- explicit cross-owner predecessor references represent known causal dependencies;
- valid time and recorded time remain separate;
- as-known reconstruction uses a vector of owner-local sequence frontiers;
- a frontier must be causally closed;
- concurrent events are not forced into a universal chronological order.

This composes owner-native records. It must not become a second source of truth.

## 2. Standards and industry boundary

### OCEL 2.0

OCEL 2.0 is already a strong object-centric event-log interchange and process-mining standard. It represents events associated with multiple objects, object-to-object relationships and qualified relationships. EXTREL should map owner-native events and objects into OCEL 2.0 where useful, not invent a competing event-log standard.

OCEL provides the event/object/process-mining layer. EXTREL's proposed additional qualification concerns owner-local sequence, explicit cross-owner causality, causal frontier closure, institutional authority references, evidence claim ceilings and as-known reconstruction.

Reference: https://www.ocel-standard.org/

### IETF SCITT — RFC 9943, June 2026

SCITT standardizes interoperable transparency for single-issuer signed statements. Its security considerations explicitly warn that:
- a registered statement proves that an issuer produced it, not that it is accurate; and
- relying parties cannot assume transparency-structure order matches statement issuance order unless the service registration policy advertises that guarantee.

This is directly relevant to diplomacy. A signature or transparency receipt is valuable provenance, but not truth, cross-issuer causal ordering, local recognition, institutional authority or proof of external effect.

Reference: https://www.ietf.org/ietf-ftp/rfc/rfc9943.html (especially §9.1–9.2).

### W3C Verifiable Credentials 2.0

W3C VC Data Model 2.0 is a Recommendation dated 15 May 2025. It defines a claims/issuer/holder/verifier data model and addresses security, privacy, internationalization and accessibility. A valid credential still does not establish local recognition, diplomatic status, a representative's mandate or permission to act.

Reference: https://www.w3.org/TR/2025/REC-vc-data-model-2.0-20250515/

### Holochain

Holochain integrity validation can return valid, invalid or indeterminate. A dependency that cannot be retrieved can produce an indeterminate result; the documentation recommends single- and multi-agent Tryorama tests. The Python replay oracle is not a replacement for DHT integrity enforcement or multi-agent qualification.

Reference: https://developer.holochain.org/build/validation/

## 3. Owner crosswalk

Compose, do not duplicate:

- #6069 — bitemporal reconstruction and contestability.
- #3126 — simultaneous contested evidence and open-world uncertainty.
- #4835 — evaluator/oracle separation and non-self-certifying qualification.
- #6136 — exact operation and effectuation boundary.
- #1607 — partial completion and unknown effects.
- #5695/#5762 — common-cause dependency completeness.
- #6737 — directional, scoped federation agreements.
- #1046/#1047/#1115 — local recognition, cross-border identity and reciprocal-recognition rules.
- #2006/#5999 — affected-group participation and deliberation quality.
- #6113/#6140 — institutional lifecycle and external-effect evidence.
- #6927/#6933/#6948/#6949/#6950/#6951 — Water evidence, watershed authority, transfer accounting, dispute and mutation rules.

The parent issue #6978 remains the composition boundary.

## 4. Trace semantics

Each event has immutable ID, owner stream, owner-local sequence, activity kind, object references, explicit predecessor IDs, valid_at, recorded_at and an owner-specific payload/reference.

The graph adds edges between consecutive events in each owner stream. It does not infer cross-owner causality by sorting timestamps.

A knowledge frontier maps each owner stream to the highest included sequence. The cut is invalid if it includes an event while excluding one of that event's causal predecessors.

A late-recorded revocation may change today's view without erasing what was known before the revocation was recorded. Whether it legally changes a prior action is left to the owner policy and competent review; the profile reports the conflict rather than inventing retroactive legal effect.

The evaluator preserves:
- contested and missing evidence;
- provider reports separately from independent observations;
- shared dependency information;
- sample time separately from ingestion order;
- partial outcome coverage;
- outcome observation separately from causal attribution;
- remedy orders separately from observed remedy completion.

## 5. Synthetic demonstration

The local reference package contains an 18-event synthetic trace across 10 owner streams. It models a shared-watershed pump restoration, exact-term agreement approvals, one-way technical-evidence recognition, consultation and dissent, a provider report, a shared-dependency observer, out-of-order sample ingestion, partial outcomes, a grievance/remedy order and a late-recorded mandate revocation.

Key replay results:
- the earlier owner-frontier view contains 17 events; the current view contains 18;
- the later-recorded revocation is known in the current view and has an effective time preceding the operation attempt, so the output requires owner-policy review;
- consultation plus collective dissent is not consent;
- provider and observer share an operator dependency, so their reports are not independent;
- sample-time ordering differs from ingestion/owner-sequence ordering;
- outcome coverage is partial and causality is not established;
- remedy order exists, but completion is not observed.

These are synthetic reference outputs only.

## 6. Local benchmark observations

### Ordering baselines

On the 18-event / 10-owner fixture there are 11 explicit cross-owner dependencies and 9 same-owner dependencies. Across 200 deterministic per-owner clock-skew schedules spanning ±12 hours:

| Representation | Result |
|---|---|
| Global timestamp sort | Mean 4.05% of declared cross-owner dependencies inverted; p95 and worst sweep 9.09% |
| Owner-local sequence only | Captures 9/20 declared dependencies (45%); leaves 11 cross-owner dependencies unresolved |
| Owner sequences + explicit partial order | 0 declared-edge violations in a valid topological replay |

The zero result is conditional on the declared graph. It does not prove that every real-world dependency was inventoried.

### Structural scale microbenchmark

Five-run medians on Python 3.13.5 / Linux 6.18.64 x86-64, 10 synthetic owner streams (rerun 17 December 2026):

| Events | Validation | Topological ordering | Peak traced allocation |
|---:|---:|---:|---:|
| 10 | 0.041 ms | 0.028 ms | 4.4 KB |
| 100 | 0.309 ms | 0.255 ms | 35.4 KB |
| 1,000 | 3.040 ms | 2.582 ms | 317 KB |
| 10,000 | 32.711 ms | 65.741 ms | 3.52 MB |
| 100,000 | 601.680 ms | 770.337 ms | 41.60 MB |

These are host/interpreter/generator-specific structural microbenchmarks. They exclude network retrieval, signatures, DHT validation, storage, cryptographic proofs, OCEL conversion and human review. They are not vendor or SOTA comparisons.

## 7. Proposed acceptance targets

- 100% detection of owner-local sequence gaps and duplicates in the frozen corpus.
- 100% detection of missing predecessor references and causal cycles.
- 100% rejection of non-causally-closed frontiers.
- 0 cross-owner orderings inferred solely from wall-clock timestamps.
- 0 provider acknowledgements promoted to independent observations.
- 0 missing or contested evidence coerced to positive.
- 100% replay invariance over 100 event-array shuffles for the fixed fixture.
- report event count, edge count, owner-stream count, frontier width, validation latency, memory and topological-count cap separately.

For genuine SOTA comparison, preregister identical traces and fault schedules for (B0) globally timestamp-sorted audit logs, (B1) OCEL 2.0 object-centric process reconstruction, (B2) owner-local sequence only, and (B3) owner sequences plus explicit partial order and bitemporal vector cuts. Use independent evaluators and report false causal order, missed dependency, historical reconstruction, contest-preservation, privacy leakage, latency, storage and operator burden separately.

## 8. Limitations

- The Python oracle and tests are a reference implementation, not an independent external evaluator.
- The 18-event graph has at least one million linear extensions; the counter saturates at its configured cap.
- Synthetic owner references are not authenticated artifacts or signatures.
- No Holochain multi-agent, distributed-consensus, cryptographic or formal TLA+/Apalache run is claimed.
- No field, legal, diplomatic, humanitarian or outcome-effectiveness claim is made.

## References

- OCEL 2.0: https://www.ocel-standard.org/
- IETF RFC 9943 SCITT Architecture (June 2026): https://www.ietf.org/ietf-ftp/rfc/rfc9943.html
- W3C Verifiable Credentials Data Model 2.0: https://www.w3.org/TR/2025/REC-vc-data-model-2.0-20250515/
- Holochain validation guidance: https://developer.holochain.org/build/validation/
- World Bank IEG ESF evaluation (19 August 2026): https://ieg.worldbankgroup.org/evaluations/implementing-world-banks-environmental-and-social-framework
