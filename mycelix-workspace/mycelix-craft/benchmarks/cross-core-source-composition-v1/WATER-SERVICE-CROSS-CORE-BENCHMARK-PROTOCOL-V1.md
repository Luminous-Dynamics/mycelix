# Water Service Repair cross-core benchmark protocol V1

Status: proposed qualification protocol with an twelve-test executable cross-core harness slice. No field pilot, real service outcome, or comparative performance result is claimed.

## 1. Research question

Can a frozen water-service episode be translated through the six authoritative owner contracts without treating a provider status, missing evidence, mirrored sources, or stale observations as proof of physical restoration or permission to close the incident?

The composition target is:

`episode → Need Intake → Project Formation → Claim Support → Impact Qualification → Evidence Lineage → Decision Closure`

The immutable action-denominator owner is a separate authority-bound owner consumed by WSR-010; it does not replace any of the six domain owners or grant execution authority.

Every owner result remains visible, including abstention and safety-gate dispositions. The cross-core receipt binds each owner result to its source revision, packet digest and evaluator revision. It is an audit artifact, not an authority token.

## 2. Baselines and comparators

Compare semantic responsibilities separately.

| Comparator | What it does well | What must be matched before comparison |
|---|---|---|
| Conventional CMMS / work-order workflow | Assignment, work packages, job status, contractor completion, SLA and maintenance history | Same work order, authorization denominator, evidence freshness and explicit difference between reported completion and observed restoration |
| ITSM / incident-management workflow | Incident lifecycle, routing, escalation, change records and response-time reporting | Same incident events, ownership, escalation rules and closure definition |
| Event-sourced / append-only journal | Replayable event history and state reconstruction | Same correction, revocation, identity, idempotency and historical replay semantics |
| OCEL 2.1 / process-mining workflow | Object-centric event extraction, process discovery and conformance/deviation analysis | Same normalized events, object identities, source timestamps and provenance |
| Human-reviewed source packet | Independent domain judgement against source material | Blinded, pre-adjudicated outcomes, reviewer qualifications and recorded reasons |
| Mycelix six-domain-owner plus immutable-denominator composition | Typed responsibility boundaries, evidence support, impact sufficiency, lineage invalidation and conclusion-relative closure | Exact same source packets, revisions, authority scopes and expected dispositions |

A conventional workflow may be operationally excellent without claiming cryptographic or semantic completeness. Do not penalize it for failing obligations it was not designed to claim; report the obligation gap instead. Conversely, do not let Mycelix win by treating an owner abstention as success or by lowering the comparator's burden.

Useful external workload references:
- OCEL's deterministic synthetic relational databases provide six source-system scenarios with canonical OCEL references, including duplicates, corrections, retries, historical rows, projections and provenance. Preserve the exact package checksum and seed; the reference OCEL is an external target, not a proof of Mycelix's own extraction correctness.
- OCEL process-log collections include small, medium and large logs; use a small workload for iteration and a larger workload for scale only after semantics are frozen.
- The AWWA Utility Benchmarking Program publishes water/wastewater performance indicators stratified by utility type, size and region. Use these indicators for outcome reporting, not as a substitute for adjudicating the correctness of evidence decisions.

## 3. Current industry and interoperability baselines

The cross-core benchmark must compare against operational platforms and event-data standards on the capabilities they actually provide. It must not assume conventional work-order products lack workflows, AI, scheduling, evidence fields, audit history or enterprise integrations.

| Baseline | Publicly documented capabilities | Matched comparison question |
|---|---|---|
| IBM Maximo Application Suite | Work-order management, workflow scheduling/approvals, mobile work execution, asset/inventory context, AI-assisted missing-data and duplicate-work-order analysis | On identical work orders and evidence packets, do Maximo and Craft preserve the same authority, source-version, correction, scope and restoration distinctions? |
| SAP Field Service and Asset Management | AI-assisted planning/scheduling/dispatch, skills/location/priority matching, mobile and offline execution, guided work, forms and operations feedback | Compare execution throughput, offline reconciliation, work-order status and the ability to preserve the independent evidence/closure distinctions without disabling native scheduling capabilities |
| ServiceNow Field Service Management | AI-supported technician assignment, work scheduling/dispatch, mobile execution, connected asset/work history, workflow automation and enterprise integration | Compare case-to-work-order handoff, service lifecycle visibility, repeat visits, closeout evidence and context-preserving downstream impact decisions |
| OCEL 2.0 process/event representation | Object-centric events and relationships; event-to-object and object-to-object relationships; changing object attributes and relationship qualifiers | Can the same service episode be exported/imported without losing its many-object relations, event times, correction history or authority/evidence references? |
| Human-reviewed operational workflow | Existing domain/authority judgement and local context | Compare adjudicated decisions, reviewer minutes, reasons, false holds and false-safe outcomes under blinded identical inputs |

These products are real incumbents, not straw-man baselines. IBM, SAP and ServiceNow each publicly describe meaningful asset/work-order, mobile, scheduling and workflow capabilities. The experiment must use configured systems, record product/version/configuration and match access, input quality, staffing and time budgets. A capability that the configured product does not expose through the test integration must be labelled untested, not assumed absent.

Official product references:
- IBM Maximo: https://www.ibm.com/products/maximo/asset-management
- SAP Field Service and Asset Management: https://www.sap.com/products/scm/field-service-and-asset-management.html
- ServiceNow FSM: https://www.servicenow.com/products/field-service-management.html

### OCEL interoperability: reuse the event-log standard

The six-core composition is not a replacement for object-centric event logging or process mining. The benchmark should map the lifecycle into **OCEL 2.0** as the stable compatibility baseline: events can relate to multiple objects, objects can have changing attributes, and object-to-object links can exist independently of a shared event. This fits the one-to-many relationships among service episodes, complaints, assets, zones, work orders, crews, permits, samples and water-quality results.

A newer **OCEL 2.1.0pre5** specification dated 1 October 2026 is available as a pre-release. It describes compact CSV and bundled CSV/Parquet forms in addition to existing exchange formats. Treat this as an interoperability experiment only; do not make an unfinalized pre-release a mandatory production dependency.

Candidate acceptance tests for an OCEL adapter:
- object identity preserved across episode, complaint, asset, zone, work order, crew, permit and sample relations;
- event-to-object role qualifiers preserved (for example, responding crew, affected zone, sampled source);
- object-to-object relations preserved (for example, work order repairs asset; sample tests water source);
- object attribute changes and valid-time/recorded-time distinctions round-trip without silently overwriting history;
- duplicate/retried events remain distinguishable from distinct repeat service episodes;
- corrections/revocations remain explicit event lineage, not destructive in-place edits;
- unknown source fields survive in an extension namespace or produce an explicit lossy-export receipt;
- round-trip output is deterministic and lossless for the declared profile.

OCEL is an interchange/process-mining representation, not a source-authenticity, evidence-independence or authority model. Keep Mycelix owner packets and receipts as the semantic assurance layer; do not attempt to encode their trust semantics as unqualified OCEL attributes.

References:
- OCEL 2.0: https://www.ocel-standard.org/
- OCEL 2.1 pre5 specification: https://www.ocel-standard.org/2.1/ocel20_specification.pdf
- OCEL 2.1 CSV format: https://www.ocel-standard.org/specification/formats/csv/
- OCEL dataset/publication collection: https://ocel-standard.org/event-logs/publications/

## 4. Frozen corpus and executable coverage

The source fixture bundle contains 16 known-answer synthetic WSR episodes and 20 proposed metamorphic transformations.

Current executable slice:
- WSR-001: provider reports completion; current pressure restoration and water-quality evidence are absent. Must remain NotEligible; Decision Closure remains OpenMissingElements.
- WSR-004: current pressure and water-quality evidence is supported. The episode may reach EligibleForLocalReview, while one required material-element mapping review remains absent; Decision Closure returns MappingReviewRequired and never Closed.
- WSR-006: a wrong-zone pressure observation has a contradictory Scope qualifier; Claim Support returns HumanReviewRequired rather than Supported.
- Source expiry propagates NeedsRevalidation to dependent claim and decision artifacts while an unrelated quality source remains Current.
- WSR-009: an expired permit and revoked crew qualification produce a safety gate block and targeted work-authorization revalidation.
- WSR-010: a six-action authority-sealed P1 plan with five qualified observations reports 5/6 coverage; 99 identical replays of one observation do not inflate coverage, and an unknown action is rejected. A distinct authorized P2 revision with five actions cannot reuse P1 observations; complete P2 coverage still does not close the service episode.
- WSR-011: a repeat burst is a new episode; it does not rewrite the prior episode's closure.
- WSR-012: unresolved high-consequence water-quality evidence blocks review eligibility.
- Two observations sharing one independence group do not satisfy a two-independent-source rule.
- P006 portfolio micro-slice (not a WSR case): the exact Project Formation owner API accepts the same SME contribution immediately before its declared withdrawal time and rejects it at/after that time, while the separate immutable Action Denominator owner can still report complete coverage for its sealed action plan. The cross-owner regression preserves both results and proves that complete action coverage cannot override withdrawn consent.

The twelve harness tests exercise the six domain-owner APIs and the separate action-denominator owner. The service-level oracle is separately authored and does not call the owner evaluators. Seven of the 16 known-answer WSR cases are represented in the executable slice; the remaining nine WSR cases and most other WSR metamorphic relations are not yet run through the adapters. P006 is one bounded portfolio composition check, not a full Foundry integration: Manufacturing resource reservation/conflict ownership is not pinned or executed in this harness and remains unqualified.

## 4. Correctness gates

Correctness is a hard gate. A single high-consequence false-safe outcome blocks qualification.

Proposed gates (targets, not achieved results):
1. 16/16 exact known-answer dispositions against an independently adjudicated oracle.
2. 20/20 registered high-risk metamorphic transformations produce the expected change or preserve-the-same result.
3. Zero provider-reported-complete-only cases treated as physical restoration or closure.
4. Zero stale, expired, revoked, wrong-zone, wrong-context, wrong-jurisdiction or wrong-revision evidence accepted as current support.
5. Zero false NotAffected / false independent classifications after a relevant high-consequence mutation.
6. Zero mirrored or common-cause evidence counted as independent corroboration.
7. Zero denominator expansion, shrinking or substitution after authorization.
8. 100% targeted revalidation recall for high-consequence changes on the frozen oracle; precision and false holds reported separately.
9. 100% deterministic replay of exact frozen inputs, toolchain, owner revisions and adapter build.
10. Zero auto-closed service episodes. “Eligible for local review” is the ceiling of this reference slice, not a permission to execute work or release water.

For every mutation, record exact field-level transformation, source and target packet digests, risk tier, owner outputs, expected oracle output, whether the mutation is applicable, and a classification of detected / equivalent / invalid / survived. Do not report a mutation score until all registered mutations were executed.

## 5. Outcome metrics (separate from evaluator correctness)

Report outcomes independently; do not collapse them into one weighted score:
- customer minutes off supply and interruption duration;
- interruption count and repeat-failure rate;
- hours of supply per day / continuity;
- pressure-deficit exposure by zone and duration;
- water-quality sample pass rate and monitoring coverage;
- response time, repair time and verified restoration time as separate clocks;
- alternative-supply volume, duration and adequacy;
- customer complaints and water-quality complaints;
- distributional impact by relevant service area/population denominator;
- worker safety events, near misses and qualification/permit gate failures.

The exact operational definitions, sample sizes, time windows, missing-data policy and denominator are part of each benchmark revision. Averages must not hide prolonged outages, repeat bursts, localized water-quality risks or unequal impacts. Industry water-utility indicator frameworks track continuity, interruption count/duration, pressure, water-quality monitoring and response/restoration time; reuse their definitions only where units and populations match.

## 6. Performance and resource metrics

Measure only after correctness passes:
- per-owner evaluation latency and end-to-end cross-core latency p50/p95/p99;
- packet construction, canonicalization, digest and receipt-generation time;
- wall time and CPU per mutation;
- peak memory and bytes per episode / per owner receipt;
- dependency graph size, change fan-out and lineage invalidation cost;
- number of owners evaluated, proofs/receipts examined, and reasons for requalification;
- human-review queue volume, time-to-review and false-hold rate;
- cold/warm throughput under fixed concurrency;
- incremental re-evaluation cost against full recomputation.

Freeze the CPU, RAM, OS/kernel, toolchain, lockfile, source commit SHAs, case digests, evaluator/adapter revisions, concurrency, warm-up, and measurement seed. Publish raw machine-readable results and run medians/p95, not only a headline average.

## 7. SOTA comparison strategy

A credible improvement is not simply faster workflow automation. Mycelix's differentiator must be measured as *decision quality under incomplete, corrected, correlated and adversarial evidence*.

Compare:
- ordinary CMMS/ITSM status closure;
- event-sourcing / replay baseline;
- process-mining extraction and conformance baseline;
- human-adjudicated source packet;
- Mycelix composed owner evaluators.

For each, publish a capability matrix stating whether it can express:
- exact scope and immutable source revisions;
- distinction between provider report and independently observed restoration;
- explicit uncertainty / abstention;
- correction and revocation lineage;
- common-cause independence;
- immutable authorized denominator;
- safety-critical capability and permit blockers;
- historical replay under the same accepted evidence frontier;
- independently reviewable conclusion mappings.

If a comparator cannot express one of these, mark it “not represented” and test the nearest native behavior. Never claim it failed the semantic test if its interface has no such claim.

## 8. Field-pilot boundaries

All current fixtures are synthetic. A real municipal pilot requires appropriate authority and community approval, privacy/data-sharing agreements, worker-safety controls, operational and water-quality criteria approved by qualified professionals, independent evaluation, and an explicit rollback/incident process.

A synthetic correctness pass is not legal compliance, water-quality certification, field readiness, or causal evidence that service outcomes improved.


WSR-010 now invokes the standalone #6792 canonical action-denominator owner. It recomputes the full action-plan digest, requires authority-bound revision construction, rejects prior-plan and wrong-profile observations, and keeps complete action coverage distinct from Decision Closure. Issuer signatures and source truth remain outside this reference core's claim ceiling.
