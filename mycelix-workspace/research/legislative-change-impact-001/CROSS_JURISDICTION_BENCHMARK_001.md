# LCI-001 — cross-jurisdiction impact-trace benchmark v0.1

**Tracking:** [#7091](https://github.com/Luminous-Dynamics/mycelix/issues/7091)  
**PR:** [#7092](https://github.com/Luminous-Dynamics/mycelix/pull/7092)  
**Composes:** [LEGAL-IMPACT-EVAL-001 #7089 / PR #7090](https://github.com/Luminous-Dynamics/mycelix/pull/7090), [LEGAL-TEMPORAL-INTEROP-001 #7080 / PR #7081](https://github.com/Luminous-Dynamics/mycelix/pull/7081), [DEAP #6942](https://github.com/Luminous-Dynamics/mycelix/issues/6942), [IPB-S16 #7054](https://github.com/Luminous-Dynamics/mycelix/issues/7054).

## 1. Why this increment exists

The sibling LEGAL-IMPACT-EVAL-001 package (#7089/#7090) already owns the legal-to-domain-model scenario manifest, forecast/observation contract, schema, validator and 20 synthetic scenario cases. LCI-001 does **not** duplicate those artifacts or create another scenario engine.

This increment qualifies the missing cross-jurisdiction layer: whether a declared legal-source change can be traced through a finite, jurisdiction-bound institutional dependency graph while preserving source-history, owner coverage, metric definitions, evidence independence, distributional outcomes and the difference between forecast and observation.

The unit of evaluation is a **change-impact trace episode**, not a legal memo and not a generic model forecast.

## 2. Real source-history anchors (metadata only; not legal interpretations)

### South Africa — National Water Act 36 of 1998

The South African Government's legislation page records distinct commencement dates for different provisions: 1 October 1998 for broad groups, 1 January 1999 for sections 33(1)–(3), and 1 October 1999 for specified sections including 33(4), 37–38, 40–42, 56–60 and 163(1). It also lists amendment history. The benchmark uses this only as a source-history and temporal-granularity test; it does not determine the current status or applicability of any provision in a real matter.

Official source: https://www.gov.za/documents/national-water-act

### Namibia — Water Resources Management Act 11 of 2013

NamibLII's instrument record identifies assent on 2 December 2013 and publication in Gazette 5367 on 19 December 2013. It records commencement on 29 August 2023 by Government Notice 268 of 2023, published in Gazette 8187. Section 134(1) makes commencement dependent on a Ministerial Gazette notice and section 134(2) permits different commencement dates for different provisions. The Gazette notice says the Act comes into operation on publication of that notice. These are unusually useful test vectors for distinguishing assent, publication, commencement, provision-level temporal semantics and institutional implementation.

Sources:
- https://namiblii.org/akn/na/act/2013/11/eng%402013-12-19
- https://namiblii.org/en/akn/na/act/gn/2023/268/eng%402023-08-29
- https://www.lac.org.na/laws/2023/8187.pdf
- https://www.lac.org.na/laws/annoSTAT/Water%20Resources%20Management%20Act%2011%20of%202013.pdf

**Source-quality boundary:** these public metadata pages and Gazette copies support the historical metadata anchors above. They do not replace official source verification, legal review of the exact provision, amendments/consolidations research, or advice on current applicability. The benchmark must pin the exact downloaded manifestation and digest before any real-instrument episode is admitted.

## 3. Dataset

The companion CSV contains 24 deterministic scenario definitions:
- 12 ZA cases;
- 8 Namibia cases;
- 4 cross-jurisdiction / shared-basin cases.

All institutional dependency receipts, profile IDs, observation values and expected dispositions are synthetic. The real-world legal source anchors are metadata-only. No real municipal performance data, real legal obligation interpretation, or measured policy outcome is included.

Disposition meanings:
- TRACE_COMPLETE — all dependencies in the explicitly frozen benchmark scope are accounted for; never global completeness.
- REVIEW_REQUIRED — a material interpretation, source-history, authority, measurement or expert-review question remains.
- INDETERMINATE — a critical input or owner coverage is unknown or incomplete.
- REJECTED — a hard jurisdiction, digest, identity or declared-scope integrity failure exists.
- FORECAST_ONLY — a conditional model forecast exists without implementation/outcome evidence.
- OBSERVED_NOT_CAUSAL — a measured outcome exists, but causal attribution is not established.

## 4. Cross-jurisdiction design

Do not equate a shared semantic vocabulary with shared law. Use common service dimensions only as a comparison layer; jurisdiction adapters retain distinct:
- source identifiers and official publication systems;
- assent, publication, commencement, amendment, repeal and transitional events;
- competent authorities and review status;
- legal provision identity and interpretation;
- obligation thresholds, exemptions, units and population definitions;
- implementation actors, reporting regimes and remedies.

The initial pair is ZA ↔ NA. Namibia is a strong portability test because its Act's publication and commencement are separated by nearly a decade. South Africa is a strong temporal-granularity test because the official source records phased commencement for different provisions. Neither is treated as a proxy for the other.

Multilingual qualification is a later extension, not something to fabricate: the initial two instrument anchors are English expressions. Add another language only when an authoritative expression and its translation/relationship metadata can be sourced and independently reviewed. Keep original expressions, translations, translation permissions and semantic-loss receipts separate.

## 5. Evaluation protocol

Compare five arms under identical frozen source snapshots, graph scope, owner inventory, facts and resource budgets:
1. static document diff;
2. generic RAG summary;
3. graph reachability without jurisdiction/time/coverage semantics;
4. manual owner review;
5. composed Mycelix owner receipts and LCI trace projection.

Adjudicate dependency edges separately from legal interpretations. At least two qualified legal reviewers adjudicate source lifecycle and provision interpretation; independent domain reviewers adjudicate institutional dependency and measurement claims. Preserve disagreement as CONFLICT rather than forcing consensus.

Split holdouts by whole jurisdiction, instrument family, publisher, amendment/commencement mechanism, institution and time period. Do not randomly split provisions from the same Act across train/test. Keep a hidden challenge set for phased commencement, late-recorded events, cross-jurisdiction profile reuse, shared-source capture and denominator manipulation.

## 6. Metrics — separate scorecards, no aggregate pass

**Authority and temporal integrity**
- exact manifestation/provision/jurisdiction binding;
- publication/assent/commencement event distinction;
- historical known-at replay invariance;
- unsupported legal-positive promotions (target: zero).

**Dependency and coverage**
- critical dependency recall and precision within independently frozen finite scope;
- missing-owner detection and coverage preservation;
- false-impact rate for unrelated or wrong-jurisdiction dependencies;
- owner requalification recall after material changes.

**Measurement integrity**
- numerator/denominator, population, geography, sampling frame, time window, instrument calibration and metric-definition drift detection;
- common-cause/source-lineage detection;
- missing-not-at-random and selective disclosure sensitivity;
- subgroup and worst-decile coverage.

**Forecast and outcomes**
- Brier/log score where suitable, calibration slope/intercept, 50/80/90/95% interval coverage and sharpness;
- horizon- and jurisdiction-specific errors;
- forecast-to-intervention-to-observation lineage completeness;
- causal claims scored only against preregistered estimands and identification assumptions.

**Rights and contestability**
- non-compensatory floor violation detection;
- subgroup harm and displacement coverage;
- appeal/correction access, resolution time and decision-basis replay.

**Operational**
- p50/p95 runtime, memory, owner calls, reviewer time, abstention rate and false holds.

A benchmark may not average away a critical legal integrity failure or subgroup rights-floor regression with a better mean KPI.

## 7. Prospective qualification targets (not achieved)

- 100% exact source/provision/jurisdiction binding on accepted traces.
- 100% recall of critical dependencies in the finite adjudicated graph; report precision and review burden separately.
- Zero silent promotions of UNKNOWN, PARTIAL, CONFLICT or NOT_RUN into TRACE_COMPLETE.
- Zero false claims that publication establishes commencement or that a shared basin merges national legal authority.
- 100% historical replay invariance for frozen as-known-at cases.
- Zero forecast-to-observation relabeling; every transition has a distinct receipt and timestamp.
- 100% detection of seeded denominator/sampling-frame/common-source manipulation in the finite mutation suite.
- Zero aggregate-score masking of a seeded subgroup rights-floor breach.
- For real observations only: report calibration with confidence intervals and subgroup coverage; do not set a universal accuracy target before establishing sample size, outcome quality and measurement invariance.

These targets qualify a bounded benchmark. They do not imply production performance or prove legal correctness.

## 8. Owner boundaries

- #7089/#7090 owns the legal-change scenario contract, forecast/observation schema and scenario validator.
- #7076/#7080 owns legal source/provision identity and temporal handoff.
- #6069 owns bitemporal reconstruction; #6219 owns targeted invalidation/requalification.
- #6140 owns provenance, source coverage and independence evidence.
- #6998/#7017/#7018 own South African obligation semantics and shared service dimensions / jurisdiction adapters.
- #6942 owns evaluation and causal/rights-aware decision-basis composition.
- #7054 owns strategic evidence production, endogenous measurement and observability.
- #6813/#6820 own finite game/mechanism validation.
- #5999 owns deliberation, dissent and participation evidence.

LCI-001 owns only the cross-jurisdiction trace corpus, benchmark protocol, declared dependency-scope comparison and claim ceilings. No new legal engine, temporal database, provenance ledger, causal engine, simulator or optimizer.

## 9. Nonclaims

A synthetic trace PASS establishes only that the named scenario's declared references and routing invariants are internally consistent. It does not establish that a law applies, an institution implemented it, a forecast is accurate, an outcome was caused by a legal change, a service improved, or an institution is legitimate.
