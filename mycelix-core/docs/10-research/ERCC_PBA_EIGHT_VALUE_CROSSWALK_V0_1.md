# ERCC-PBA Eight-Value Institutional Crosswalk v0.1

**Status:** Proposed research crosswalk; not a runtime evaluator, certification, legal opinion, or field result.  
**Parent:** ERCC-PBA-001, Mycelix PR #6960.  
**Integration anchor:** DEAP-DOMAIN-001, Mycelix issue #6942.  
**Source profile blob:** `1729f1c2863d6b2aa941a8ef684c7f8da14c4e3c`.  
**Parent branch head:** `cc575f8313fea14dda7837f353c906c1261d92bf`.  
**Source scenario blob:** `61cb395c3254a78138abe4ff5cf446879f77b456`.

## 1. Purpose

This crosswalk maps eight proposed constitutional-value lenses—**Autonomy, Dignity, Participation, Equity, Transparency, Sustainability, Knowledge, and Solidarity**—onto the existing ERCC Pluralistic Public-Benefit Assurance Profile (ERCC-PBA-001).

It is deliberately an additive semantic projection over the existing profile. It does not create another identity/profile service, evidence store, authority engine, temporal database, audit ledger, impact graph, finance ledger, appeal system, or certification mechanism.

The crosswalk is a practical replacement for the earlier idea of an eight-dimensional *person profile*. These eight values apply to an institution, programme, policy, decision, service, or resource-allocation process. They must never be used to rank an individual's human worth, determine basic rights, or calculate a universal civic score.

## 2. Paradigm shift: from person attributes to institutional obligations

The earlier operational axes mixed unlike things: epistemic claims, energy contribution, node uptime, transactions, civic activity, care, consensus similarity, and specialist competence. A vector containing those values can be useful as a **typed evidence catalogue**, but it is not a coherent measurement of a person and should not be collapsed into a single scalar.

This crosswalk uses a different model:

```text
profile-declared value
  -> scoped institutional obligation
  -> observable indicator / claim
  -> owner-held evidence reference
  -> independent appraisal
  -> finding + uncertainty + contestation
  -> remedy / review
```

A value is a normative commitment, not an empirical measurement. An obligation describes what the institution must do. An indicator makes a proposition observable. Evidence supports or contradicts that proposition. An appraisal states what the evidence warrants. These layers must not be conflated.

The eight values are **profile-declared commitments**, not a claim that this crosswalk defines a universal moral ontology. A jurisdiction, constitution, cooperative or programme must identify which profile and version it has adopted and which rules have legal or binding force.

## 3. Non-negotiable design invariants

1. **No person-level scoring.** The subject of an evaluation is an institution, programme, policy, decision, service or resource allocation—not a person, beneficiary, citizen, donor, worker or AI agent.
2. **No aggregate value score.** Do not calculate an average, weighted sum, leaderboard, tier, rank or composite virtue/impact score across the eight values.
3. **Non-compensation.** A positive result in one value cannot offset a rights or safeguarding violation in another.
4. **Rights before optimization.** Rights floors are constraints on admissible institutional actions, not terms in a utility function that may be traded away.
5. **Unknown remains unknown.** Missing, stale, contradictory, out-of-scope, unauthenticated or incomplete evidence is not a pass and must not be imputed as zero or as success.
6. **N/A is not self-exemption.** `NOT_APPLICABLE` needs a scoped rationale and a separate review reference. It must not be used to evade a known obligation.
7. **Dissent is evidence.** Unresolved objections and competing interpretations remain visible; consensus does not prove truth or legitimacy.
8. **Privacy-preserving transparency.** The institution's authority, rationale, conflicts and outcomes should be inspectable without exposing recipients, complainants, health data, beliefs or other sensitive personal information.
9. **Owner reuse.** Findings reference canonical owner receipts and versions; this profile does not copy upstream records into a second ledger or reinterpret a receipt beyond its claim ceiling.
10. **Remedy is part of assurance.** A detected violation or later evidence correction creates a review/remedy obligation; a dashboard flag alone is not repair.

## 4. The eight value lenses

The machine-readable manifest contains the canonical v0.1 definitions, obligation IDs, source ERCC-PBA sections, evidence semantics, anti-patterns, owner references and bindings to the existing 27 ERCC-PBA synthetic scenarios.

| Value | Institutional question | Main existing ERCC-PBA clauses |
|---|---|---|
| **Autonomy** | Can affected people understand, consent, refuse, withdraw and exit without coercive penalties or loss of unrelated essential access? | 3.1, 3.2, 3.5 |
| **Dignity** | Are equal standing, safeguarding, privacy, non-retaliation and due process protected without ranking human worth? | 3.2, 3.4, 3.5 |
| **Participation** | Is the actual mandate clear and accessible, and are representation, dissent, challenge and decision authority accurately recorded? | 3.3, 3.4 |
| **Equity** | Are distribution, subgroup reach, burdens, barriers and denominators visible without allowing aggregates to hide harm? | 3.1, 3.2, 3.4, 4, 6.2 |
| **Transparency** | Can authorized reviewers reconstruct who decided, under what mandate, on what evidence, with which conflicts, funds and remedies? | 3.3, 3.5, 3.6, 4, 5 |
| **Sustainability** | Are material, ecological, service-continuity and intergenerational consequences measured within explicit physical and temporal boundaries? | 3.7, 4, 6.2 |
| **Knowledge** | Are claims correctly scoped, sourced, current, uncertainty-aware, contestable and correctable? | 4, 5, 6.2 |
| **Solidarity** | Can communities provide care, mutual aid and essential services without coercive reciprocity, donor capture or abandonment? | 3.1, 3.2, 3.4, 3.6, 6.2 |

### 4.1 Autonomy

Autonomy is assessed through the institution's consent, refusal, withdrawal and exit arrangements. It is not inferred from engagement, gratitude, sentiment, transaction activity or willingness to participate. Refusal of optional activity must not silently reduce essential-service access.

### 4.2 Dignity

Dignity is a hard constraint, not an outcome that can be offset by growth or impact. Wealth, stake, contribution, Phi/consciousness, sentiment, popularity, reputation and unrelated credentials cannot multiply a person's basic rights or complaint standing.

### 4.3 Participation

Participation must distinguish **inform**, **consult**, **co-design**, **delegated**, and **binding** mandates. A vote, survey, panel or DAO is not presumed to hold authority merely because it exists. Equal constituent standing and Sybil resistance are separate questions; anti-Sybil mechanisms must not become merit-weighted rights.

### 4.4 Equity

Equity requires explicit unit of analysis, population, denominator, missingness, subgroup definition and privacy controls. A high overall rate does not compensate for a materially harmful subgroup result. If the target denominator or relevant subgroup evidence is unknown, the finding remains unknown or contested.

### 4.5 Transparency

Transparency means traceability to the appropriate audience, not universal public disclosure. Decision bases, mandates, financial restrictions, conflicts, overrides, implementation and remedies should be reconstructible by authorized reviewers. Sensitive recipient data remain access-controlled and minimized.

### 4.6 Sustainability

Sustainability claims must separate modeled, forecast, supplier-asserted, measured and independently observed evidence. Physical boundaries, units, time horizons, displaced burdens, uncertainty and maintenance/continuity obligations must be explicit. A simulation is not field performance.

### 4.7 Knowledge

Knowledge requires claim-class discipline, source lineage, common-cause analysis, method validity, currentness, uncertainty, dissent and correction. A valid signature proves an assertion's provenance under a key policy; it does not prove the assertion true. Multiple copies of one upstream source do not make independent corroboration.

### 4.8 Solidarity

Solidarity is not forced reciprocity. Essential care or assistance must not be conditioned on worship, donation, publicity, unrelated labour, reputation or compulsory participation. Delivery, recipient access, service quality and actual benefit remain distinct claims.

## 5. Existing-owner composition

This crosswalk consumes the existing architecture. It does not create a competing owner for any of these concerns.

| Concern | Existing Mycelix work to reuse | Crosswalk boundary |
|---|---|---|
| Development/evaluation assurance and decision-basis views | #6942 (DEAP-DOMAIN-001) | Profile-specific projection only; no new evidence kernel or graph |
| Equal constituent standing and participation rules | #1190 | Eligibility, voice and decision authority remain separate; no contribution/reputation vote multiplier |
| Constitutional genesis and amendment lineage | #52 | The crosswalk does not mint or amend constitutional authority |
| Decision → authorization → implementation → observation → review | #3117 | Reuse decision lifecycle; do not treat vote/tally as implementation |
| Exact operation and effectuation | #6136 | Reuse owner-native execution authority and outcome/reconciliation semantics |
| Observation provenance and source independence | #6140 | Reuse evidence-kind, independence, coverage and temporal semantics |
| Bitemporal reconstruction and contestability | #6069 | Preserve valid-time and knowledge-time separately |
| Subgroup reach and equity | #5705 | Reuse denominator, subgroup and privacy safeguards |
| Power, dependency, exit and non-domination | #4806 | Preserve multidimensional power observables; no power scalar |
| Socioeconomic rights/resource substrate | #4804 | Rights, resource capacity, authority and instruments remain non-equivalent |

References are ownership pointers, not assertions that every referenced issue is merged or production-qualified. Before an adapter is implemented, the consuming branch must pin exact owner heads, schemas and claim ceilings. Where an owner cannot supply required evidence, the result is a typed gap—not a substitute estimate.

## 6. Finding semantics

An evaluation record contains independent findings by value and obligation. Each finding records:

- the value and obligation IDs;
- disposition: `SATISFIED`, `VIOLATED`, `UNKNOWN`, `CONTESTED`, or `NOT_APPLICABLE`;
- references to upstream evidence receipts (never copied personal records);
- valid time and knowledge time;
- limitations and uncertainty;
- appeal/challenge and remedy references where applicable.

Disposition rules:

- `SATISFIED` and `VIOLATED` require evidence references within the declared scope.
- `UNKNOWN` requires a reason and must not be converted to success by a default.
- `CONTESTED` requires a challenge reference and preserves competing evidence or interpretations.
- `NOT_APPLICABLE` requires a reason and a separate review reference.
- A rights/safeguarding violation is non-compensatory. Another value's satisfaction cannot cancel it.

The schema deliberately has no `score`, `weight`, `rank`, `tier`, `overall_score` or composite-value property. The crosswalk does not itself issue a universal overall pass/fail or certification. A downstream decision owner may impose a narrowly scoped hard gate under its own charter, with explicit appeal and remedy.

## 7. Benchmark plan

### 7.1 Reuse first

The existing ERCC-PBA corpus has 27 synthetic cases. This crosswalk maps all 27 to one primary value lens and zero or more secondary lenses. It adds no duplicate scenario set and does not claim those source scenarios have been executed against a production adapter.

### 7.2 Proposed qualification targets

- 100% of the 27 source scenarios map to exactly one primary lens and at least one valid obligation.
- Zero hard-negative false passes on the frozen rights, coercion, authority, privacy and evidence-scope cases.
- Zero conversion of `UNKNOWN` or `CONTESTED` to `SATISFIED` through missing-value defaults or aggregate score.
- Zero person-subject or person-score records accepted by the evaluation schema.
- Zero non-compensatory rights violations hidden by findings in another value.
- 100% of `NOT_APPLICABLE` findings require rationale and a review reference.
- 100% of accepted findings cite owner references within the declared scope and version.
- 100% deterministic replay for identical frozen manifests, evidence references and evaluation inputs.
- Exact cross-language disposition parity if/when a second implementation is added.

These targets qualify only the declared synthetic corpus and schema. An independently adjudicated held-out set and a permissioned pilot are required before empirical claims.

### 7.3 Matched comparisons

- **B0:** existing ERCC-PBA-001 profile and 27-case source corpus without the eight-value crosswalk.
- **B1:** the same source profile/cases with the eight-value mapping.
- **B2:** a deliberately naïve weighted-score comparator used only as a negative control; it must be shown to conceal at least one seeded hard-rights violation and must never be the normative decision path.
- **B3:** independently adjudicated domain/affected-party review.

Report coverage, hard-negative false-pass, unknown preservation, scope mismatches, reviewer disagreement, adjudication time, privacy exposure and per-value confusion matrices separately. Do not produce a single rank or weighted accuracy score.

## 8. Limitations and next steps

1. The current bindings are proposed classifications of synthetic ERCC-PBA cases; independent review is required.
2. The crosswalk does not settle conflicts among values. Any hierarchy, rights-floor precedence or exception must come from the applicable constitution, jurisdiction and legitimate decision procedure.
3. The crosswalk does not define a universal legal standard for dignity, equity, autonomy or sustainability.
4. No real programme or beneficiary data are included.
5. No runtime adapter, independent oracle panel, formal proof, field pilot or SOTA comparison is claimed.
6. Any future implementation must consume exact owner-native evidence and must preserve owner claim ceilings.

## 9. Files

- `ERCC_PBA_EIGHT_VALUE_CROSSWALK_V0_1.json` — canonical machine-readable value and scenario manifest.
- `ERCC_PBA_EIGHT_VALUE_CROSSWALK_V0_1.schema.json` — Draft 2020-12 manifest schema.
- `ERCC_PBA_EIGHT_VALUE_EVALUATION_V0_1.schema.json` — finding/evaluation record schema.
- `ERCC_PBA_EIGHT_VALUE_EVALUATION_V0_1.example.json` — explicitly synthetic example.
- `validate_crosswalk.py` and `test_validate_crosswalk.py` — local schema and semantic checks.
