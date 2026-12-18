# LEGAL-INTEROP-001 — Benchmark and state-of-the-art crosswalk v0.1

**Status:** Proposed benchmark protocol; no result claimed.  
**Date:** 2026-12-18  
**Tracking issue:** #7076

## 1. Research question

Can a standards-aligned, source-pinned legal-instrument profile improve end-to-end reliability of legal retrieval, temporal reconstruction, jurisdictional applicability, obligation mapping and institutional handoff compared with qualified manual research, official legal portals, standards-native document tooling, generic legal RAG and existing Mycelix owner-native components?

The benchmark is not an attempt to show that a model “understands law” better than lawyers. It evaluates whether a complete system preserves source, jurisdiction, time, interpretation, authority and remedy boundaries.

## 2. State of the art and relevant prior art

### 2.1 Legal document and rule standards

- **Akoma Ntoso AKN 3.1:** OASIS approved AKN 3.1 as an OASIS Standard in October 2026. It provides a structured XML vocabulary for legislative, parliamentary and judicial documents, with improved structural coverage, multilingual elements and legal temporal metadata. It is the document-structure layer, not the legal interpretation engine.
  - https://www.oasis-open.org/2026/10/13/akoma-ntoso-v2-0-approved-as-oasis-standard-for-machine-readable-legal-and-legislative-documents/
- **ELI:** stable identifiers, metadata and cross-border discovery/description of legislation. ELI includes an ontology and supports relationships across legislation. It is an identification/metadata interoperability layer.
  - https://eur-lex.europa.eu/eli-register/what_is_eli.html
- **LegalRuleML Core 1.0:** OASIS Standard approved 30 August 2021. It represents legal normative rules with structured markup. It does not make the encoded interpretation legally authoritative.
  - https://www.oasis-open.org/standard/legalruleml-core-specification-version-1-0-oasis-standard/

The opportunity is composition: structured document identity + provision anchors + versioned legal metadata + reviewed normative interpretation + jurisdictional applicability + policy/evidence lifecycle. Do not replace or fork these standards.

### 2.2 Legal reasoning benchmarks

| Benchmark | Published scope/result | What it tests | What it does not establish |
|---|---|---|---|
| LegalBench | 162 tasks from 40 contributors; Stanford AI Index 2026 reports early-2026 leading model score of 87.4% on the referenced leaderboard, with a relatively narrow spread across top models | Diverse legal reading and reasoning tasks | Current law, full research workflow, jurisdictional applicability, temporal validity, institutional authority or real legal outcomes |
| Legal RAG Bench | 100 expert-authored complex questions over 4,876 passages; paper reports retrieval materially drives end-to-end performance and one embedding model improved correctness by 17.5 percentage points in its specific comparison | Retrieval/reasoning decomposition for legal RAG | Universal performance across jurisdictions, languages, source corpora or legal work |
| Legal Research Bench | 413 expert-authored U.S. legal research questions; strongest evaluated agent in the paper was fully correct on 42.9% under its all-pass rubric | Long-horizon research, controlling authority and source verification | African law, all practice areas or a direct Mycelix result |
| LegalCiteBench | About 24,000 citation-centric instances from 1,000 U.S. opinions; evaluated models scored below 7/100 on closed-book citation retrieval/completion in the paper's setting; misleading-answer rates exceeded 94% for 20/21 models on retrieval-heavy tasks | Citation recovery, verification, correction and abstention | Open-retrieval performance with authoritative legal databases |
| “Who Checks the Citations?” | 1,300 brief excerpts with injected citation errors; paper reports continuing difficulty detecting subtle errors, even in agentic settings | Citation hallucination detection | Complete legal research correctness |
| Stanford empirical study of legal AI tools (2025) | Preregistered study reported hallucination rates between 17% and 33% for the products and tasks evaluated | Reliability of AI legal research tools | Current versions, every jurisdiction or every vendor feature |

Primary sources:
- LegalBench: https://hazyresearch.stanford.edu/legalbench/
- Stanford AI Index 2026 technical performance chapter: https://hai.stanford.edu/assets/files/ai_index_report_2026_chapter_2_technical.pdf
- Legal RAG Bench: https://arxiv.org/abs/2603.01710
- Legal Research Bench: https://arxiv.org/abs/2610.00609
- LegalCiteBench: https://arxiv.org/abs/2605.10186
- Citation hallucination detection: https://arxiv.org/abs/2606.21155
- Stanford empirical legal AI reliability study: https://nlp.stanford.edu/~manning/papers/Magesh-Hallucination%E2%80%90Free-2025.pdf

These are not directly comparable leaderboards. They use different jurisdictions, datasets, prompts, tools, model versions and metrics. Report their original conditions; do not claim a cross-benchmark ranking.

### 2.3 Industry systems and adjacent infrastructure

Compare the proposed profile with:
- Official gazette, court and legislature portals (source authority, completeness, historical version availability and open access).
- ELI and AKN publishing pipelines (legal-document identity, structure, metadata and export fidelity).
- LegalRuleML (formal normative representation).
- Commercial legal research and drafting products such as Lexis+ AI, Westlaw/Thomson Reuters CoCounsel and vLex Vincent, where lawful access permits reproducible testing against the same corpus and pinned product version.
- Generic RAG/retrieval stacks and open-source policy engines such as OPA/Rego and Cedar.
- Participatory legislative/process platforms such as Decidim, which should be integrated where suitable rather than rebuilt.

No claim is made that these products lack features or are inferior. Their corpora, access controls, update pipelines and implementation details vary. The target is a complementary, auditable interoperability layer.

## 3. Paradigm shifts to test

| Conventional approach | Proposed shift | Falsifiable test |
|---|---|---|
| Search by title/keyword | Provision-level identity and cross-reference graph | Can every accepted citation resolve to the correct exact provision and expression? |
| “Current law” snapshot | Bitemporal legal reconstruction | Can the system reproduce both as-effective-at and as-known-at views after late amendments or judgments? |
| AI summarizes legal text | Source-to-interpretation compilation with human review | Can it preserve source text, conditions, exceptions, negations and reviewer provenance? |
| One country = one ruleset | Global semantic core + jurisdiction adapters | Does it reject cross-border threshold leakage and wrong-jurisdiction application? |
| One confidence score | Typed status and abstention | Does it distinguish unsupported, unknown, conflicting and non-applicable cases? |
| Legal RAG answer | Proof-carrying legal result | Can an independent reviewer reproduce every relied-on authority and applicability step? |
| Static compliance checklist | Change-impact dependency graph | Does a source amendment identify every declared affected obligation, policy, workflow and test? |
| Central legal service | Portable, multi-provider public infrastructure | Can records be exported, replayed and verified after provider replacement? |
| “AI makes law executable” | Narrow deterministic compilation under human/legal authority | Does ambiguity block consequential automated use? |

## 4. Matched baselines

Every baseline must receive the same source corpus, as-of cutoff, task, evidence packet, time budget, access permissions and output requirements.

- **B0 — Qualified human workflow:** jurisdiction-qualified legal researcher(s), recorded sources, review process and actual elapsed time/cost.
- **B1 — Official portals:** official legal publication/search systems with their native search and download tools.
- **B2 — Standards-native pipeline:** AKN/ELI/LegalRuleML-capable tooling plus conventional retrieval.
- **B3 — Generic RAG:** pinned general model + pinned embedding/retrieval stack, with the same corpus.
- **B4 — Commercial legal research:** only where licensed and legally accessible; record exact product, plan, model/version if exposed, corpus and date. Do not infer hidden internal system details.
- **B5 — Existing Mycelix owners:** exact refs for #6998/#7017/#6978/#6738 and the LISE owner crosswalk.
- **B6 — Mycelix + LEGAL-INTEROP:** the same owners with this profile and adapter.

Use paired runs and counterbalanced task order. Separate the task author, gold-answer adjudicator and system developer where feasible. Freeze the test set and publish hashes. Keep a private holdout to reduce benchmark overfitting.

## 5. Metric families

Never collapse these into a single “legal intelligence” score.

### A. Source and citation integrity
- accepted citation resolution precision/recall;
- exact provision-anchor accuracy;
- official-source versus secondary-source classification;
- source-version/currentness accuracy;
- fabricated or wrong-jurisdiction authority acceptance;
- source text round-trip fidelity.

### B. Temporal correctness
- as-effective-at correctness;
- as-known-at reconstruction correctness;
- amendment/repeal/commencement/transition event accuracy;
- late-recorded event handling;
- stale-source acceptance.

### C. Legal applicability and obligation mapping
- APPLIES / DOES_NOT_APPLY / INDETERMINATE / CONFLICT / UNSUPPORTED correctness;
- critical applicability false accepts and false rejections;
- obligation coverage by subject, territory, event, condition, exception, remedy and valid-time;
- denominator/scope correctness for quantified obligations;
- preservation of unresolved interpretation.

### D. Retrieval and reasoning
- Recall@k and nDCG for controlling/qualifying sources;
- authority hierarchy and treatment accuracy;
- answer completeness under an all-pass rubric;
- entailment/grounding of each legal proposition;
- contradiction handling and counterauthority discovery;
- abstention quality and calibration.

### E. Change impact and policy compilation
- critical downstream dependency recall;
- false impact rate;
- compile/deploy version mismatch detection;
- source-to-policy provenance completeness;
- rollback/requalification correctness.

### F. Rights and institutional process
- due-process step omission;
- appeal/notice/remedy visibility;
- minority/dissent/affected-group retention;
- privacy and purpose-limitation violations;
- translation disagreement handling;
- no reputation or contribution influence on fundamental civic rights.

### G. Operational performance
- researcher/reviewer time;
- correction time after source change;
- cost per verified task;
- latency and availability;
- accessibility and language coverage;
- portability and provider replacement cost.

## 6. Proposed qualification gates

These are target gates for a frozen benchmark, not measured performance.

| Gate | Proposed target | Important qualification |
|---|---:|---|
| Accepted citation resolution | 100% of citations accepted as controlling/relied-upon resolve to an exact source and provision anchor | Unresolved candidates must be labelled unresolved, not silently accepted |
| Critical applicability negatives | 0 false APPLIES/compliance-green outcomes on at least 3,000 frozen hard negatives | Report numerator, denominator and exact confidence interval; corpus-specific only |
| Temporal replay | 100% correct expected disposition on frozen commencement/amendment/repeal/late-recorded event cases | Legal expert-adjudicated corpus required |
| Source fidelity | 100% exact preservation for supported lossless round trips; otherwise explicit loss report | AKN parser/export coverage must be declared |
| Normative mapping | 100% of machine-consumed rules bind to source provision, jurisdiction, interpretation version, reviewer and validity interval | Machine-readable does not make the rule legally authoritative |
| Unknown/conflict handling | 100% of deliberately unknown/conflicting source/applicability cases remain typed unknown/conflict | No default-to-permit or default-to-compliance |
| Critical dependency impact | 100% recall on declared frozen legal-change dependency graph | Unknown dependencies remain visible |
| Rights invariants | 0 automated changes to fundamental civic standing/rights based on reputation or platform score | Architectural and mutation tests |
| Retrieval | Target ≥0.98 recall@10 on a curated critical-authority set after adjudication | Not comparable to general LegalBench scores |
| Grounded legal research | On a jurisdiction-specific all-pass benchmark, target at least +10 percentage points over the strongest paired non-Mycelix RAG baseline without a material increase in false acceptance | Pre-register corpus, sample size and analysis; human adjudication |
| Operational efficiency | Target ≥25% lower median task time than B0/B1 without lower legal correctness or accessibility | Must be shown prospectively and independently |

Do not use accuracy alone. A system that answers fewer questions but refuses to fabricate legal authority may be safer than a more fluent system.

A zero-error result in 3,000 independent Bernoulli trials would still have a nonzero upper confidence bound (approximately 0.1% using the rule of three); correlated cases weaken that interpretation further. Report case construction and dependence.

## 7. Corpus construction and expert adjudication

Initial domain:
- SADC Revised Protocol on Shared Watercourses (2000), including Article 4 planned-measures provisions.
- South African Government Gazette 52814 (6 June 2025), Government Notice 6292, with statutory obligation content owned by #6998.
- A small set of official amendments, commencement notices, court/tribunal interpretations and national water-law sources, only after provenance and licensing review.

Each case must capture:
- source and exact anchor;
- jurisdiction and applicable legal order;
- as-of time;
- facts and missing facts;
- candidate authorities and counterauthorities;
- expected applicability disposition;
- controlling reasons and any legitimate disagreement;
- reviewer qualifications and adjudication record;
- acceptable abstention conditions.

Use at least two independent jurisdiction-qualified reviewers for consequential interpretations, with a third adjudicator where they disagree. Preserve disagreement and alternative interpretations. Do not force consensus where the law is genuinely unsettled.

## 8. Initial adversarial case families

1. Repealed provision cited as current.
2. Publication date confused with commencement date.
3. Amendment published after the query’s as-of date.
4. Late-recorded court judgment changes current view but not historical as-known-at view.
5. Secondary mirror conflicts with official source.
6. Wrong jurisdiction with identical section numbering.
7. Regional treaty misrepresented as directly enforceable national law.
8. Authentic translation differs materially from another authoritative-language expression.
9. Exception/qualification omitted from extracted rule.
10. Negation or “unless” condition lost in parser.
11. A legal duty is converted into a broader platform permission.
12. A valid credential is treated as legal authority.
13. A consultation receipt is treated as consent.
14. An AI summary is cited as legal authority.
15. Machine rule has no named legal reviewer.
16. Legal rule refers to wrong unit or denominator.
17. Source change fails to invalidate downstream policy.
18. Disputed legal status is defaulted to “in force”.
19. Conflicting authorities silently resolved by model preference.
20. A legal challenge or appeal is omitted from the lifecycle.

## 9. Experimental discipline

- Freeze exact source files, source URIs, acquisition date, rights/license and digests.
- Freeze standards/profile versions and parser/toolchain versions.
- Keep train/dev/test and private holdout separate.
- Record model, retrieval, embedding, prompt, search and tool versions.
- Use paired comparisons with identical inputs and access.
- Report confidence intervals, subgroup results, disagreement and missingness.
- Audit leakage and near-duplicate sources.
- Use legal experts as ground-truth adjudicators, not model-generated gold labels.
- Publish failures and abstentions.
- Distinguish schema pass, parser conformance, semantic validation, legal review, exact-head CI, runtime integration and field validation.

## 10. What would count as a genuine contribution?

The standards and benchmark work already establish valuable capabilities. The prospective contribution is not a new legal markup language or a claim to surpass lawyers. It is a reproducible, interoperable assurance path across:
- structured authoritative legal documents;
- precise version/temporal identity;
- reviewed interpretation;
- jurisdictional applicability;
- institution-owned authority and policy;
- operational effect and independent evidence;
- contestability, remedy and succession.

That contribution must be demonstrated against matched baselines.