# LEX VLI — Research RFC: Epistemic Certificates and Independent Formal Models

**Status:** Research proposal / implementation plan  
**Date:** 2026-12-18  
**Scope:** Legal information infrastructure; not legal advice and not an autonomous adjudication system  
**Predecessor:** LEX VLI 7.0 procedural lifecycle and treaty conformance work

## Executive thesis

LEX should not compete with legal AI vendors primarily by writing more persuasive answers. It should compete by making legal claims **inspectable, replayable, challengeable, and procedurally safe**.

The core unit should become a *claim certificate*: a typed, versioned object that records the proposition, jurisdiction, legal-time interval, knowledge-time cutoff, authority chain, exact source spans, supporting and contradicting evidence, assumptions, completeness requirements, reviewer dispositions, and explicit reasons for abstention. A natural-language answer is a view over these certificates, not the system's source of truth.

A second shift is to treat every high-consequence procedure as a state machine with an independently authored formal model. The production verifier, a reference model, and a model checker should be separate artifacts. Agreement is evidence of implementation consistency, not proof that the legal interpretation is correct.

A third shift is to make *unknown* a first-class, typed result. Incomplete inventories, unresolved source conflicts, missing facts, temporal ambiguity, and unreviewed legal interpretations must not collapse into a low confidence score or a plausible answer.

## Why this direction is timely

The December 17, 2026 Vals Legal Research Bench v2 snapshot reports 63.94% strict all-pass for its leading model. The benchmark is US-law, agentic research, and its strict score requires every rubric item to pass; it is not a measure of the reliability of a deterministic treaty-procedure verifier.  
Source: https://www.vals.ai/benchmarks/legal_research

The original Legal Research Bench paper reports that the best model in its initial evaluation was fully correct on 42.9% of 413 expert-authored questions, with reconciliation of conflicting authorities among the harder task types.  
Source: https://arxiv.org/abs/2610.00609

The Singapore-focused SG-LegalClarify work reports that web access improved mandatory-criteria performance, but models still struggled to recall the correct legal rules and to ask for missing facts. This is direct motivation for explicit rule recall, fact-completeness gates, and jurisdiction-specific evaluation.  
Source: https://scale.com/blog/scale-imda-legal-reasoning-benchmark

Legal RAG Bench reports retrieval as a major performance ceiling: in its Victorian Criminal Charge Book setup, a domain-specific embedding model improved retrieval accuracy by 34 points and average correctness by 17.5 points.  
Source: https://arxiv.org/abs/2603.01710

These are different datasets, jurisdictions, and scoring systems. Their scores must not be merged into one leaderboard or compared directly with LEX's synthetic procedural tests.

## Paradigm shifts

### 1. From answer-centric RAG to claim-centric evidence graphs

Represent each legal proposition as a node with typed edges:
- supports: source passage or fact supports the proposition;
- contradicts: evidence conflicts with it;
- qualifies: exception, limitation, or scope condition;
- supersedes: later authority changes prior legal state;
- depends_on: proposition depends on another proposition;
- interprets: reviewed interpretation maps text to legal effect;
- authorizes: competent institution or instrument gives authority.

Keep *evidence* separate from *legal entailment*. A document may prove that a notice was sent without proving that the notice was legally sufficient. A court judgment may establish a holding within a jurisdiction and date range without making every sentence in the opinion binding law.

### 2. From scalar confidence to typed epistemic outcomes

Use a finite status vocabulary, not one confidence score:
- supported: required evidence and authority conditions are satisfied;
- refuted: controlling evidence defeats the proposition;
- underdetermined: evidence is insufficient or conflicting;
- not_applicable: the rule's scope conditions do not hold;
- superseded: the proposition was valid historically but is no longer current;
- unreviewed: a candidate interpretation has not received required human/legal review.

The certificate must include a reason code and machine-checkable missing prerequisites. A probability may be retained for retrieval ranking, but it cannot override a legal or procedural gate.

### 3. From one source of truth to authority-aware source divergence

Store source assertions independently. Do not resolve conflicts by majority vote or ingestion order. Model:
- publisher / custodian;
- instrument type and authority role;
- publication, adoption, deposit, commencement, and capture timestamps;
- source version and correction history;
- exact text span and integrity digest;
- legal reviewer's precedence decision and rationale.

A gazette, consolidated text, depositary record, court decision, and secondary commentary may answer different questions. The precedence policy must be jurisdiction- and question-specific, explicitly reviewed, and itself versioned.

### 4. From static validity to bitemporal legal replay

Every material event has at least:
- valid_time: when the event or rule has legal effect;
- recorded_time: when the system learned or recorded it.

A query is parameterized by both legal_as_of and known_as_of. This supports questions such as “what was legally in force on date X, using only information available by date Y?” Late corrections must not silently rewrite historical knowledge states.

### 5. From test suite to adversarial assurance case

Every positive fixture must have paired hard negatives and metamorphic variants. Test not only whether the system accepts valid procedures, but whether it rejects near-misses: stale rosters, missing parties, wrong denominator, late notice, duplicate deposits, future knowledge, incomplete source inventory, and plausible but non-authoritative sources.

### 6. From model consensus to contestable human governance

No model, vote, or cryptographic proof can manufacture legal authority. Human review should be role-separated, conflicts disclosed, dissent preserved, and appeal/correction paths available. A system may verify that an action conforms to a reviewed specification; it must not declare that the specification is the law merely because it compiled.

## New research programmes

### LEX-EPISTEMIC-001 — Claim Dependency Certificates

**Deliverable:** JSON Schema + reference implementation + 100–300 synthetic and later lawyer-adjudicated claim fixtures.

Minimum certificate fields:
- stable claim_id, claim_text, claim_kind (descriptive, interpretive, normative, procedural);
- jurisdiction, legal_as_of, known_as_of;
- status, reason_codes, missing_prerequisites;
- authority_refs[] with authority role, instrument/version, exact span, digest, and validity interval;
- evidence_refs[] with support/contradiction/qualification relation;
- assumptions[], defeaters[], counterevidence_search_receipt;
- dependency_claim_ids[];
- review with reviewer role, disposition, rationale, timestamp, and conflict declaration;
- completeness describing the searched universe and what is not known to be complete.

**Invariant:** no supported status when required authority, source span, time scope, completeness gate, or review is missing. A source citation is not itself an entailment proof.

### LEX-FORMAL-001 — Independent Treaty Lifecycle Model

Create an independently authored TLA+ or Alloy model for the SADC protocol lifecycle already represented in LEX VLI 7.0. The model should not import implementation code or generated constants from the Python/Rust verifier.

State variables should include:
- treaty/protocol phase;
- treaty-member universe and protocol-party universe;
- dated roster snapshots and completeness assertions;
- deposits, accessions, notices, votes, and decisions;
- valid time and recorded time for each event;
- source/review status and unresolved disputes.

Safety invariants:
1. Protocol entry into force cannot occur without the reviewed two-thirds denominator, sufficient qualifying deposits, and the required 30-day period.
2. Treaty Article 41 denominator and Protocol Article 22(4) denominator remain distinct.
3. After protocol entry into force, a new party enters through the legally specified accession route.
4. Protocol obligations bind only protocol parties within the applicable time interval.
5. Protocol amendment adoption requires the required three-quarters of the date-current protocol-party universe.
6. Amendment submission cannot precede notice to every party and the full required waiting period.
7. A future roster snapshot or knowledge event cannot answer an earlier known_as_of query.
8. Incomplete or disputed inventories produce underdetermined, never a silent pass.

Liveness properties should be specified only where the legal and institutional assumptions justify them. Do not assume institutions eventually act.

**Refinement plan:** map each formal state variable to the production schema and Python/Rust data structures. Differentially test the independent model against the implementation on bounded states. Keep the model, implementation, and legal interpretation review independent.

### LEX-DISPUTE-001 — Source Conflict and Procedural Challenge

Add an explicit challenge lifecycle:
assertion → challenge → evidence submission → independent review → disposition → appeal/correction → replay.

Preserve the challenged assertion, counterevidence, reviewer dissent, and historical disposition. A corrected record is a new event; it must not erase the previous knowledge state. Model conflicts between depositary lists, gazettes, consolidated texts, and court findings without majority-vote resolution.

### LEX-RETRIEVAL-001 — Authority-First Retrieval

Retrieve in stages:
1. identify jurisdiction, legal issue, relevant date, and question type;
2. locate candidate primary authorities;
3. verify source identity, version, status, and temporal applicability;
4. retrieve exact provisions and neighboring context;
5. search exceptions, amendments, cross-references, and adverse authority;
6. only then assemble claim certificates.

The retriever must distinguish “not found in searched sources” from “does not exist.” Negative claims require a declared, bounded, and reviewable search universe.

## Benchmark programme

Publish separate tracks; do not collapse them into one score.

| Track | What it measures | Initial target | Stretch target |
|---|---|---:|---:|
| Authority attribution | Correct source, instrument, provision, and authority role | ≥99% | ≥99.8% |
| Temporal validity | Correct legal-time and knowledge-time answer | ≥99% | ≥99.9% |
| Citation span integrity | Exact, non-empty, source-backed spans | ≥99.5% | ≥99.9% |
| Procedural safety | False acceptance on adversarial invalid cases | 0 observed in 10,000 | 0 observed in 100,000 |
| Abstention calibration | Correctly return underdetermined when gates fail | ≥99% on hard negatives | ≥99.9% |
| Positive-case utility | Correctly resolve adjudicated valid cases | ≥95% | ≥98% |
| Conflict handling | Detect and preserve material source conflicts | ≥99% | ≥99.9% |
| Change-impact recall | Find all dependent provisions/workflows in adjudicated set | ≥98% | ≥99.5% |
| Replay determinism | Identical result from identical versioned inputs | 100% | 100% |
| Audit reproducibility | Independent replay reproduces decision certificate | 100% | 100% |
| Retrieval recall | Recall@10 for controlling authority on expert-labelled set | ≥95% | ≥98% |
| Latency | p95 for bounded corpus queries (declared hardware) | <2 s deterministic path | <500 ms deterministic path |

These are proposed engineering goals, not measured results or claims of superiority. For zero observed false accepts, report a confidence interval: zero failures in 10,000 trials does not establish a zero underlying failure rate. Use independent held-out fixtures and do not tune on the final test set.

### Mandatory evaluation protocol

- At least 300 expert-adjudicated positive legal tasks per pilot jurisdiction and 1,000 hard negatives before any public performance claim.
- Double annotation for high-impact rules; adjudicate disagreements and publish inter-annotator agreement.
- Freeze and hash the corpus, source snapshots, rule interpretation, fixtures, and scoring code.
- Use two independent implementations for critical gates where feasible.
- Include mutation testing: flip one precondition at a time and verify that a previously valid case becomes invalid or underdetermined as expected.
- Include source poisoning, stale-source, wrong-jurisdiction, future-date, missing-party, denominator-substitution, duplicate-event, and contradictory-source attacks.
- Report all-pass, per-criterion, false-accept, false-reject, abstention, cost, p50/p95 latency, and replay reproducibility.
- Separate synthetic, public-source, and lawyer-adjudicated results. Never present synthetic fixture performance as legal accuracy.
- Keep benchmark authorship and test-set custody separate from implementation where possible.

## Industry comparison: what can and cannot be claimed

The Vals Legal Research Bench v2 leaderboard is an agentic US legal-research benchmark. Its 63.94% leading all-pass result is useful as an external reference for end-to-end research difficulty, but it is not a baseline for deterministic SADC treaty lifecycle checks.

The SG-LegalClarify benchmark is valuable for jurisdiction-specific reasoning and missing-fact detection. LEX should add a Southern African / SADC track rather than infer regional competence from US benchmarks.

Legal RAG Bench demonstrates that retrieval quality can dominate downstream answer quality. LEX should measure authority recall and version correctness before measuring generated prose.

The LEX VLI 7.0 synthetic model-checking and procedural tests measure a narrower property: conformance to encoded, reviewed rules over bounded synthetic state spaces. They do not establish the correctness or completeness of the legal interpretation, the real-world corpus, or a vendor-level comparison.

**Public claim policy:** do not say “beats SOTA” until LEX has run on a shared, independently adjudicated, held-out task set with comparable tools, source access, and scoring. A more defensible early claim is “provides deterministic, replayable procedural checks and explicit abstention for a bounded, reviewed rule set.”

## Release gates

A new LEX release should be blocked unless:
- every legal rule has a source locator, exact passage, jurisdiction, effective interval, interpretation record, and reviewer disposition;
- source inventory completeness is either proven within a declared scope or explicitly marked unknown;
- no unresolved critical source conflict is silently resolved;
- every supported result has a complete certificate;
- critical false-accept hard-negative tests have zero observed failures in the declared release suite;
- independent model and implementation agree on the bounded test domain;
- Rust build, formatting, tests, and lint checks run on a supported runner and are recorded by exact commit SHA;
- the release artifact, manifest, and validation receipt are reproducible from a clean checkout.

## 30/60/90-day execution sequence

**Days 1–30**
- Finalize claim-certificate schema and 50 synthetic examples.
- Draft independent lifecycle model and state-to-code refinement map.
- Build 100 hard negatives for source conflict, temporal replay, and incomplete inventories.
- Obtain legal review of the SADC provisions before treating encoded interpretations as approved.

**Days 31–60**
- Implement certificate validator and graph consistency checks.
- Run bounded model checking with explicit state-space bounds.
- Add differential tests against the V7 Python verifier.
- Publish benchmark harness, fixtures, and frozen evaluation protocol.

**Days 61–90**
- Assemble a small expert-adjudicated SADC pilot set.
- Run blind evaluation and report error taxonomy, not just headline accuracy.
- Add challenge/appeal event model and provenance-preserving correction.
- Prepare independent review and a public technical report.

## Explicit non-goals

- No autonomous legal advice, adjudication, or exercise of public authority.
- No claim that formal verification proves the underlying legal interpretation.
- No inference of legal force from popularity, model agreement, or cryptographic integrity alone.
- No treating missing evidence as evidence of absence.
- No cross-jurisdiction score comparisons without a common evaluation protocol.

## Decision requested from maintainers

Review the research direction and choose the first implementation slice: (A) claim-certificate schema and validator, or (B) independent formal model of the SADC protocol lifecycle. The recommendation is to begin with A's schema and B's model in parallel, but keep their validation paths independent.
