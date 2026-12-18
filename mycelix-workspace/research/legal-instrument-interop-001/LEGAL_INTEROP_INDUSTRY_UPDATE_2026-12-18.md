# LEGAL-INTEROP-001 — industry and benchmark update

**Snapshot date:** 2026-12-18  
**Status:** Research crosswalk; vendor capabilities are described from public vendor materials and have not been independently tested.

## 1. Current commercial baseline

### Lexis+ with Protégé (South Africa)

LexisNexis states that Lexis+ AI was renamed Lexis+ with Protégé in February 2026. Its South African offering publicly describes access to LAWSA, cases, legislation, analytical materials and Practical Guidance, plus drafting, document analysis, customisation and Case Signals citation validation/status-and-treatment checks.

Source: https://www.lexisnexis.com/en-za/lexis-plus-protege

Implication: a Mycelix legal product must not claim that citation treatment, primary-law retrieval, legal drafting or source-grounded AI assistance are novel by themselves. The differentiator should be open and jurisdiction-portable legal-source semantics, bitemporal legal history, explicit machine/human interpretation boundaries, external authority integration, and records that institutions can export and independently replay.

### Thomson Reuters CoCounsel Legal

Thomson Reuters announced its next-generation CoCounsel Legal on 20 August 2026 as an agentic legal workflow integrating research, analysis and drafting grounded in Westlaw, Practical Law and organisational knowledge. Its public product page describes Deep Research, multi-step legal research and cited work product.

Sources:
- https://www.thomsonreuters.com/en/press-releases/2026/august/thomson-reuters-launches-next-generation-of-cocounsel-legal-the-ai-ecosystem-built-for-legal-professionals
- https://legal.thomsonreuters.com/en/products/cocounsel-legal/features

Implication: Mycelix should integrate with or interoperate alongside mature research/citator products where the customer has access. It should differentiate on transparent cross-jurisdiction provenance, open standards, legal-status timelines, institutional authority and rights-preserving downstream workflow.

## 2. Research benchmark findings (not directly comparable leaderboards)

| Work | Reported task/result | Design consequence |
|---|---|---|
| LegalBench / Stanford AI Index 2026 | LegalBench spans six legal reasoning task families; the report gives an early-2026 top model result of 87.4% | Keep general legal reasoning separate from research workflow, source validity and jurisdiction applicability |
| Legal RAG Bench (Mar 2026) | 4,876 Victorian Criminal Charge Book passages and 100 expert questions; retrieval choice drove large differences, with one embedding comparison improving correctness by 17.5 points | Benchmark retrieval and reasoning separately; pin corpus, embedding and model |
| Legal Research Bench (Sep 2026) | 413 expert-written U.S. questions; strongest tested agent fully correct on 42.9% under all-pass grading with source verification | Add exact authority, temporal validity, counterauthority and all-pass source-verification gates |
| LegalCiteBench (May 2026) | About 24,000 citation tasks from 1,000 U.S. opinions; closed-book citation retrieval/completion remained very weak | Require open-source retrieval and independent citation resolution; do not let models invent authorities |
| Who Checks the Citations? (Jun 2026) | 1,300 brief excerpts with injected citation errors; subtle error classes remained difficult even for agentic tools | Add citation mutation tests, source access parity and adversarial reviewer holdouts |
| MLEB (Oct 2025) | Ten expert-annotated datasets across U.S., UK, EU, Australia, Ireland and Singapore; covers cases, legislation, guidance, contracts and literature | Use multi-jurisdiction retrieval baselines; design African-language and Southern African jurisdiction coverage as new, separately adjudicated work |

Primary references:
- LegalBench: https://hazyresearch.stanford.edu/legalbench/
- Stanford AI Index 2026: https://hai.stanford.edu/assets/files/ai_index_report_2026_chapter_2_technical.pdf
- Legal RAG Bench: https://arxiv.org/abs/2603.01710
- Legal Research Bench: https://arxiv.org/abs/2610.00609
- LegalCiteBench: https://arxiv.org/abs/2605.10186
- Who Checks the Citations?: https://arxiv.org/abs/2606.21155
- MLEB: https://arxiv.org/abs/2510.19365

These tasks use different jurisdictions, data access, corpora, metrics and model/tool configurations. They must not be collapsed into one league table.

## 3. Standards update

- OASIS announced on 13 October 2026 that Akoma Ntoso Version 2.0 Part 2, defining AKN 3.1, had been approved as an OASIS Standard. The normative specification is dated 2 October 2026.
  - Announcement: https://www.oasis-open.org/2026/10/13/akoma-ntoso-v2-0-approved-as-oasis-standard-for-machine-readable-legal-and-legislative-documents/
  - Specification: https://docs.oasis-open.org/legaldocml/akn-core/v2.0/os/part2-specs/akn-core-v2.0-os-part2-specs.html
- ELI provides legislation identifiers, metadata, publication and synchronization concepts. ELI identifiers may use HTTP URIs; do not require HTTPS for identifier syntax, though secure retrieval is preferred.
  - https://eur-lex.europa.eu/eli-register/what_is_eli.html
- LegalRuleML Core 1.0 is an OASIS Standard (30 August 2021) and defines normative-rule markup and XML/Relax NG conformance requirements.
  - https://www.oasis-open.org/standard/legalruleml-core-specification-version-1-0-oasis-standard/

Do not label a document “AKN conformant” merely because its URI contains `/akn/`. Do not label a rule “LegalRuleML conformant” without validation against the declared serialization/schema. Do not equate ELI identity metadata with legal status or authority.

## 4. What Mycelix should aim to outperform

Not vendor corpus breadth or general-purpose legal drafting in the first instance. Target a measurable gap that a neutral, open, federated infrastructure can address:

1. **As-of legal reconstruction:** correct “as effective at” and “as known at” views with late amendment/decision capture.
2. **Jurisdiction applicability:** explicit APPLIES / DOES_NOT_APPLY / INDETERMINATE / CONFLICT / UNSUPPORTED with fact and authority provenance.
3. **Source-to-rule lineage:** every machine-consumed rule binds an exact source provision, reviewer, interpretation version, jurisdiction profile and tests.
4. **Cross-institution authority:** identity, recognition, mandate, legal effect and execution remain separate.
5. **Open portability:** export and replay legal records without a single vendor or repository.
6. **Rights and remedies:** preserve notice, dissent, appeal, privacy and human review through the downstream workflow.

Proposed stretch targets remain: zero critical false positive applicability/compliance-green outcomes on a frozen 3,000-case hard-negative corpus; 100% exact provision resolution for accepted controlling citations; 100% retention of explicitly unknown/conflicting legal status; and ≥10 percentage points all-pass improvement over a paired generic RAG baseline on a preregistered Southern African legal-research set. These are targets, not current results.

## 5. Evaluation fairness

- Compare the same source set, query, jurisdiction, as-of cutoff, permissions and time budget.
- Pin model, retriever, corpus build, search tools and product snapshot.
- Include official government portals and qualified human researchers as baselines.
- Commercial systems must be evaluated only under lawful licensed access; do not reverse-engineer undocumented internals.
- Use expert legal adjudication and retain genuine disagreements.
- Publish uncertainty, abstentions, missing source coverage and failure cases.
- A zero-error synthetic run is not a legal safety guarantee or field outcome.
