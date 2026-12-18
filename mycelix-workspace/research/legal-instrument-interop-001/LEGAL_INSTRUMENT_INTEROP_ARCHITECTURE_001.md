# LEGAL-INTEROP-001 — Architecture v0.1

**Status:** Research architecture proposal; not a standard, legal opinion or executable legal decision system.  
**Tracking issue:** #7076  
**Date:** 2026-12-18

## 1. Executive thesis

The missing capability is not another legal chatbot or another policy engine. It is a source-grounded, jurisdiction-aware, temporal and contestable path from legal publication to any downstream operational use.

The profile should let an independent reviewer answer:

1. Which legal instrument and exact provision are being relied upon?
2. Which publisher or repository supplied the source, and what is its authority class?
3. Which text expression, language, amendment state and point-in-time version were used?
4. What is known about enactment, assent, publication, commencement, transition, amendment, repeal, suspension or judicial treatment?
5. Which jurisdiction, territory, actor, subject, event and time make the provision applicable?
6. Who interpreted the text, under which qualified process, and what disagreements remain?
7. Which owner-native policy or workflow consumes the reviewed interpretation?
8. What evidence supports the resulting action, how can it be challenged, and what remedy exists?

The unit of analysis is a **legal proposition with provenance and scope**, not a country checkbox, a document title or an LLM answer.

## 2. Paradigm shifts

### 2.1 From documents to a legal knowledge graph

Represent legal instruments, provisions, amendments, commencement events, cross-references, judgments, interpretations, institutions and obligations as typed, versioned entities and relations.

A link between two provisions is not automatically a conflict. A citation is not automatically controlling authority. A later publication does not necessarily repeal an earlier instrument. The graph stores qualified relations and their provenance; applicable law determines legal effect.

### 2.2 From “current law” to bitemporal legal reconstruction

Track at least:

- **Valid time:** when the legal event or provision is asserted to have legal effect.
- **Record time:** when the system learned, ingested or corrected the record.

Also keep distinct event dates such as adoption, signature, assent, gazetting/publication, commencement, transition, amendment, repeal, judgment and suspension. Do not collapse them into one `date` or one mutable `current=true` field.

Every query must support both:
- `as_effective_at(t)`: what is assessed to have applied at time t;
- `as_known_at(t)`: what evidence and assessments were available to the institution at time t.

A late-recorded amendment or court decision must not rewrite the historical “as-known-at” view.

### 2.3 From AI-generated rules to reviewed interpretation compilation

Do not compile statutory prose directly into executable policy.

Use a versioned pipeline:

1. authoritative source and manifestation;
2. exact provision anchor and source digest;
3. candidate extraction or interpretation (AI may assist);
4. qualified human legal review and explicit ambiguity record;
5. structured normative representation (LegalRuleML-compatible where appropriate);
6. jurisdiction-specific applicability profile;
7. mapping to an owner-native policy/effect contract;
8. positive, negative and boundary tests;
9. approval by the legally competent authority where required;
10. deployment binding, monitoring, challenge, amendment and rollback.

An AI-produced interpretation is always a proposal until the appropriate legal review/authority state is recorded. If the source changes, the compiled mapping becomes review-required. If the source and derived representation disagree, the source text controls and the downstream rule must not be used for a consequential effect.

### 2.4 From universal legal rules to jurisdiction adapters

Share semantics globally; do not globalize legal thresholds.

The core can describe a duty, prohibition, permission, power, exception, deadline, remedy or procedural step. Jurisdiction adapters bind the exact authority, territory, regulated subject, applicability facts, units, denominators, valid period, exceptions and remedies.

South African water-service thresholds must not become defaults for other countries. Likewise, a SADC treaty provision must not be silently treated as a national statute, a bilateral agreement or an automatically enforceable private right.

### 2.5 From legal answer to proof-carrying legal result

A result should carry:
- source instrument and provision identifiers;
- source publisher and authority class;
- exact language/expression and digest;
- as-of and recorded-at times;
- applicable jurisdiction profile and digest;
- applicability facts and unresolved facts;
- interpretation identity, reviewer and status;
- applicable cross-references and amendment lineage;
- reasoning steps and excluded authorities;
- confidence/uncertainty and abstention reason;
- appeal, correction and remedy route.

A prose answer without this envelope is an unqualified explanation, not an actionable legal determination.

### 2.6 From static compliance to legal change-impact analysis

Build a dependency graph:
`instrument → provision → interpretation → obligation → policy → workflow → external effect`.

When a source changes, identify downstream dependencies requiring review. Preserve unknown dependencies. Do not claim complete impact closure when the dependency inventory is incomplete.

This composes with #1243/#1252 for dependency lineage/equivocation and #6219 for claim-specific invalidation/requalification; it does not create a second generic dependency or freshness engine.

### 2.7 From one translation to multilingual legal expressions

Treat translations as separate expressions with provenance, language, translator/reviewer and authority status. A translation digest proves which bytes were reviewed; it does not prove semantic equivalence. Where authentic texts differ or translation confidence is insufficient, return CONFLICT or INDETERMINATE and route for qualified review.

### 2.8 From central legal service to portable public-interest infrastructure

Use open identifiers and exportable records. Allow national publishers, courts, universities, bar associations, legal aid bodies and communities to operate independent services. A Mycelix node must not become the sole root of legal truth.

## 3. Core record model

This v0.1 schema covers a narrow source register record. It is not the entire legal ontology.

### 3.1 Instrument

A legal instrument record contains:
- stable Mycelix record ID;
- jurisdiction kind and jurisdiction code;
- instrument type and human-readable title;
- issuer/publisher identity and source-authority class;
- official source URI and other manifestations;
- language and format for each manifestation;
- lifecycle events and the evidence for each event;
- current status assessment as a sourced claim, not an intrinsic truth;
- provision locators and optional structured-format references;
- review state and known limitations.

### 3.2 Provision

A provision locator must resolve within an exact instrument expression and should identify the structural anchor (article, section, regulation, schedule, paragraph, item or judgment paragraph). If the source is unstructured, a deterministic page/paragraph locator may be used, but the limitation must be explicit.

Do not rewrite source text during normalization. Store the authoritative representation or an exact content digest, and store derived text separately.

### 3.3 Interpretation

An interpretation is a separately identified, versioned claim. It must bind:
- source provisions;
- jurisdiction and legal context;
- factual assumptions;
- interpreter/reviewer qualification evidence;
- review procedure and date;
- dissent, ambiguity and unresolved questions;
- status (UNREVIEWED, DRAFT, HUMAN_REVIEWED, AUTHORITY_CONFIRMED, CONTESTED, SUPERSEDED);
- applicable legal effect boundary.

The status AUTHORITY_CONFIRMED is only available when the competent authority actually issued or adopted the interpretation; a lawyer review alone must not be promoted into a court ruling or regulator determination.

### 3.4 Applicability result

Use a typed result:
- `APPLIES`
- `DOES_NOT_APPLY`
- `INDETERMINATE`
- `CONFLICT`
- `UNSUPPORTED`

The result binds subject, conduct/event, territory, time, instrument and provision versions, applicable profile, facts/evidence, exclusions and reviewer. “Compliant” is not an applicability disposition and requires separate obligation-specific evidence and legal assessment.

### 3.5 Normative expression

Where deterministic rule formalization is suitable, map to LegalRuleML 1.0 or a documented adapter. Preserve the source provision and reviewer mapping. The structured rule is a derived representation. It must not create legal force or silently settle ambiguity.

## 4. Standards architecture

| Concern | Reuse | Boundary |
|---|---|---|
| Document structure | Akoma Ntoso AKN 3.1 | Do not fork its XML vocabulary |
| Legal identification/metadata | ELI | Do not mint competing legislation identifiers |
| Normative rule representation | LegalRuleML Core 1.0 | Do not treat a rule graph as authoritative enactment |
| Portable claims | W3C VC 2.0 and appropriate securing profiles | Do not equate signature with issuer authority, truth or legal applicability |
| Authorization | Existing Identity and owner-native authority contracts; AuthZEN/Cedar/OPA/Zanzibar-style tools where suited | Policy engine output is not legal interpretation |
| Historical reconstruction | #6069 and existing bitemporal owners | Do not introduce another event/history engine |
| Recognition | #1046/#1047/#1115 | Foreign evidence recognition is not local legal authority |
| Agreement | #6737/#6738 | Cooperation agreement is not treaty status or downstream execution permission |
| External effect/evidence | #6113/#6136/#6140 | A legal approval is not proof of physical execution or outcome |

## 5. Ownership boundaries

- #6998 owns South African water-service obligation entries, scope predicates and their evaluators.
- #7017/#7018 own the global water-service core and water-domain jurisdiction adapters.
- #5834/#5792 remain Finance owners for finance jurisdiction dossiers and finance policy execution.
- #1046/#1047/#1115 own foreign evidence and identity/trust recognition.
- #6737/#6738 own directional, exact-term institutional cooperation agreements.
- #6978/#6979 own external-relations composition.
- #6069/#6136/#6140/#6113 own institutional history, exact effectuation, external-effect evidence and lifecycle composition.
- #5999 owns deliberation quality and AI-steering evaluation.
- #5709 owns rights-aware claims, provenance, correction, restricted knowledge and resource/treaty references.
- #6319 owns external legal effect boundaries for property transfer.
- This profile owns only legal-instrument interop semantics, source/provision identity, cross-owner crosswalk, test corpus and compatibility requirements.

## 6. First source families and legal-review boundary

The source fixture references:
- SADC Revised Protocol on Shared Watercourses (2000), Article 4, using the official SADC document page and a separately identified AfricanLII structured representation.
- South African Government Gazette 52814 (6 June 2025), Government Notice 6292, using the official government PDF. The obligation catalogue and evaluator remain #6998's owner.

The fixture deliberately does not encode an authoritative interpretation or decide commencement/applicability. Dates reported by distinct repositories must retain their source semantics and must not be merged without review.

## 7. Security, rights and failure model

Threats include:
- forged or compromised source/issuer;
- stale, repealed, suspended or superseded instrument;
- split-view / equivocation between publishers or mirrors;
- wrong jurisdiction or territory;
- wrong subject or purpose;
- invalid translation or lost paragraph anchor;
- AI extraction that drops exceptions, negation, cross-references or conditions;
- amendment not propagated to downstream policy;
- authority/recognition conflation;
- selective disclosure or privacy leakage;
- source outage and inaccessible historical versions;
- malicious legal-code injection into policy execution;
- legal aid or language access disparities.

Required protections:
- pinned source and manifestation provenance;
- independent source/replica checks where available;
- event-sourced lifecycle and bitemporal reconstruction through existing owners;
- explicit unknown and conflict states;
- exact policy and interpretation digest binding;
- least-privilege access and minimised personal data;
- no autonomous enforcement for ambiguous/high-impact provisions;
- human appeal, correction and remedy;
- export and independent replay.

## 8. Acceptance boundary

This v0.1 contribution provides a standards-aligned architecture, strict metadata schema, synthetic source-register fixture and benchmark plan. It does not claim:
- full AKN/ELI/LegalRuleML conformance;
- legal accuracy or legal advice;
- a complete law ontology;
- automated constitutional review;
- an executable or legally binding rules engine;
- compliance certification;
- production deployment or institutional adoption.

The next implementation slice should be a read-only parser/adapter plus fixture validator, followed by expert-reviewed gold annotations and a jurisdiction-specific pilot only after independent review.