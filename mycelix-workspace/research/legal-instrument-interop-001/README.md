# LEGAL-INTEROP-001 — jurisdiction-bound legal instrument interoperability

**Status:** Research proposal / composition profile v0.1  
**Tracking issue:** [#7076](https://github.com/Luminous-Dynamics/mycelix/issues/7076)  
**Maturity:** Design, standards crosswalk and synthetic metadata fixture; no legal interpretation or runtime integration is claimed.  
**Last reviewed:** 2026-12-18

## Purpose

Define how Mycelix/LISE can connect authoritative legal documents, structured provisions, reviewed interpretations, jurisdictional applicability, institutional mandates, operational policy and historical reconstruction without creating a second legal authority, source registry, identity system, policy engine, evidence store or compliance certifier.

The profile is deliberately compositional. It reuses owner-native work and established legal-document standards. It is not a legal advice system, legal expert replacement, autonomous court, universal rule engine or source of law.

## Central design theorem

`authoritative legal source`
→ `stable instrument/provision identity`
→ `versioned human-reviewed interpretation`
→ `jurisdiction- and time-bounded applicability`
→ `owner-native policy/effect boundary`
→ `independent review, challenge and remedy`

No stage silently promotes the next:

- machine-readable does not mean legally authoritative;
- AI-extracted does not mean reviewed;
- reviewed interpretation does not mean universally applicable;
- policy evaluation does not mean legal compliance;
- authorization does not prove execution;
- execution does not prove the intended outcome.

## Standards to reuse

| Standard | Existing role | LEGAL-INTEROP relationship |
|---|---|---|
| OASIS Akoma Ntoso / LegalDocML AKN 3.1 | Structured legislative, parliamentary and judicial documents | Preserve legal-document structure, provisions, amendments, language and document anchors |
| European Legislation Identifier (ELI) | Stable identifiers, metadata and relationships for legislation | Reuse identifiers/metadata concepts; do not invent a competing legal-document URI scheme |
| OASIS LegalRuleML Core 1.0 | Structured representation of legal normative rules | Optional reviewed rule representation; never substitute it for the authoritative human-readable source |
| W3C Verifiable Credentials Data Model 2.0 | Portable issuer/holder/verifier claims | Use for bounded evidence/credentials where suitable; credentials do not create legal authority or truth |
| National gazettes, court and legislature publication systems | Authoritative sources according to the applicable legal order | Remain the source of legal text/status; Mycelix stores references and reviewable projections |

AKN 3.1 was approved as an OASIS Standard in October 2026. LegalRuleML Core 1.0 is an OASIS Standard (2021). ELI provides a reusable model for cross-border legal identification and metadata. See the architecture and benchmark documents for source links and limitations.

## Existing owners — compose, do not duplicate

| Owner | Scope this work consumes |
|---|---|
| LISE #6108 / #6113 | Institutional lifecycle, assurance and owner-native decision/evidence composition |
| #5834 / #5792 | Finance-owned source-pinned jurisdiction dossier and deterministic bitemporal policy evaluation |
| #6998 | South African water-service statutory-obligation content and obligation evaluator gaps |
| #7017 / #7018 | Global water-service vocabulary, evidence semantics and jurisdiction adapters |
| #6978 / #6979 | External-relations engagement composition |
| #6737 / #6738 | Direct, directional, consent-bound federation agreements |
| #1046 / #1047 / #1115 | Foreign evidence recognition, cross-border identity/trust recognition and reciprocal-recognition agreements |
| #6069 / #6136 / #6140 | Bitemporal reconstruction, exact-operation effectuation and external-effect evidence |
| #5999 | Deliberation quality, dissent, inclusion and AI-steering evaluation |
| #5709 | Rights-aware claims, provenance, correction, dispute and restricted knowledge |
| #6319 | Separation of internal records from external legal effect |

The profile must not introduce duplicate legal-source registries, water obligation catalogues, policy evaluators, identity authorities, treaty engines, evidence ledgers or decision lifecycles.

## First applied corpus

The synthetic metadata fixture references two source families:

1. SADC Revised Protocol on Shared Watercourses (2000), Article 4, for planned-measure notification and consultation.
2. South African Government Gazette 52814 (6 June 2025), Government Notice 6292, for Compulsory National Water and Sanitation Services Standards; statutory obligation details remain owned by #6998.

The fixture records source locators and deliberately leaves legal effect, commencement, interpretation and applicability unassessed where they require legal review. It is not a legal opinion.

## Files

- `LEGAL_INSTRUMENT_INTEROP_ARCHITECTURE_001.md` — data model, authority boundaries, temporal model and compilation lifecycle.
- `LEGAL_INTEROP_BENCHMARK_001.md` — standards/industry landscape, matched baselines, metrics and proposed qualification gates.
- `schemas/legal-instrument-record-v0.1.schema.json` — strict Draft 2020-12 source/provision record contract.
- `fixtures/synthetic-water-law-source-register-v0.1.json` — source metadata only; no authoritative interpretation.
- `LEGAL_INTEROP_CASEBOOK_001.csv` — initial adversarial cases.

## Non-claims

This research branch does not claim legal correctness, legal advice, legal-rule conformance, AKN/ELI/LegalRuleML conformance, legal enforceability, statutory compliance, production security, field deployment, or superiority to legal professionals or commercial legal-research providers. Authored schemas and synthetic fixtures are not runtime qualification.

## Read-only source-register validator

Run from this directory:

```sh
python tools/validate_source_register.py
python -m unittest discover -s tests -v
```

The validator implements only the explicitly supported subset of the accompanying Draft 2020-12 schema and a narrow set of source-register invariants. It is intentionally fail-closed on unsupported schema keywords. It checks document/manifestation references, source provenance, lifecycle date semantics, commencement uncertainty, reviewed status claims, and the boundary between source metadata and reviewed normative representations.

It does **not** determine whether a law is valid, commenced, applicable, correctly interpreted or complied with. It is not a full JSON Schema validator, AKN/ELI/LegalRuleML conformance validator, legal advice system or compliance certificate.
