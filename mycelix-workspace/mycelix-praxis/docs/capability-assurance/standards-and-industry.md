# Standards and Industry Landscape

**Reviewed:** 2026-12-16  
**Purpose:** design inputs and comparator selection, not a claim of compliance.

## Standards to adopt or map

### ISO/IEC 17024:2026

The current third edition was published on 2026-03-31. It specifies requirements for bodies operating certification of persons and for the development and maintenance of certification schemes. ISO's public overview says the 2026 revision adds a tailored AI definition and dedicated requirements, including monitoring and validation of AI-generated outcomes, human oversight and competence in AI use.

Praxis should map its future personnel-certification process against the licensed standard with an independent conformity-assessment specialist. The public summary is not a substitute for the full normative text, and this document does not claim conformity or accreditation.

Official references:
- https://www.iso.org/standard/17024
- https://webstore.iec.ch/en/publication/112952

### W3C Verifiable Credentials

Use the W3C Verifiable Credentials Data Model 2.0 Recommendation as the stable interoperability target, with a versioned adapter for the evolving 2.1 work. As of 2026-12-16, VCDM 2.1 is a Working Draft, not a Recommendation. Do not put draft-only semantics into the core credential contract without a compatibility boundary.

References:
- https://www.w3.org/TR/vc-data-model/
- https://www.w3.org/standards/history/vc-data-model-2.1/

Use a W3C-supported securing mechanism such as an appropriate Data Integrity or JOSE/COSE suite. The choice must be explicit, versioned and tested. For example, W3C Data Integrity EdDSA Cryptosuites v1.0 defines `eddsa-rdfc-2022` using RDF Dataset Canonicalization and the specified SHA-256 proof-configuration/document hashing process. The EdDSA Cryptosuites v1.1 document is still a Working Draft as at 2026-12-16. Do not label a custom selected-field BLAKE2b hash as `eddsa-rdfc-2022`, and do not accept partial or structural-only PQC checks as full verification. A custom delimiter-concatenated signature payload is not a substitute for a defined VC securing mechanism.

### 1EdTech Open Badges and CLR

Use Open Badges 3.0 and Comprehensive Learner Record 2.0 for interoperable achievement representation and learner record aggregation. The 1EdTech portal currently marks the core Open Badges 3.0 specification as final. Its Assessment Extension 2.0 and Issuer Accreditation Extension 2.0 are listed as Public Draft; do not describe them as finalized standards.

References:
- https://www.1edtech.org/standards/open-badges
- https://www.1edtech.org/standards/comprehensive-learner-record

The credential should preserve standard core fields and express Praxis-specific capability details through versioned achievement criteria, evidence references and a documented profile. Avoid proprietary-only claims.

### Assessment integrity guidance

TEQSA's Academic Integrity Toolkit was updated on 2026-05-08 with resources addressing assessment design/security and generative AI risks. Its assessment adaptation model emphasizes design, analysis, strategic action, informing learners, AI literacy, nuanced checking and evaluation. This supports task-specific policy and ongoing validation rather than a detector-first approach.

References:
- https://www.teqsa.gov.au/guides-resources/protecting-academic-integrity/academic-integrity-toolkit
- https://www.teqsa.gov.au/guides-resources/protecting-academic-integrity/academic-integrity-toolkit/risks-academic-integrity-ai/adapting-assessment-age-generative-ai-assessment-adaptation-model

## Industry comparators

| Provider / method | Existing strength | Praxis comparison question |
|---|---|---|
| AWS Certification / Microcredentials | Timed practical work in provisioned AWS environments for selected microcredentials | Can Praxis express transferable cloud capability and provide portable evidence without pretending all cloud tasks are equivalent? |
| Microsoft Applied Skills | Scenario-based assessment of narrower skills tied to specific business problems | Can Praxis make the scenario, criterion, tool policy and evidence manifest inspectable across issuers? |
| Cisco CCIE | Eight-hour practical lab with separate design and deploy/operate/optimize modules | Can Praxis use critical module gates and lifecycle scenarios for skills where long-form performance is warranted? |
| HackerRank | Role-specific coding assessment and AI-integrity / AI-fluency assessment modes | Can Praxis extend beyond coding into system operation, safety, reasoning, long-term transfer and credential assurance? |
| Pearson VUE / OnVUE | Secure test delivery, identity checks, proctoring and human adjudication workflows | Can Praxis offer risk-proportionate identity/execution controls and less data-intensive alternatives where equivalent? |

Official product information:
- AWS: https://aws.amazon.com/certification/microcredentials/
- Microsoft: https://learn.microsoft.com/en-us/credentials/support/applied-skills-faq
- Cisco: https://learningnetwork.cisco.com/s/article/ccie-practical-exam-format
- HackerRank: https://www.hackerrank.com/
- Pearson VUE: https://www.pearsonvue.com/

Competitors already offer meaningful practical and AI-aware assessment. Praxis must not claim that these mechanisms are unique. The research opportunity is their integration with explicit claim scope, AI/tool conditions, criterion-level evidence, independent assessor authority, calibration, transfer, privacy and learner-authorized challenge.

## Workforce crosswalks

Use versioned external taxonomies to make capability claims intelligible across the labour market:
- O*NET Database 31.1 is the current production release listed for December 2026 and offers tabular, SQL and RDF distributions: https://www.onetcenter.org/db_releases.html
- ESCO v1.2.1 is the current version listed by the European Commission, with skill and occupation concepts and multilingual labels: https://esco.ec.europa.eu/en/classification

A mapping to O*NET or ESCO is a semantic crosswalk, not evidence that a learner can perform the skill. Store taxonomy identifier, version, concept URI/code, mapping method and mapping confidence. Keep human-reviewed and machine-suggested mappings distinct.

## Research landscape

A 2026 systematic review of higher-education assessment in the age of generative AI included 72 studies and identified process-oriented, authentic and oral/dialogical assessment as major approaches. It also highlighted the need for more causal and experimental validation. This supports a pre-registered comparator study rather than relying on plausible-sounding design claims.

Reference:
- https://link.springer.com/article/10.1007/s10639-026-14027-y

## Positioning

Praxis should not position itself as a replacement for universities, accrediting bodies, testing providers or occupational taxonomies. Its differentiator should be a transparent, portable evidence layer that lets multiple institutions make bounded capability claims under common, inspectable assurance rules.


Implementation audit note: the shared Mycelix Identity coordinator currently labels its Ed25519 proof suite \`eddsa-rdfc-2022\` while its \`compute_credential_hash\` function uses a custom selected-field BLAKE2b-256 hash rather than the W3C RDF canonicalization / SHA-256 transformation. It also has partial/structural post-quantum verification paths. See issue #6909 and the Praxis current-state audit CA-007. Do not treat that implementation as proof of W3C cryptosuite interoperability until independently corrected and tested.

W3C normative references:
- Data Integrity EdDSA Cryptosuites v1.0 Recommendation: https://www.w3.org/TR/2025/REC-vc-di-eddsa-20250515/
- RDF Dataset Canonicalization Recommendation: https://www.w3.org/TR/2024/REC-rdf-canon-20240521/
- Data Integrity EdDSA Cryptosuites v1.1 Working Draft (2026-12-15): https://www.w3.org/TR/2026/WD-vc-di-eddsa-1.1-20261215/
