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

Use the W3C Verifiable Credentials Data Model 2.0 Recommendation as the stable interoperability target, with a versioned adapter for the evolving 2.1 work. As of 2026-12-16, VCDM 2.1 was updated as a Working Draft on 2026-12-13; the Working Group charter lists an expected completion of 2027-04-01. It is not yet a Recommendation. Do not put draft-only semantics into the core credential contract without a compatibility boundary.

References:
- https://www.w3.org/TR/vc-data-model/
- https://www.w3.org/standards/history/vc-data-model-2.1/
- VCDM 2.1 Working Draft history (latest publication 2026-12-13): https://www.w3.org/standards/history/vc-data-model-2.1/

Use a W3C-supported securing mechanism such as an appropriate Data Integrity or JOSE/COSE suite. The choice must be explicit, versioned and tested. For example, W3C Data Integrity EdDSA Cryptosuites v1.0 defines `eddsa-rdfc-2022` using RDF Dataset Canonicalization and the specified SHA-256 proof-configuration/document hashing process. The EdDSA Cryptosuites v1.1 Working Draft was updated on 2026-12-15. It adds the `eddsa-jcs-2022` option alongside `eddsa-rdfc-2022`, and specifies new Ed448-oriented suites. It remains a Working Draft, not a Recommendation, so it belongs in a compatibility watchlist rather than the production baseline. Do not label a custom selected-field BLAKE2b hash as `eddsa-rdfc-2022`, and do not accept partial or structural-only PQC checks as full verification. A custom delimiter-concatenated signature payload is not a substitute for a defined VC securing mechanism.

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

### Assurance-case structure

Use ISO/IEC/IEEE 15026-2:2022 as a structural reference for claim/evidence/report organization, with ISO/IEC/IEEE 15026-1:2025 as the current concepts and vocabulary reference. The assurance-case structure is useful for expressing the claim, evidence and context explicitly, but the standard does not guarantee the quality or truth of the contents. Praxis must still test evidence relevance, argument validity, assumptions, uncertainty and defeaters. This is a design reference, not a claim of ISO conformity.

References:
- ISO/IEC/IEEE 15026-2:2022: https://www.iso.org/standard/80625.html
- ISO/IEC/IEEE 15026-1:2025: https://www.iso.org/standard/73567.html

## Industry comparators

| Provider / method | Existing strength | Praxis comparison question |
|---|---|---|
| AWS Certification / Microcredentials | AWS role-based exams use scaled pass/fail results and compensatory domain weighting; its separate microcredentials use timed, hands-on tasks in live AWS-provisioned environments, including incident response, troubleshooting, configuration and optimization. | Do not claim practical assessment is novel. Praxis can add platform-independent competency claims, criterion-level evidence, transfer beyond one vendor's service set, assessor assurance and portable disclosure. |
| Microsoft Applied Skills | Scenario-based assessments validate narrower skills tied to defined business problems and Microsoft technologies. | Make task, rubric, tool/AI policy, evidence and assessor assurance inspectable, with cross-vendor competency mappings rather than a Microsoft-only skill claim. |
| Cisco CCIE | Current expert practical labs include an eight-hour lifecycle assessment; the current format has a 3-hour design module and a 5-hour deploy/operate/optimize module. Cisco says a new AI Deploy, Operate and Optimize module begins in June 2027; it is not yet part of the current exam as of this review. | Use lifecycle performance, dependencies and critical gates, while adding portable criterion-level evidence and cross-context transfer. |
| HackerRank | Its AI Fluency Evaluation analyses AI-assistant conversations and IDE activity using LLMs and a standard rubric across context quality, critical thinking and collaboration, assigning A/B/C/NA grades; the official documentation limits it to Projects question types with Advanced Evaluation and Proctor Mode enabled. Proctor Mode separately flags tab switching, unauthorized tools, face/object anomalies and code-editor conversation patterns for post-test review. | Treat this as a direct SOTA comparator. Benchmark its AI-collaboration rubric against blinded human ratings and real task outcomes. Process traces can support an assessment but do not independently establish competence or misconduct; require verified task output, candidate explanation, transfer and human adjudication. |
| Pearson VUE / OnVUE | Secure remote and test-centre delivery uses identity checks, webcam/microphone monitoring, room/environment checks and proctor workflows. | Praxis should apply risk-proportionate identity and execution controls, but measure whether each control adds decision validity enough to justify privacy, accessibility, connectivity and exclusion costs. |

Official product information:
- AWS: https://aws.amazon.com/certification/microcredentials/
- Microsoft: https://learn.microsoft.com/en-us/credentials/support/applied-skills-faq
- Cisco: https://learningnetwork.cisco.com/s/article/ccie-practical-exam-format
- HackerRank: https://www.hackerrank.com/
- Pearson VUE: https://www.pearsonvue.com/

Competitors already offer meaningful practical assessment, lifecycle labs, AI-fluency evaluation, proctoring and portable credentials. Praxis must not claim these mechanisms are unique. Its differentiation hypothesis is the integration of explicit claim scope, AI/tool conditions, criterion-level evidence, independent assessor authority, calibration, transfer, privacy and learner-authorized challenge across issuers and technology stacks. Compare actual product versions and matched assessment constructs; vendor feature lists do not establish comparative efficacy.



HackerRank official feature descriptions (reviewed 2026-12-16):
- AI Fluency Evaluation: https://support.hackerrank.com/articles/1773201418
- Proctor Mode: https://support.hackerrank.com/articles/5663779659
- AI Fluency is explicitly complementary to the other assessment metrics in HackerRank's own documentation. Praxis should independently test the calibration, fairness and predictive validity of any comparable model-generated judgment and never treat an interaction grade as authorship proof.

## Rust-first proof-verification candidates (research only)

The current Mycelix Identity zome workspace does not depend on a W3C SSI/Data Integrity implementation; its coordinator dependencies are HDK, local Mycelix crypto, and serialization. Before writing a cryptosuite implementation in-house, run the dedicated Holochain compatibility spike in issue #6912.

- SpruceID's \`ssi-data-integrity-suites 0.4.0\` documents an \`EdDsaRdfc2022\` implementation with \`CanonicalizeClaimsAndConfiguration\`, SHA-256 hashing, Multikey verification methods and EdDSA signing/verification. \`ssi-data-integrity-core 0.5.0\` describes itself as a VC Data Integrity 1.0 core; \`ssi 0.16.0\` offers modular VC/DID APIs. This is a strong candidate to evaluate, not a drop-in decision.
- Holochain integration must prove that a signer adapter can use the agent's authorized key, that DID/verification-method resolution is trusted, that JSON-LD contexts are pinned and available offline, and that the dependency graph builds under the existing \`wasm32-unknown-unknown\` / HDK 0.6.1 environment.
- The W3C RDFC processor conformance report lists the Rust \`sparq 0.1.8\` implementation at 86/86 test cases. However, the project describes itself as experimental and its canonicalization API as opt-in/non-default; it may be useful as an independent test oracle or candidate component only after security, API stability, resource limits and WASM compatibility review.
- The separate \`zkp-ld/rdf-canon\` Rust project describes itself as work-in-progress and not intended for production use. Do not select it solely because it passes a conformance test set.
- The W3C explicitly notes that passing its test suite does not imply complete conformance. Require independent implementation cross-checks, cryptosuite mutation tests, authority/status tests and an external security review.

References:
- SSI EdDSA suite: https://docs.rs/ssi-data-integrity-suites/latest/ssi_data_integrity_suites/struct.EdDsaRdfc2022.html
- SSI Data Integrity core: https://docs.rs/ssi-data-integrity-core/latest/ssi_data_integrity_core/
- SSI library: https://docs.rs/ssi/latest/ssi/
- W3C RDFC processor report: https://w3c.github.io/rdf-canon/reports/
- sparq: https://github.com/sparq-org/sparq
- zkp-ld/rdf-canon: https://github.com/zkp-ld/rdf-canon
- W3C RDFC-1.0 security considerations: https://www.w3.org/TR/rdf-canon/#security-considerations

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
- W3C Working Group activity and publication status: https://www.w3.org/TR/ and https://www.w3.org/groups/wg/vc/publications/


### December 2026 interoperability watchlist

- VCDM 2.1 is still a Working Draft (latest listed publication 2026-12-13); the Working Group charter lists 2027-04-01 as its expected completion date. Continue to target the VCDM 2.0 Recommendation for the stable profile and isolate compatibility changes behind an adapter.
- Data Integrity EdDSA Cryptosuites 1.1 was updated on 2026-12-15 as a Working Draft. It describes RDFC and JCS canonicalization variants for Ed25519 as well as newer Ed448 suites. Do not implement draft-specific cryptosuite semantics as a production dependency until the standards status and independent implementations mature.
- The 1EdTech portal currently lists Open Badges 3.0 and CLR 2.0 as Final, while the Assessment Extension 2.0 and Issuer Accreditation Extension 2.0 remain Public Draft. Keep core portable credential exchange separate from draft extensions.

### State of research on GenAI assessment

A systematic review published on 2026-10-16 screened 72 empirical studies from 2024–2026 across 24 countries and 20 disciplines. It found process-oriented, authentic and oral/dialogical assessment designs among the major responses to GenAI; qualitative methods were the most common. This is useful evidence of field direction, not proof that one design produces better hiring validity or lower error rates. Praxis therefore needs preregistered matched comparisons, prospective work outcomes, blinded ratings and confidence intervals rather than claims of superiority based on design adoption.

Reference: Crompton & Burke (2026), *Higher education assessments in the age of GenAI: a systematic review*, https://doi.org/10.1186/s41239-026-00627-4

### Occupational taxonomy versions

Use versioned occupational taxonomies and retain the exact version used for each crosswalk. O*NET 31.1 is the December 2026 production release; ESCO v1.2.1 is the Commission's current listed release (December 2025). Crosswalks should preserve source concept IDs, dataset versions, mapping method and reviewer status; taxonomy alignment is not evidence of performance.
- O*NET 31.1: https://www.onetcenter.org/db_releases.html
- ESCO v1.2.1: https://esco.ec.europa.eu/en/about-esco/escopedia/escopedia/esco-v121
