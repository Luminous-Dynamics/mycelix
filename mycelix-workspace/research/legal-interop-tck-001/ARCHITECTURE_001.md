# Legal interoperability TCK — architecture v0.1

## 1. Three independent planes

### A. Permission plane (#5215)

The permission object binds an exact source-content SHA-256 in addition to version and exact terms digest. The transformation input digest must equal the permission-bound content digest; a mapping cannot silently operate on a different source snapshot. The permission object also binds:
- exact publisher/source/content identity and version;
- exact terms version and digest;
- requested operation, purpose, deployment class and territory;
- decision ALLOWED / DENIED / UNKNOWN;
- grant scope and validity interval;
- whether the terms snapshot remains current.

Permission is operation-specific. Manual discovery is not automated retrieval; retrieval is not indexing; evaluation is not training; evaluation is not redistribution. UNKNOWN is not an implied grant.

### B. Transformation plane (#1112)

The transformation receipt binds:
- source and target profile/version;
- source content digest and mapping implementation/version/digest;
- each source field's exact treatment: preserved, normalized, narrowed, widened, unmapped or dropped;
- synthesized fields, ambiguity and conflicts;
- explicit loss class.

The TCK prevents:
- UNKNOWN → FALSE;
- dropping a reservation, qualifier, namespace, timezone or effective-time;
- inventing equivalence using an AI guess;
- calling a schema-valid or round-tripping transform legally or authoritatively equivalent.

`REPRESENTATION_ONLY` is a ceiling, not a legal-equivalence claim.

### C. Instrument-status plane (#1069)

The status evidence binds an exact instrument-content digest and status-source digest in addition to the stable instrument identifier. A valid status record must have a coherent verified-at/currentness interval. The status evidence binds an exact instrument-content digest and status-source digest in addition to the stable instrument identifier. A valid status record must have a coherent verified-at/currentness interval. The status evidence binds:
- exact instrument identifier and class;
- authoritative status source and jurisdiction;
- signature/entry-into-force/enactment/expiry status;
- local enactment where a model law is involved;
- reservations/declarations and territorial extension coverage;
- verified-at and currentness interval.

The consumer may learn that an instrument is signed but not in force, not enacted locally, expired, or in conflict. It may not infer that it governs a particular transaction or dispute. Matter-specific applicability remains NOT_ASSESSED / INDETERMINATE in this TCK.

## 2. No cross-plane promotion

The TCK returns each axis separately:
- permission: PERMITTED_FOR_DECLARED_OPERATION / DENIED / INDETERMINATE / REVIEW_REQUIRED / REJECTED;
- translation: REPRESENTATION_ONLY / LOSS_DISCLOSED / CONFLICT_PRESERVED / INDETERMINATE / UNSUPPORTED / REVIEW_REQUIRED / REJECTED;
- authority status: STATUS_REVIEWED / INDETERMINATE / REVIEW_REQUIRED / REJECTED.

There is no composite pass/fail and no axis grants another axis's claims. A source can have STATUS_REVIEWED while model evaluation remains DENIED. A permitted local transform can be PARTIAL. A lossless transform of a secondary source does not make it official. A permission grant does not make a treaty in force.

## 3. Conservative semantics

- UNKNOWN or CONFLICT status is not converted into absence or negative proof.
- Stale source terms require review before new operations.
- Expired permissions are rejected for the requested as-of time.
- Field-accounting must form a complete, disjoint partition of source fields.
- Narrowing and partial mapping are reported as loss, not silently accepted as lossless.
- Widening requires review.
- Ambiguous mappings remain indeterminate.
- Conflicts remain explicit when the target can preserve them.
- Missing reservations or territorial extension evidence requires review.
- Later-recorded authority status cannot leak into an earlier as-of question.

## 4. Data minimization and source terms

This first TCK uses synthetic fixtures only. It must not ingest real legal corpora until source-specific permission has been reviewed for discovery, retrieval, processing, caching, indexing, model evaluation, training, quotation/display and redistribution separately.

Do not put raw legal text, protected records or personal case facts in public permission/custody receipts. References and digests are sufficient for the synthetic contract.

## 5. Standards and external systems

Use AKN for structured legal-document exchange, ELI for publisher-provided legislation identifiers/metadata and LegalRuleML for optional reviewed normative representations. Do not invent replacement document or citation standards.

Commercial legal AI products may provide research or drafting. This TCK qualifies provenance/permission/fidelity/status handoffs around any source or output, not the quality of their legal work product.

## 6. Nonclaims

No licensing determination, copyright opinion, lawful-access conclusion, source authenticity, truth, legal equivalence, authority equivalence, matter applicability, compliance, legal advice, treaty enforceability, or execution authority is established by a TCK pass.
