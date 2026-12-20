# Peppol billing profile calendar v1.1

**Snapshot date:** 2026-12-16  
**Status:** source-pinned release calendar; not an invoice validator, conformance certificate, or legal applicability decision.  
**Owner:** Mycelix Finance / FIN-ACC-INTEROP-001 (#5793); semantic interoperability remains owned by #6610 / draft PR #6611.

## Critical scope correction

The OpenPeppol post-award schedule labels Peppol BIS Billing 3.0 and its hotfix as **EU** scope, while it separately lists PINT BIS Billing 1.1.3 and 1.1.4 as **Global** base models. A global PINT base is not a substitute for a jurisdiction-specific PINT localization. Therefore this calendar no longer exposes a single generic `Peppol current version` result. It records profile families and requires explicit jurisdiction/localization resolution.

For an organization in South Africa, the EU BIS Billing 3.0 calendar must not be assumed applicable merely because it participates in Peppol or exchanges an invoice. The registry currently has no ZA-specific Peppol localization qualified; the result must remain unsupported/indeterminate unless a source-pinned applicable profile is provided. The separate SARS VAT Modernisation profile remains pending.

## EU Peppol BIS Billing 3.0 release calendar

| Version | Release date | Schedule publication date | Mandatory use from | Mandatory use through |
|---|---:|---:|---:|---:|
| 3.0.20-hotfix | 2026-01-27 | 2026-01-27 | 2026-02-23 | 2026-08-16 |
| 3.0.21 | 2026-05-20 | 2026-05-20 | 2026-08-17 | 2026-12-13 |
| 3.0.22-hotfix | 2026-10-28 | 2026-11-23 | 2026-12-14 | 2027-02-21 |
| 3.1.0 | 2026-11-23 | 2026-11-23 | 2027-02-22 | open-ended in this snapshot |

As of 16 December 2026, 3.0.22-hotfix is the EU BIS Billing 3 mandatory-use calendar entry. Version 3.1.0 is published but its mandatory date is in the future. OpenPeppol's 3.1.0 release notes identify validation artefact version 1.3.17, published 9 October 2026. The 3.0.22 hotfix updates UBL rule `PEPPOL-EN16931-P0112`: type code 384 is permitted for German/German or Slovak/Slovak parties; codes 326 and 389 are restricted to German/German parties in that rule.

The `release_date` and `schedule_publication_date` are separate because the hotfix release notes state 28 October while the post-award schedule lists 23 November as its publishing date. Do not silently collapse distinct source date meanings.

## Global PINT BIS Billing base calendar

| Global base version | Publication date | Mandatory use from | Mandatory use through |
|---|---:|---:|---:|
| PINT BIS Billing 1.1.3 | 2026-06-08 | 2026-09-07 | 2027-03-07 |
| PINT BIS Billing 1.1.4 | 2026-12-07 | 2027-03-08 | open-ended in this snapshot |

PINT is a global base model used to support jurisdictional specializations. Selecting its current global base does not identify the correct national/local profile, prove local adoption, or qualify the participant. The registry therefore returns `localization_required` until a separately source-pinned jurisdictional specialization and validator bundle are admitted.

This calendar intentionally does not attempt to exhaustively list every Peppol profile family: self-billing, PINT-EU, PINT A-NZ, PINT Singapore, PINT Malaysia, PINT UAE and other specializations have their own profiles, versions and applicability. Unknown profile IDs fail closed.

## Date semantics and applicability

The schedule dates describe profile publication and mandatory-use dates. They do not establish a universal invoice-issue-date resolver. A production decision must bind:

- exact Peppol BIS family and profile identifier;
- participant network, access-point/SMP registration and counterparty context;
- jurisdiction and any localization/CIUS;
- conformance date and network rules applicable to those participants;
- document type and syntax (UBL or CII);
- exact rule/codelist bundle, validator implementation and SHA-256 digests;
- source publication/retrieval provenance.

The helper only resolves a **calendar candidate** for an explicit family, jurisdiction and caller-supplied conformance date. It never selects from invoice issue date alone and never grants a conformance-ready result while official artefact digests are absent.

## UBL 2.5 is separate

OASIS UBL 2.5 is an OASIS Standard dated 12 August 2026 and includes document types such as Invoice Status Request and Invoice Status Response. It is not automatically a Peppol BIS profile, a PINT localization or a jurisdictional tax regime. Generic UBL 2.5 syntax validation cannot establish Peppol, EN 16931, CIUS or tax conformance.

## South African VAT Modernisation is separate and pending

SARS describes a proposed Digital VAT Model combining e-invoicing, secure invoice exchange and e-reporting in a five-corner architecture. Its FAQ describes a multi-year process through consultation, design, testing and pilots; it says the final data requirements and safeguards depend on consultation, legislation and detailed design. The consultation FAQ's indicative rollout remains conditional on approvals and readiness. The current registry therefore records `SARS_VAT_MODERNISATION_ZA` as `regulatory_profile_pending`, with no final technical profile, validation-artifact bundle or accreditation digest.

Do not equate SARS VAT Modernisation with Peppol BIS or PINT. Peppol use by a South African organization, if applicable to its particular network/trading context, would not by itself establish SARS compliance. Likewise, a future SARS profile does not establish Peppol conformance.

## Non-equivalences

```text
EU BIS Billing calendar candidate
  != global Peppol applicability
PINT global base version
  != jurisdictional PINT localization
UBL 2.5 syntax-valid
  != Peppol BIS/PINT conformance
Peppol conformance
  != SARS VAT Modernisation compliance
invoice response
  != bank settlement
payment initiation/status
  != final settlement or legal discharge
invoice validity
  != delivery, acceptance, accounting recognition or correct VAT treatment
signature authentication
  != truth of the underlying commercial claim
```

## Qualification targets

The offline validator tests: EU BIS release boundaries; global PINT base boundaries; wrong-jurisdiction rejection; PINT localization requirement; SARS non-substitution; UBL non-equivalence; missing artifact digest; unknown profile fail-closed behavior; contiguous schedule intervals; and JSON Schema Draft 2020-12 validation. These are registry/software checks only.

No conformance claim is made until the relevant official profile, jurisdiction, validator/rule bundle, participant registration and source digests are independently pinned and tested.

## Official sources

- OpenPeppol, [BIS Billing v3 release notes](https://docs.peppol.eu/poacc/billing/3.0/release-notes/) — 3.0.20-hotfix, 3.0.21 and 3.0.22-hotfix.
- OpenPeppol, [upcoming BIS Billing release notes](https://docs.peppol.eu/poacc/billing/3.0/upcoming/release-notes/) — 3.1.0 publication, mandatory date and validation artefacts.
- OpenPeppol, [post-award documentation schedule](https://peppol.org/documentation/technical-documentation/post-award-documentation/) — EU and global profile family scope and effective dates.
- OpenPeppol, [PINT Billing current base](https://docs.peppol.eu/poac/pint/) and [upcoming PINT Billing](https://docs.peppol.eu/poac/pint/upcoming/).
- OASIS, [UBL 2.5 Standard](https://docs.oasis-open.org/ubl/UBL-2.5.html).
- SARS, [VAT Modernisation FAQs](https://www.sars.gov.za/types-of-tax/value-added-tax/vat-modernisation/frequently-asked-questions-on-vat-modernisation/) and [consultation page](https://www.sars.gov.za/types-of-tax/value-added-tax/vat-modernisation/).

## Non-claims

This snapshot is not a Peppol validator, certified access point, participant registry lookup, legal applicability engine, SARS adapter, tax determination, accounting treatment, payment settlement verifier or conformance certificate. Source schedules and artifacts must be refreshed before use in any real participant workflow.
