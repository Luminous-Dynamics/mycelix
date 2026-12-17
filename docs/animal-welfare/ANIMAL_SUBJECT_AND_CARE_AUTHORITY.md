# Animal subject identity, care authority and provenance

Status: integration design, 17 December 2026
Target repository: Luminous-Dynamics/mycelix
Scope: reuse Mycelix Identity, Credentials, Revocation and existing Commons/Care structures. This is not a production-ready hApp specification.

## 1. Core distinction: animal subject is not a signing agent

Do not issue a default DID:mycelix identity to an animal as though it can sign, hold a key, consent, delegate authority or accept terms.

Use distinct concepts:

- Animal subject: the living being whose care and welfare are recorded.
- Human agent: guardian, owner, foster carer, veterinarian, shelter worker or researcher.
- Organization agent: veterinary practice, shelter, farm, sanctuary or regulator.
- Authority relationship: a scoped, time-bounded grant from an authorized human/organization role.
- Source identifiers: microchip, registry, practice number or local identifier, each with issuer, namespace, confidence and evidence.

The animal subject identifier is opaque and stable within the relevant care network. It may have multiple external identifiers. Matching external identifiers must be probabilistic/verified and reversible; never auto-merge distinct animals solely on name, breed, color or approximate date of birth.

## 2. Reuse existing Mycelix capabilities

- Identity DID registry: represent human and organization agents.
- Credential schema and verifiable credentials: professional roles, organization affiliation, training and validated authority.
- Revocation: withdraw a compromised, expired or superseded credential.
- Commons/Care: reuse existing care concepts rather than creating a parallel care ledger.
- Attribution/provenance: record who authored, imported, transformed or attested to an event.

A future animal-care schema may define subject references and care event types, but first map the existing Commons/Care entry types and governance requirements.

## 3. Event envelope

Every care or observation event should preserve:
- event ID and content hash;
- animal subject reference and source identifier assertions;
- event time and recording time (separate);
- authoring agent DID and credential reference;
- recorder role and organization;
- event kind: observation, care administration, veterinary assessment, intervention, transfer, correction or adverse event;
- source system and source record ID;
- original payload hash plus transformation lineage;
- recipient-scoped access grant and purpose;
- correction/supersession link (do not silently overwrite history);
- provenance/adjudication status.

Do not write a single mutable "current welfare score" into the identity record.

## 4. Authority and consent model

Authority must be:
- purpose-scoped (care handoff is not research reuse);
- recipient-scoped (export to Practice B does not imply export to Practice C);
- field/category-scoped where feasible;
- time-bounded and revocable;
- evaluated at read/export time, not merely when the event was captured.

Animal guardianship is not blanket authority to conceal evidence of serious welfare risk. Legal safeguarding obligations and local animal-welfare law must be handled by qualified policy and legal review; this document does not define legal duties.

Because animals cannot provide human-style informed consent, minimize collection, avoid unnecessary surveillance and record the responsible human/organization basis for any observation or intervention.

## 5. Privacy and safety

- Keep exact location of vulnerable animals private by default.
- Do not place public microchip numbers, guardian contact details or veterinary records in an unrestricted DHT.
- Prefer selective disclosure and recipient-scoped encrypted payloads.
- Publish revocation/status metadata without leaking clinical details.
- Ensure correction and deletion workflows are compatible with legal retention obligations.

## 6. Integration sequence

1. Inventory existing Commons/Care, Identity, Credential and Revocation entry types.
2. Write mapping tests before adding any new zome.
3. Create a versioned AnimalSubject reference schema and CareEvent envelope.
4. Add two-agent tests for recipient-specific grants, revocation, replay and correction.
5. Add integration tests for handoff between two care organizations.
6. Only then consider UI or deployed hApp changes.

## 7. Acceptance criteria

- An animal is never treated as the signing authority for its own record.
- Guardian and professional credentials are distinct and revocable.
- Wrong-recipient exports are rejected.
- Expired/revoked grants fail closed.
- Corrections preserve prior event hashes and supersession links.
- Replayed events have zero duplicate side effects.
- Subject matching ambiguity produces a hold, not an automatic merge.
- Multi-agent tests exercise DHT validation, not only single-agent business logic.

## Standards references

- HL7 FHIR R5 veterinary care: Patient animal extension and RelatedPerson client: https://hl7.org/fhir/R5/patient.html
- W3C PROV-O: https://www.w3.org/TR/prov-o/
- W3C Verifiable Credentials Data Model 2.0: https://www.w3.org/TR/vc-data-model-2.0/
