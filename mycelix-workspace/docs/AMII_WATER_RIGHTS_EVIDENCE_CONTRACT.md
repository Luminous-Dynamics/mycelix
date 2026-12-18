# AMII Water Rights, Allocation and Environmental-Flow Evidence Contract

**Status:** Research RFC / no schema migration yet  
**Owner:** Mycelix water-steward domain  
**Related issue:** https://github.com/Luminous-Dynamics/mycelix/issues/7083  
**Branch:** `research/amii-water-rights-evidence-v0-1`

## 1. Purpose

The Luminous Adaptive Maritime Infrastructure (AMII) programme requires a defensible water-governance evidence model for prospective ports, industrial precincts and an elevated city.

The Northern Cape is water-constrained. A technical water-balance model cannot establish legal entitlement, and a Mycelix entry cannot create or prove a statutory water allocation merely because it is replicated in a distributed hash table.

This RFC keeps four different kinds of truth separate:

1. **Legal authority:** what a competent public authority has authorised, with its conditions, validity, suspension and revocation.
2. **Rights-holder claim:** what a community, individual, operator or organisation asserts about a right or customary interest.
3. **Physical resource evidence:** observed and modelled water availability, quality, seasonal reliability, drought yield and environmental-flow requirements.
4. **Actual use:** measured abstraction, discharge, return flow and consumption.

They may inform each other, but they are not interchangeable.

## 2. Existing water-steward model

The current water-steward integrity zome already has:

- `Watershed` with a boundary, area, stewardship type and primary source type;
- `WaterRight` with holder, right type, authorised volume in litres, priority date, conditions, status and transferability;
- `RightTransfer` with volume in litres, transfer type, parties, approval field and timestamp;
- `WaterDispute` with parties, dispute type, evidence references, status and resolution.

The current `RightStatus` includes Active, Suspended, Revoked, Transferred and Expired.

This is a meaningful base. The proposal is not to create a second water-rights domain or break existing entry compatibility. It is to add linked evidence and clarify the semantics of current records.

## 3. The critical epistemic state machine

Use explicit status transitions; never infer stronger authority from a weaker state.

| State | Meaning | What it does not mean |
|---|---|---|
| `CLAIMED` | A participant has submitted a claim or copy of an instrument. | Not a verified legal allocation. |
| `SOURCE_VERIFIED` | The issuer/source has been independently matched to an authoritative source or authenticated instrument. | Not proof that current conditions, volume or validity remain unchanged. |
| `INDEPENDENTLY_REVIEWED` | A competent, independent reviewer has checked holder, location, source, purpose, volume, period, conditions and temporal status. | Not a substitute for the issuing authority's legal status. |
| `DISPUTED` | A material claim, boundary, holder, allocation or condition is contested. | Not a basis to assume the larger volume or more permissive condition. |
| `CONFLICTED` | Two or more source records cannot currently be reconciled. | Not a pass. |
| `SUSPENDED` | The issuing authority or legally valid instrument suspends the entitlement. | Not usable allocation. |
| `REVOKED` | The authority has revoked the entitlement. | Not usable allocation. |
| `EXPIRED` | The stated validity period has elapsed. | Not usable allocation. |
| `SUPERSEDED` | A newer instrument replaces the prior instrument. | Historical evidence must not be silently deleted. |

An on-chain/DHT record may preserve who asserted a claim, which evidence was reviewed, and when a status changed. The issuing authority remains the source of legal status. DHT consensus proves replicated agreement about a record, not the legal validity of the underlying licence.

## 4. Evidence record proposal

Prefer a linked `WaterAuthorityInstrumentEvidence` record over immediately expanding every `WaterRight` field. The linked record should be versioned and migration-compatible.

Required fields to design:

### Instrument identity
- stable evidence ID;
- issuer / competent authority identifier;
- instrument type (licence, general authorisation, court order, customary/right-holder evidence, other);
- official reference or registry identifier;
- source URI or document locator;
- version / issue number;
- instrument digest and signature/authentication evidence where available.

### Scope
- watershed / water-management-area identifier;
- point or polygon of abstraction / use;
- return-flow and discharge locations;
- horizontal CRS and coordinate datum;
- water-source type (surface, groundwater, municipal, rainwater, recycled, desalinated, other);
- purpose / use category;
- holder identity and any co-holders.

### Quantity and units
- authorised maximum rate, with explicit unit (e.g. L/s or m³/s);
- authorised volume with explicit unit (e.g. m³/day, m³/month or m³/year);
- period / accounting interval;
- seasonal or drought restrictions;
- metering point and measurement obligations.

The existing `u64 volume_authorized_liters` is not sufficient to express a rate, accounting period, seasonal cap or uncertainty. A migration should preserve legacy values and add explicit normalised SI fields with a declared conversion and period. Never guess a period from a bare volume.

### Conditions and time
- effective-from timestamp;
- expiry timestamp, if any;
- conditions and monitoring obligations;
- restriction / curtailment triggers;
- suspension, revocation and supersession references;
- retrieval/verification timestamp and evidence freshness policy.

### Provenance and review
- source custodian;
- acquisition timestamp;
- source version;
- SHA-256 digest of immutable source bytes;
- authentication method / signature verification result;
- reviewer identity and role;
- explicit reviewer independence from submitter/custodian;
- uncertainty / unresolved issue statement;
- links to dispute and remedy records.

## 5. Separate physical allocation from legal entitlement

A water allocation ledger must not say that all legally authorised water is physically available.

The regional resource calculation should be a separate evidence object with at least:

- measured flow / abstraction / storage, sensor identity and calibration;
- hydrological model version, inputs, boundary conditions and validation;
- drought yield and climate scenario;
- water quality / treatment constraints;
- environmental-flow / ecological reserve requirement;
- existing lawful users and their priority / conditions;
- conveyance and treatment losses;
- return flow and downstream impact;
- uncertainty interval and temporal resolution.

A planning system may calculate a provisional residual, but it must never turn that calculation into a legal right.

A simplified accounting concept is:

```text
potential residual resource
  = legally available resource under current conditions
  - existing lawful allocations / required reserves
  - required environmental flows
  - non-recoverable losses
```

This is a conceptual ledger, not a substitute for the applicable legal method, hydrological model or competent-authority determination. Avoid double-counting return flows and do not assume all return water is reusable at the same quality or location.

## 6. Environmental flows and community rights are hard constraints

Environmental-flow requirements must be represented as constraints and authoritative evidence, not merely another stakeholder claim or weighted optimisation preference.

Community, customary and livelihood rights require their own evidence and dispute pathways. Consultation is not automatically consent. Record:
- affected right-holders and uses;
- seasonal access and dependency;
- material impacts and dissent;
- remedy, compensation or avoidance commitments;
- review / appeal path;
- closure status and independent verification.

An unresolved material rights conflict remains a blocker for an investment decision.

## 7. Measurement and reporting model

Keep these quantities separate:

- permitted rate;
- permitted period volume;
- metered abstraction;
- metered discharge;
- return flow;
- net consumption;
- treated/reclaimed water delivered;
- water-quality class;
- environmental-flow requirement;
- observed receiving-water condition.

Every metric must have an explicit unit, interval, measurement method, uncertainty and source. No dimensionless normalised value should be presented as a physical water volume or legal entitlement.

Symtropy's proposed SI-unit water-budget module should own physical accounting; Mycelix should preserve authority, claims, review, dispute and provenance; Sol Atlas should own spatial/catchment evidence; Symthaea may model scenarios but cannot authorise an abstraction or self-certify legality.

## 8. Negative-control test suite

A first migration/validation suite must include:

1. A claim without an issuer source remains `CLAIMED`.
2. A verified copy whose licence has expired cannot support current available allocation.
3. A suspended/revoked right cannot be counted as usable entitlement.
4. Missing quantity unit or accounting period is invalid/incomplete.
5. Two instruments conflict on holder, location, volume or period -> `CONFLICTED`.
6. Reviewer equals submitter/custodian -> independent review not satisfied.
7. Drought restriction reduces the current available amount without rewriting the original licence.
8. Environmental reserve cannot be silently allocated to the project.
9. Legal entitlement does not prove physical yield, water quality or reliable delivery.
10. Observed abstraction above entitlement raises an exception; it does not update the entitlement.
11. Missing measurement or stale sensor data remains unknown, not zero.
12. Recycled / desalinated water is not counted as freshwater catchment yield.
13. Superseded instruments remain queryable as historical evidence.
14. Dispute resolution does not erase the original source records or dissenting evidence.
15. Unit conversions preserve quantities and explicitly identify time periods.

## 9. Acceptance criteria

- Backwards-compatible migration plan for existing `WaterRight` entries.
- No legal status inferred from DHT agreement alone.
- Explicit units and periods for all volumes and rates.
- Authority identity and instrument scope are verifiable.
- Expiry, suspension, revocation and supersession are preserved.
- Water-right evidence, physical resource evidence and observed use remain separate.
- Material community/rights conflicts remain visible blockers.
- Adversarial tests prove that missing, stale, disputed or revoked evidence cannot increase usable allocation.
- Legal/regulatory interpretation is reviewed by qualified South African water-law specialists and the competent authority.

## 10. South African applicability

This RFC does not encode a universal water-rights regime. South African National Water Act requirements, water-use authorisations, water-management-area and catchment arrangements, environmental reserve determinations, customary/community rights and applicable municipal obligations require jurisdiction-specific review.

No Mycelix schema change should be treated as establishing a water entitlement. The Department of Water and Sanitation and other competent authorities remain authoritative for their respective instruments and determinations.

## 11. Related Luminous work

- Sol Atlas candidate and watershed atlas: https://github.com/Luminous-Dynamics/sol-atlas-leptos/issues/1045
- Symtropy physical water accounting: https://github.com/Luminous-Dynamics/symtropy/pull/8260
- Mycelix water-rights evidence RFC: https://github.com/Luminous-Dynamics/mycelix/issues/7083

## References

- South African National Water Act, 1998: https://www.gov.za/documents/national-water-act
- Department of Water and Sanitation: https://www.dws.gov.za/
- National Coastal Management Programme 2026–2031: https://www.gov.za/sites/default/files/gcis_document/202610/55542gon8009.pdf
