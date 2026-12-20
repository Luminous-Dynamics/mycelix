# Public Realm Boundary and Cross-System Integration Addendum v0.1

**Status:** documentation-only companion to HOUSING-AMENITY-COMMONS-001 #6328 / draft PR #6329  
**Spatial consumer:** Sol-Atlas SHARED-AMENITY-COMMONS-001 #940 / draft PR #941  
**Other consumers:** CityMaker #549, reference district #615/#616, public-space safety #591/#592, landscape metrics #197, Living-City PR #5035, Symtropy CITYKIT #3768

## 1. Purpose

The shared-amenity operating contract in #6328/#6329 correctly treats a common facility as a service-producing asset with accountable rights, beneficiaries, capacity, access policy, operator, finance, reserve, maintenance, lifecycle state and handback.

This addendum clarifies a critical distinction before the operating contract is consumed by urban public-space planning:

**A resident/member shared amenity is not the same legal or operational thing as publicly accessible civic open space.**

A housing cooperative may govern its shared workshop, community kitchen or guest suite under its valid constitution and property arrangements. It cannot use a membership rule, token, reservation system or ordinary governance vote to silently convert public space, a public easement, or a municipal facility into private member-only property. The exact legal title, tenure, public rights and statutory authority remain external authoritative evidence.

## 2. Distinguish four access/ownership contexts

| Context | Typical example | Access basis | Mycelix role |
|---|---|---|---|
| Private household provision | private garden, household workshop | household/property rights | record only where an authorized owner contract requires it |
| Resident/member shared property | co-op hall, shared laundry, workshop, guest suite | valid property/lease/constitution + beneficiary policy | governance, membership, financial, maintenance and authorized booking evidence |
| Public civic space/facility | public park, public square, municipal library, public sports ground | applicable public title, law, municipal/operator policy and accessibility obligations | record authorized stewardship/operational evidence only where the relevant owner contract supports it; never invent title or permit |
| External provider | commercial gym, nonprofit library, school facility with community hours | provider's verified terms, schedule, eligibility, price and capacity | consume verifiable service/offer evidence where authorized; no assumed entitlement |

Do not merge these classes into a single "commons" access rule.

## 3. Existing owner boundaries

### Mycelix owns authorized institutional/operational evidence

The #6328 contract composes existing Mycelix owners rather than creating parallel systems:

- `housing-clt`: community land trust and tenure structures;
- `property-registry`, `property-commons`, and related property owners: asset/property records and common-property context;
- `housing-membership`: cooperative/member status;
- `housing-governance`: proposals and authorized decisions;
- `housing-finances`: charges, budgets, reserves and payments;
- `housing-maintenance`: requests, work orders and inspections;
- `space`: private spaces, capability-based membership and shared-resource bookings/schedules;
- `resource_mesh`: source-scoped observations such as water, power, temperature, humidity and air quality;
- water and food owners: water capture/quality/flow and production/distribution evidence where registered and applicable.

The role of each record is bounded. An event or receipt does not establish a deed, building approval, operator licence, safe capacity, physical commissioning, or completed service.

### Sol-Atlas owns spatial planning and distribution

Sol-Atlas #940/#941 compares private, central-shared, distributed-shared, hybrid and external provision. It owns the read-only spatial projection: locations, access networks, catchments, alternatives, distributional gaps and spatial public-realm indicators.

It must not create another title registry, reservation engine, finance ledger, maintenance system, or resident-priority allocator.

### Symtropy owns scoped physical/process evidence

Symtropy #3768 and specialist qualified solvers provide bounded capacity, resource, physical and process feasibility evidence. A nominal room area or booking limit is not a fire, structural, accessibility, acoustic, water-quality or operational capacity approval.

### Symthaea proposes; it does not authorize

Design optimisation and facility selection can generate alternatives and forecasts. Authority to change access policy, spend reserves, close a facility, or accept safety-critical work remains with the authorized human/institutional roles and applicable professionals.

## 4. Repository audit notes and current claim limits

The current `mycelix-commons/dna/dna.yaml` registers `space` and `resource_mesh` in the Commons DNA. The `space` zome models private/group spaces, membership/capability access, resource bookings and recurring schedules. Its coordinator's `book_resource` path validates space membership and creates a `Pending` booking. That call alone is not evidence of capacity arbitration, conflict-free reservation under concurrent agents, commissioning, or service delivery; those claims require complete integrity/concurrency review and owner-native tests.

The `resource_mesh` zome records sensor readings/alerts/forecasts. Sensor presence is not calibration, metrology, public-health compliance, building commissioning or proof that a space is comfortable or safe.

The repository also contains source directories such as `community-calendar` and `tool-library`; they do not appear in the currently inspected Commons DNA registration list. Do not treat a source directory as an integrated/deployed capability until manifest registration, build, integration tests and exact-head receipts establish that state.

The root Mycelix README marks the project pre-alpha and cautions that many domains have not yet been exercised with real multi-agent integration tests. The claim ceiling must remain per-owner and per-feature.

## 5. Functional-unit and access semantics

Use amenity-specific functional units. Examples below are candidates for owner review, not approved universal units:

- `ACCESSIBLE_SHARED_ROOM_HOUR`;
- `ACCESSIBLE_SHARED_KITCHEN_HOUR` (access to kitchen/equipment, not meals delivered);
- `ACCESSIBLE_STUDY_SEAT_HOUR`;
- `QUALIFIED_WORKSHOP_STATION_HOUR`;
- `SPORTS_COURT_HOUR`;
- `GUEST_SUITE_NIGHT`;
- `SHARED_LAUNDRY_MACHINE_CYCLE`;
- `PRODUCTIVE_LANDSCAPE_OUTPUT` with declared output unit, period and beneficiary scope;
- `PUBLIC_OPEN_SPACE_ACCESS_HOUR`, only where an agreed assessment method and provider/authority evidence define the unit.

Keep "available", "bookable", "booked", "occupied", "completed", "closed", "under maintenance", "unknown" and "not commissioned" as different states. A booking is not completed service. A space being open is not proof that a resident can access it; an accessible route, lawful eligibility, opening period, price/fee, capacity and the required duration must align.

For public civic spaces, no membership credential should be required unless the applicable lawful operator policy requires a specific, proportionate control (for example a capacity-managed event). Do not collect personal histories merely to count public-space use.

## 6. Multifunctionality and operating-cost accounting

Multifunctionality can reduce duplicated capital and unlock more uses, but only when the activities are compatible.

For each proposed combination, require an owner/professional disposition:
- concurrent co-use qualified;
- time-sharing only with validated changeover, cleaning, inspection and storage;
- physical separation required;
- not supported.

The relevant checks may include egress, occupant load, accessibility, acoustic separation, ventilation, hygiene, child safeguarding, equipment guarding, operator competence and emergency shutdown. An asset's generic classification as "multipurpose" cannot satisfy these checks.

The full cost of service must remain visible:
- staffing and operator costs;
- cleaning, consumables and utilities;
- insurance, security and administration;
- maintenance, inspection and recommissioning;
- replacement reserves and end-of-life;
- land/building opportunity cost and financing;
- volunteer/stewardship labour, separately quantified.

Do not treat unpaid resident labour as zero-cost operating capacity or use it to replace qualified or legally required work. Publish cost per open service-hour and per delivered/used service unit separately; neither should become a single opaque "commons efficiency" score.

## 7. Privacy, inclusion and anti-capture

- Public projections should contain only the minimum aggregate data needed for access, service and lifecycle decisions.
- Never publish household-level usage histories, precise individual movement traces, inferred sensitive attributes, or identity-linked observations for general public-space analytics.
- Use voluntary/anonymous surveys and privacy-preserving aggregate counts where possible.
- Distinguish public access, resident/member access, paid access and invitation/bookable access in the owner record and spatial projection.
- Preserve affordability/hardship rules, appeals, accessible alternatives and declared beneficiary floors.
- Separate legal title, stewardship, operator, decision authority, contributors, members and beneficiaries.
- A contributor's financial stake must not automatically grant superior public access or unilateral control.
- Asset lock, transfer, encumbrance, closure and handback follow the actual legal/constitutional authority; software events only evidence the authorized process.

## 8. Integration contract

The cross-system composition should remain:

```text
Mycelix: authorized asset / access / finance / reserve / maintenance evidence
    + Symtropy: scoped physical capacity / resource / condition evidence
    + Symthaea: proposed alternatives and forecast hypotheses
    -> Sol-Atlas: read-only spatial access / provision / public-realm comparison
    -> Mycelix Living-City: aggregate, scope-bound resource and outcome accounting
```

Every composition binds exact owner references, scope, revision, time interval, functional unit and evidence state. Missing/stale/revoked/wrong-scope inputs stay UNKNOWN/BLOCKED/NOT_COMPARABLE. A synthetic PASS is not real-world facility qualification.

## 9. Proposed follow-on review questions

These are review questions for #6328/#6329, not declarations that code already implements them:

1. How is resource capacity represented independently of a human-readable `resource_name`?
2. What owner-native mechanism prevents double booking under concurrent requests, rather than only checking a prior read?
3. Which authority changes `Pending` to `Confirmed`, and what evidence binds that decision to current capacity and operating status?
4. How are safety closure, maintenance, inspection and recommissioning reflected in bookable availability?
5. Can public open-space access be represented without creating an artificial membership gate?
6. How are access fees, hardship waivers, free public hours and beneficiary floors evidenced?
7. How are service-unit delivery, actual use and non-use distinguished without person-level tracking?
8. How does the system record maintenance funding, reserve adequacy and handback without duplicating the housing finance/maintenance owners?

This addendum does not change any existing schema or Rust behaviour. Any follow-on code must be scoped to an owner-approved gap and pass exact-head, adversarial and multi-agent tests.

## 10. References

- Sol-Atlas #940 / PR #941: spatial provision comparison and public amenity access.
- Sol-Atlas #591 / PR #592: resident safety/CPTED and life-safety.
- Sol-Atlas #197: evidence-linked landscape performance ledger.
- Sol-Atlas #615 / PR #616: reference-district composition.
- Sol-Atlas #1010/#1011: education facility profile.
- Mycelix #6328 / PR #6329: shared residential amenity operating contract.
- Mycelix Living-City PR #5035: bounded urban metabolism and four-counterfactual interaction accounting.
- South African DHS/CSIR Red Book: https://www.dhs.gov.za/node/154
- UN-Habitat public-space assessment: https://unhabitat.org/knowledge/publications/city-wide-public-space-assessment-toolkit-a-guide-for-community-led-digital-inventory-and-assessment
