# Opportunity Evidence and Access Contract

**Status:** proposal for review. No new DHT entry types are authorized by this document alone.

## 1. Purpose

Provide trustworthy, participant-controlled discovery of community opportunities by composing Mycelix's existing community-calendar, care, mutual-aid, identity, and Hearth domains.

The contract prevents four distinct claims from collapsing into one:

- “This event exists.”
- “This event is still operating and has capacity.”
- “This location or modality satisfies a specific access condition.”
- “This would be a good or meaningful experience for this person.”

The first three can be represented as evidence claims with different provenance. The fourth belongs to the participant.

## 2. Logical record model

The following are logical types. They are not yet proposed as concrete Holochain entry structs.

### 2.1 Opportunity listing

A listing contains only information needed to discover an activity:

- stable opportunity identifier and schema version;
- title, bounded description, category;
- one or more participation modalities;
- scheduled occurrence or recurrence rule;
- general location at the minimum precision needed for discovery;
- organizer identity reference;
- cost representation and currency where applicable;
- provider-declared capacity, clearly labelled as such;
- event lifecycle state and links to evidence assertions.

Do not include participant access preferences, diagnosis, inferred vulnerability, or attendee lists in the public listing.

### 2.2 Operational observation

Operational status is represented per occurrence, not inferred from a stale parent listing.

Each planned occurrence has one of:

- `Planned`
- `Delivered`
- `ProviderCancelled`
- `ExternalCancelled`
- `Unobserved`
- `Contested`

An observation should include the occurrence identifier, observation time, observer/issuer, method identifier and version, evidence-bundle digest, opaque custody reference, and any superseded claim.

Report at least three separate quantities:

1. delivered occurrences / all planned occurrences;
2. observed occurrences / all planned occurrences;
3. delivered occurrences / observed occurrences.

The third must never conceal missing observations. Do not publish a single “reliability score” that hides cancellation causes, missingness, or uncertainty.

Capacity is also plural:

- provider-declared capacity;
- last attested capacity and its timestamp;
- current confirmed reservations, under an explicitly defined authority;
- unconfirmed interest or RSVP intent.

Do not treat eventual-consistency DHT reads as an atomic seat reservation. If hard capacity is required, specify a reservation authority or protocol with concurrency semantics and test it under simultaneous requests.

### 2.3 Access assertion

Access is field-specific; never use one Boolean `accessible` flag.

Candidate fields include:

- step-free route and entrance;
- accessible toilet;
- seating and rest options;
- sensory environment and quiet space;
- sign-language or other communication support;
- language(s) offered;
- remote or telephone participation;
- cost, fee waivers, and material requirements;
- transport availability and last-mile constraints;
- lighting, timing, and safety information.

Each field has an explicit state:

- `AttestedAvailable`
- `AttestedUnavailable`
- `ProviderReported`
- `Unknown`
- `Contested`
- `Expired`
- `Superseded`

The UI must distinguish a provider report from a registered-auditor attestation. Unknown never satisfies a participant's declared hard constraint. A person may still choose to inspect an opportunity with unknown information, but the system must say what is unknown.

### 2.4 Evidence assertion

A signed claim should bind, at minimum:

- canonical subject/opportunity identifier;
- exact field or assertion scope;
- claim value and unit;
- issuer identifier and key identifier;
- issuer role and authorized scope;
- method identifier and method version;
- observed-at time and validity interval;
- SHA-256 digest of the evidence bundle;
- opaque evidence-custody reference;
- supersedes/retracts reference where relevant;
- signature over the canonical payload.

The verifier should check:

1. issuer key is registered and active;
2. issuer role is authorized for the exact field and subject scope;
3. signature is valid over the canonical payload;
4. claim is within its validity interval;
5. evidence digest and custody reference are present and well formed;
6. the assertion is not a replay or unauthorized supersession;
7. conflicting assertions remain visible as conflicts, rather than being overwritten silently.

**Epistemic boundary:** a valid signature demonstrates that the registered issuer signed the exact claim bytes. A digest demonstrates byte-level integrity relative to a referenced bundle. Neither proves that the venue fact is true. Physical-world truth requires suitable observation, audit method, challenge, replication, and correction mechanisms.

Avoid an unqualified status called `Verified`. Prefer precise labels such as `ProviderReported`, `RegisteredAuditorAttested`, `Contested`, and `Expired`.

## 3. Participant preference contract

A preference request is local to the participant or stored only under an explicit participant-controlled private mechanism.

It may contain:

- modalities the participant explicitly selected;
- hard constraints they choose to disclose;
- soft preferences they choose to disclose;
- language or communication preferences;
- preferred contact method;
- whether they want no follow-up.

The router:

- filters only against selected modalities;
- excludes a candidate from “meets hard constraints” when a required field is unknown or contradicted;
- may separately present an “information incomplete” candidate for participant inspection;
- returns an unranked, explainable candidate set;
- never ranks people or predicts relationship compatibility;
- never sends an invitation or shares contact information;
- never infers a diagnosis, emotional vulnerability, or social need;
- does not persist preferences centrally by default.

A fit result means only “the available, time-bounded evidence does not contradict the participant's declared constraints.” It does not mean “this place will welcome you,” “you will enjoy this,” or “you will form a relationship.”

## 4. Privacy and Holochain constraints

Current Community Calendar entries and RSVP links are public DHT data. A public event does not imply public consent to reveal attendance.

Before introducing any RSVP v2:

- separate the public listing from participant intent;
- define what the participant shares with the organizer, other participants, and the public;
- default to the minimum disclosure necessary;
- authenticate attendee identity from the action author or a trusted identity binding, not a caller-supplied string;
- define expiry, revocation, correction, and retention semantics;
- state plainly that deleting a link or creating a superseding record does not erase replicated public history;
- assess whether encrypted recipient-specific disclosure is appropriate and how key rotation/revocation works.

Do not store central participant preference profiles or public relationship graphs as a shortcut to personalization.

## 5. Composition with current Mycelix owners

| Concern | Existing owner | Contract |
|---|---|---|
| Event discovery | Commons community-calendar | Listing and occurrence lifecycle |
| Shared resource availability | Commons mutualaid-resources | Resource inventory only; not automatically a venue audit |
| Care circle participation | Commons care-circles | Voluntary join/leave; no general social graph |
| Care provider/request matching | Commons care-matching | Service provision only; no friendship or affection scoring |
| Household autonomy and rhythms | Hearth | Household/kinship context only |
| Identity and issuer authority | Identity and shared bridge capabilities | Authentic issuer identity and scoped authorization |

No new cross-cluster shortcut is introduced. Use the sanctioned bridge pattern and an explicit allowlist.

## 6. Versioning and migration

Holochain DHT entries are not mutable database rows. Any schema change needs:

- a new entry type or a documented version field;
- backward-compatible readers;
- migration tests for old-shaped entries;
- exact write authorization;
- an explicit treatment of old public RSVP records;
- a rollback/forward-compatibility plan.

Do not silently reinterpret legacy public RSVP history as private or consented.

## 7. Acceptance criteria

- Unknown access facts never appear as an attested match.
- Issuer role is verified and field-scoped.
- Signed evidence has method/version, validity interval, digest, and custody reference.
- Conflicts and corrections are represented rather than erased.
- Preferences are not transmitted to a public DHT by default.
- No compatibility, popularity, or love score is computed.
- No public attendee graph is created by default.
- Hard capacity claims do not rely on a non-atomic eventually consistent count.
- All public claims carry freshness and provenance.
