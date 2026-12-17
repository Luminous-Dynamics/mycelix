# Community Calendar Source Audit

**Audit date:** 2026-12-17  
**Repository:** `Luminous-Dynamics/mycelix`  
**Audited base:** `main` at `b5d1dc5d6f2c24b519ccdca65daadbf086a5dc08`  
**Scope:** Community Calendar, care-circles, care-matching, mutual-aid resources, and relevant Hearth ownership.  
**Method:** source inspection only; this is not a penetration test or independent security audit.

## 1. Community Calendar

Source:
- `mycelix-commons/zomes/community-calendar/integrity/src/lib.rs`
- `mycelix-commons/zomes/community-calendar/coordinator/src/lib.rs`

### Current event model

`CalendarEvent` currently contains title, description, optional geographic location, start/end times, recurrence, organizer DID, category, `max_attendees`, and `rsvp_required`.

It does not represent:
- participation modality (group, one-to-one, quiet co-presence, remote, etc.);
- field-specific access information;
- provider-reported versus auditor-attested claims;
- operational observations per occurrence;
- evidence freshness or correction lineage;
- separate declared and confirmed capacity.

This is an additive research opportunity, not a reason to immediately replace the event model.

### Upcoming-event query defect on main

The audited main implementation of `get_upcoming_events` sorted all linked events by start time descending and did not filter out past events. That made the function return the newest timestamp first rather than the soonest future event.

This branch fixes the deterministic behavior:
- obtains current conductor time;
- excludes events whose start time is before now;
- includes an event starting exactly now;
- sorts by earliest start time first;
- applies the limit after filtering and sorting.

The implementation still scans the all-events index. A time-bucketed index is the scalability follow-up. Unit tests have been added for the boundary predicate and ordering helper. Rust compilation was not available in the authoring environment; CI remains required.

### RSVP identity and privacy concerns

Current `Rsvp` contains `event_id`, caller-supplied `attendee_did`, status, and response time.

The current integrity validation checks that the DID string is non-empty and bounded, but does not bind it to the committing agent. The coordinator accepts an RSVP payload, creates the entry, and links it to the event and caller's RSVP anchor. The `get_event_rsvps` query returns the event's RSVP records.

This creates two separate design risks:
1. **Authenticity:** the payload's DID assertion is not authenticated by the current entry validation.
2. **Privacy:** event attendance is represented as public DHT data and can expose a participant graph. An event's public discoverability does not imply public attendance consent.

This audit does not assert that abuse has occurred. It identifies a source-level gap that needs a migration design and adversarial tests. See [SEC-CALENDAR-RSVP-001 #6982](https://github.com/Luminous-Dynamics/mycelix/issues/6982).

### Capacity semantics

`max_attendees` exists on the event type, but the current `rsvp_to_event` coordinator path does not enforce it. A simple DHT count would still not be an atomic seat reservation under concurrent writes and replication delay.

The API must distinguish:
- provider-declared maximum;
- RSVP intent;
- organizer-confirmed reservation;
- observed attendance;
- cancellation/no-show;
- unobserved outcome.

Do not present RSVP `Going` as a guaranteed seat without a protocol that supplies concurrency semantics.

## 2. Care Circles

Source:
- `mycelix-commons/zomes/care-circles/integrity/src/lib.rs`
- `mycelix-commons/zomes/care-circles/coordinator/src/lib.rs`

Existing capabilities include circle creation, membership, role handling, joining, and member-initiated leave/deactivation. Membership update validation binds the update author to the member and restricts mutable content to active status.

REE should reuse this domain for care circles rather than creating a second circle subsystem. A care circle must not be repurposed as a general-purpose friendship or public social graph.

## 3. Care Matching

Source:
- `mycelix-commons/zomes/care-matching/integrity/src/lib.rs`

The current `CareMatch` includes score factors for proximity, skill alignment, schedule compatibility, and trust. These are service-provider/request matching concepts. They must not be reused as measures of friendship compatibility, affection, trustworthiness as a person, or social worth.

A separate human-connection pathway should offer opportunities, not score or rank people.

## 4. Mutual-aid resources and Hearth

- `mycelix-commons/zomes/mutualaid-resources` already represents shared resources with location and availability. This is a useful precedent for resource ownership and availability, but it does not by itself provide independent venue audits or event-occurrence reliability.
- `mycelix-hearth` owns household/kinship rhythms, care, autonomy, and shared resources. REE should compose with it through authorized interfaces without exporting private household relationships into global opportunity discovery.

## 5. Priority findings

| Priority | Finding | Required next action |
|---|---|---|
| P0 | RSVP attendee DID is caller-supplied and not bound to the committer | Design authenticated RSVP v2 and migration; issue #6982 |
| P0 | Public RSVP records expose attendance by default | Define private/recipient-scoped disclosure and retention; issue #6982 |
| P1 | `max_attendees` is not enforced in RSVP flow | Specify reservation semantics; do not trust DHT count as atomic |
| P1 | Event record lacks operational/access evidence | Compose ORE/OOL/AOV contract; issue #6981 |
| P1 | Main's upcoming query returned past and descending events | Bounded fix included in this branch |
| P2 | Time-bucketed upcoming index needed for scale | Benchmark and implement only after measured need |

## 6. Evidence boundary

Source inspection proves what the code currently expresses; it does not establish production exploitability, deployment behavior, or user impact. No live user data was accessed. No Holochain conductor or multi-agent test was run as part of this audit.
