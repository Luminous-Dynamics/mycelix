# Relational Ecology Engineering (REE)

**Status:** research and design proposal; not a deployed product or validated intervention.  
**Owner domain:** composition across Mycelix Commons and Hearth.  
**Tracking:** [REE-OPPORTUNITY-001 #6981](https://github.com/Luminous-Dynamics/mycelix/issues/6981) and [SEC-CALENDAR-RSVP-001 #6982](https://github.com/Luminous-Dynamics/mycelix/issues/6982).

REE studies and improves the conditions under which people can find, access, choose, sustain, adapt, and leave meaningful relationships. It is not a new social network, a friendship-ranking engine, a clinical service, or a universal “love score.”

The implementation strategy is **compose existing domain owners; do not fork them**.

## Existing owners to reuse

| Existing component | REE responsibility | Boundary |
|---|---|---|
| `mycelix-commons/zomes/community-calendar` | Public opportunity discovery and event lifecycle | A listed event is not proof of current availability, accessibility, welcome, or personal fit |
| `mycelix-commons/zomes/care-circles` | Voluntary membership and community care circles | A care circle is not a general-purpose friendship graph |
| `mycelix-commons/zomes/care-matching` | Provider/request matching for care services | Do not reuse its score as friendship, affection, or social compatibility |
| `mycelix-commons/zomes/mutualaid-resources` | Shared resource location and availability | Resource availability is not event capacity or access verification |
| `mycelix-hearth` | Household/kinship care, autonomy, rhythms, traditions | Do not make household relationships globally discoverable |
| Identity and bridge infrastructure | Authenticated issuers, scoped authority, cross-cluster calls | A DID string or self-declared role is not an authenticated credential |

See [the source audit](COMMUNITY_CALENDAR_SOURCE_AUDIT.md) before changing entry types or SDK contracts.

## Core distinctions

1. **Discovery:** an opportunity record exists and can be found.
2. **Operational availability:** a provider or qualified observer attests that it is operating and has capacity.
3. **Access evidence:** field-specific information about cost, mobility, language, sensory environment, transport, remote access, and other requirements.
4. **Participant fit:** a local computation against preferences and hard constraints that the participant explicitly supplied.
5. **Human outcome:** whether the participant experienced the opportunity as welcoming or meaningful. No system can infer this from a listing or a signature.

These states must remain separate. Unknown is never silently converted to accessible or available.

## Non-negotiable constraints

- No social-worth, compatibility, popularity, or “love” score.
- No inferred vulnerability targeting or automated invitations.
- No public attendee graph by default.
- No forced disclosure, reciprocity, reconciliation, or group participation.
- Solitude and non-participation are legitimate outcomes.
- Care work, preparation, supervision, administration, and respite belong in full-cost accounting.
- Cryptographic authenticity does not prove a real-world observation.
- Community-level evidence must not be used to make clinical claims without appropriate research and service boundaries.
- Corrections and withdrawal must be honest about DHT retention; do not promise deletion of already replicated public history.

## Research files

- [Opportunity Evidence and Access Contract](OPPORTUNITY_EVIDENCE_AND_ACCESS_CONTRACT.md)
- [Community Calendar Source Audit](COMMUNITY_CALENDAR_SOURCE_AUDIT.md)
- [Benchmark and Evaluation Protocol](BENCHMARK_AND_EVALUATION_PROTOCOL.md)
- [Implementation and Adversarial Test Plan](IMPLEMENTATION_AND_TEST_PLAN.md)

## Release gates

1. **Design:** Commons, Hearth, Identity, privacy, and community stakeholders review the contracts.
2. **Compatibility:** schema evolution and existing DHT entry reads are specified before any public entry-type change.
3. **Local verification:** property tests, mutation tests, negative controls, and deterministic fixtures pass.
4. **Multi-agent verification:** Holochain integration tests cover validation, replication, authorization, revocation, and conflict behavior.
5. **Field readiness:** community co-design, appropriate ethics determination/approval, privacy review, safeguarding, and fully funded delivery.
6. **Effectiveness:** preregistered active-comparator study and independent analysis before superiority claims.

## Current implementation in this branch

This branch contains a bounded correction to `get_upcoming_events`: it now filters out past events and returns future events in chronological order (soonest first). Unit tests for the pure time predicate and ordering helper are authored. Rust compilation and CI are not claimed in this environment; the PR's CI result remains the authoritative build/test gate.
