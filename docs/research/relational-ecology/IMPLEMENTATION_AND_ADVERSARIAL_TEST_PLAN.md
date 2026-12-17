# Implementation and Adversarial Test Plan

## 1. Ownership and scope

This is an additive composition plan for existing Commons/Hearth domains. It does not authorize a new hApp, new social graph, universal relationship score, or friendship-matching system.

Tracked work:
- [#6981 — REE opportunity evidence and preference-preserving discovery](https://github.com/Luminous-Dynamics/mycelix/issues/6981)
- [#6982 — RSVP identity and attendance privacy migration](https://github.com/Luminous-Dynamics/mycelix/issues/6982)

## 2. Implementation order

### Slice A — calendar correctness

- Keep `get_upcoming_events` semantics: future events only, soonest first.
- Retain full-scan behavior only while scale is small; benchmark before adding a time-bucket index.
- Add boundary tests for past, exactly-now, future, empty, and limit behavior.
- Add integration tests with events across multiple simulated agents.

### Slice B — evidence model

- Implement canonical signed-claim serialization and issuer-scope validation in a pure Rust crate or existing shared evidence owner after owner review.
- Require registered issuer identity, field/subject scope, method/version, validity interval, evidence digest, and custody reference.
- Use precise status labels; do not expose a generic `verified` label.
- Add replay, signature-tamper, key-rotation, revoked-issuer, stale-claim, scope-mismatch, conflicting-claim, and supersession tests.
- Clearly separate signature/provenance validation from physical-world truth.

### Slice C — operational occurrence ledger

- Represent planned, delivered, provider-cancelled, externally cancelled, unobserved, and contested outcomes.
- Keep planned denominator and observation coverage visible.
- Use synthetic fixtures first; then conduct field audits with trained, compensated observers.
- Test duplicate occurrence IDs, out-of-order observations, timezone boundaries, stale records, and provider/auditor conflict.

### Slice D — preference-preserving opportunity projection

- Accept only participant-selected modalities and explicit constraints.
- Keep preferences participant-local/private.
- Return unranked candidates with evidence state and uncertainty.
- Unknown access data never satisfies a hard constraint.
- No person matching, compatibility score, vulnerability inference, or automatic contact.

### Slice E — RSVP privacy/authenticity migration

Before a new entry type:
- document legacy record read behavior;
- bind identity claims to authenticated authority;
- specify private/recipient-scoped disclosure;
- define key rotation and limits of revocation;
- separate public aggregate capacity from individual attendance;
- never describe a DHT count as atomic reservation.

## 3. Required adversarial cases

1. Self-declared auditor role without a registered issuer key.
2. Registered issuer used outside its field scope.
3. Valid signature over altered/canonicalization-mismatched payload.
4. Expired claim presented as current.
5. Revoked issuer key.
6. Replayed old evidence bundle.
7. Conflicting provider and auditor claims.
8. Supersession that silently hides a conflict.
9. Synthetic fixture promoted to public listing.
10. Unknown step-free access treated as available.
11. Venue within a radius but impossible to reach by available transport.
12. Provider-declared capacity represented as confirmed seat.
13. Unobserved occurrence removed from planned denominator.
14. Event cancelled but still shown as operating.
15. RSVP DID forged by another agent.
16. Attendance disclosed without explicit participant choice.
17. User revokes future disclosure; system falsely claims old DHT history was erased.
18. Concurrent RSVPs exceed advisory capacity.
19. Unselected modality appears in candidate results.
20. Participant chooses solitude or ends a relationship and is flagged as a negative outcome.
21. Essential facilitator work is unpaid or omitted from programme cost.
22. Automated invitation is emitted without explicit participant action.

## 4. Test layers

- Pure Rust unit/property tests without HDK where possible.
- Integrity zome validation tests.
- Sweettest/Tryorama multi-agent validation and replication tests.
- SDK compatibility tests.
- Static schema and fixture validation.
- Mutation testing for signature, scope, temporal, visibility, and denominator fields.
- Independent review of the threat model and field audit protocol.

## 5. Release rules

- Unit tests passing are not integration proof.
- Queued, skipped, or unavailable CI is not a pass.
- Build/test claims must identify exact commit SHA.
- No new DHT schema without migration/read-compatibility tests.
- No field efficacy claim from synthetic data or code tests.
- No expansion before community co-design, ethics/privacy review, safeguarding, and funded delivery capacity.
