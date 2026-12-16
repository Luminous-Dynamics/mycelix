# Participant-authored restorative consent — v0.1 research protocol

**Status:** reference core and test contract; not yet wired into the Holochain restorative zome.  
**Branch:** `research/participant-authored-consent-v0.1-20261216`

## Why this work exists

The current restorative coordinator exposes `record_consent(ConsentInput)`. The input carries a caller-supplied `participant_did`; the function then sets that participant's mutable `CircleParticipant.consented` boolean to `true` and updates the parent `RestorativeCircle`. The integrity zome binds circle creation to the facilitator's committing agent and applies author-match validation to entry updates. As a result, the model does not establish that the named participant authored the consent; the circle creator is the author of the update.

That is not a safe foundation for restorative participation. It is especially unsuitable for any use involving custody, release planning, victim participation or other situations with unequal power. The issue is a design defect, not an allegation that a facilitator has misused it.

The current coordinator also places a `civic_requirement_basic()` gate on this administrative function. The Mycelix bridge helper test maps the basic requirement to `CivicTier::Participant`. The gate is applied to the caller (currently the circle author/facilitator), not proof of the participant's wishes. Consent itself must not be a status/reputation/tier privilege. Authorization to create or administer a process is a separate question from a participant's ability to grant or withdraw consent.

## Protocol invariants

1. **Participant-authored:** only a signature by the participant's expected key can authorize Grant or Withdraw.
2. **Purpose-bound:** the proof is valid only for `RestorativeCircleParticipation`; it cannot be reused for supervision, enforcement, employment screening, release, sentencing, parole or a different service.
3. **Terms-bound:** every proof signs the exact digest of a versioned consent notice. Changed terms require a new grant.
4. **Audience-bound:** the proof is addressed to the designated facilitator/circle recipient key. It is not a portable reputation claim.
5. **Time-bound:** a fresh, short-lived challenge and a one-time nonce are required.
6. **Replay-safe:** exact duplicate delivery is idempotent; reusing the nonce with different signed bytes is a conflict.
7. **Withdrawable:** a participant signs a separate Withdraw action. A later Grant requires a fresh challenge.
8. **No inferred consent:** attendance, silence, failure to object, case participation or an empty list cannot be interpreted as consent.
9. **No public refusal record:** there is no Decline action. Absence of a valid Grant means NotGranted; an explicit withdrawal is kept in a private, access-controlled event store.
10. **Fail closed:** missing, stale, conflicting, wrong-scope or unverifiable proof never produces Granted.
11. **No tier gate:** the participant's right to say yes, no or withdraw is not conditional on CivicTier, reputation or governance eligibility.
12. **No adverse consequence:** declining or withdrawing from this restorative process must not by itself affect sentence, release, parole, classification, discipline, supervision intensity, service entitlement or an unrelated benefit.

## Proof flow

1. The facilitator publishes a human-readable, versioned consent notice. The host computes its SHA-256 digest.
2. The host resolves a circle reference digest, a circle-specific participant key, and the designated recipient key through a private identity mapping.
3. The facilitator/host issues a cryptographically random one-time challenge with circle, terms digest, scope, participant key, audience key, issue time and expiry.
4. The participant sees the actual plain-language notice, including what participation entails, who receives information, how notes are used, confidentiality limits, support person options, withdrawal process and any data retention. The participant may accept, decline by doing nothing, request clarification or use a supported non-digital process.
5. If the participant chooses to grant, their wallet signs the canonical domain-separated challenge response. The proof binds action, participant key, circle, terms, scope, audience, nonce and times.
6. A verifier checks the participant signature, exact context, freshness, audience and the durable one-time nonce registry. It then reduces the private consent history to NotGranted, Granted, Withdrawn or Conflict.
7. A withdrawal is a new participant-signed proof with a fresh challenge. It supersedes the previous grant for future participation.
8. If the proof cannot be verified or private history is unavailable, the result is NotGranted/Unknown, never an inferred grant.

## Privacy boundary

**Do not publish signed consent proofs, refusal, withdrawal, victim identity, personal narrative, or a participant-to-circle mapping as cleartext DHT entries.** A cryptographically signed public consent event is still a disclosure of a sensitive relationship. The participant key SHOULD be pairwise for the circle, with the mapping to a global DID held in a separate private identity store.

The proof core in this branch deliberately does not store records, create Holochain links, expose participant DIDs or write `consented=true` to the public circle entry. A production adapter needs an encrypted private delivery/store design, controlled access, short retention, lawful deletion/restriction, and a safe non-digital alternative. The in-memory `ChallengeRegistry` is a unit-test model only; production nonce issuance/consumption must be durable and atomic.

## Scope of this PR

This branch introduces a pure Rust protocol core and tests. It does **not** modify or disable the existing `record_consent` zome function, change public entry visibility, add a wallet UI, implement the private Holochain transport, or claim a production fix. Those changes require a separate design review of Identity key custody, encrypted messaging, circle terms publication, storage visibility, withdrawal propagation and migration from the legacy boolean.

Until that integration lands, the existing `CircleParticipant.consented` boolean must not be treated as proof of informed, participant-authored consent in a production pilot.

## Local/CI verification

Run from `mycelix-civic`:

```bash
cargo test -p participant-consent-core
cargo fmt --all --check
cargo test --workspace
```

The repository CI path filter recognizes `mycelix-civic/**` and the `test-civic` job runs `cargo test --workspace`. This PR is intentionally reviewable before integrating it into the zome. CI results should be read against the exact PR head; a queued or skipped job is not a pass.

## Acceptance benchmarks

| Test family | Required result |
|---|---|
| Participant binding | 100% of mismatched participant keys rejected |
| Context binding | 100% of wrong circle/terms/audience/scope proofs rejected |
| Replay | 0 reused nonces accepted with altered proof bytes |
| Duplicate transport | Exact repeated proof is idempotent |
| Withdrawal | 100% of current-state reductions honour a later signed withdrawal |
| Terms changes | 0 old-term grants carry over to changed terms |
| Ambiguity | Equal-time opposing actions reduce to Conflict, never Granted |
| Default | Empty or unavailable consent history means NotGranted |
| Tier invariance | No CivicTier or reputation input exists in this protocol API |
| Privacy | 0 proof/decline/withdrawal details stored in public DHT by this core |
| Accessibility | Future integration provides oral, assisted, offline and accessible-language paths; wallet possession is not a precondition for asserting rights |

## Next integration phase

- Replace the mutable boolean with a derived, private consent state; do not simply add another public consent entry.
- Use the existing Mycelix Identity signing/verification boundary; do not invent another DID or cryptographic scheme.
- Bind the consent notice to an exact published terms record and digest.
- Add encrypted/private delivery and durable atomic nonce storage.
- Make consent/revocation events participant-authored and verify them against the actual Holochain author/identity mapping.
- Add multi-agent Sweettests for spoofed participant IDs, replay, conflicting grants, withdrawal, stale terms, wrong facilitator, unavailable private storage and concurrent request ordering.
- Co-design the flow with people with lived experience, victims/survivors where appropriate, facilitators, disability advocates and independent privacy/rights reviewers before any custody pilot.
