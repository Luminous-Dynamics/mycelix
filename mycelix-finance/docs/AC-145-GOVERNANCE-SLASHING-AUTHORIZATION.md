# AC-145 — Proof-carrying governance authorization for stake slashing

**Status:** research/design proposal; not implementation-qualified  
**Date:** 2026-12-16  
**Related issues:** AC-144 (#4395), AC-145 (#4397)  
**Design branch:** `research/ac-145-proof-carrying-slashing-auth-20261216`

## 1. Executive decision

Do not make the Finance staking integrity zome trust the Governance coordinator, a mutable governance-agent link, a human-readable proposal ID, or a `verified: bool` field.

The stake transition must carry a cryptographically verifiable, immutable authorization that is bound to the exact prior stake action and exact slashing event. The Finance integrity callback must be able to validate that authorization deterministically from addressable, validated records and pinned cryptographic trust data.

There is a prerequisite: the currently inspected Governance threshold-signing zome does not yet expose the verifier contract required by this design. The Treasury coordinator calls `threshold_signing::verify_threshold_signature`, but the current threshold-signing coordinator implementation contains `create_committee` and does not implement that verifier. The threshold-signature integrity validator currently checks structural properties and signature lengths; it does not itself verify the signature against the committee public key or prove that the declared signers are authorized committee members. Consequently, the current `ThresholdSignature` entry must not be used as AC-145 authorization evidence.

This document therefore defines two ordered deliverables:

1. establish a verifiable, versioned Governance authorization primitive;
2. consume that primitive in Finance integrity when a stake is slashed or jailed.

Do not ship the second without the first.

## 2. Source inspection and current boundary

The inspected default-branch source snapshot is:

`b5d1dc5d6f2c24b519ccdca65daadbf086a5dc08`

Relevant paths:

- `mycelix-finance/zomes/staking/coordinator/src/lib.rs`
- `mycelix-finance/zomes/staking/integrity/src/lib.rs`
- `mycelix-governance/zomes/threshold-signing/coordinator/src/lib.rs`
- `mycelix-governance/zomes/threshold-signing/integrity/src/lib.rs`
- `mycelix-governance/zomes/execution/coordinator/src/lib.rs`
- `mycelix-finance/zomes/treasury/coordinator/src/lib.rs`

### 2.1 Finance's current slashing path

`slash_stake` currently:

1. calls `verify_governance_or_bootstrap()` in the coordinator;
2. retrieves the stake by a link-based stake-ID lookup;
3. accepts only Active or Unbonding status;
4. serializes and hashes the supplied slashing evidence;
5. creates a `SlashingEvent`;
6. returns the un-slashed SAP remainder;
7. updates the stake to Slashed or Jailed with zero collateral.

The coordinator guard checks a mutable `GOVERNANCE_AGENTS_ANCHOR` link registry, and the existing shared helper permits any caller while the registry is empty (bootstrap mode). This may be an intended bootstrap policy for a coordinator action, but it is not an independently verifiable, historical authorization proof available to every peer validating the stake update.

The current `SlashingEvent` does not contain an authorization ActionHash, committee epoch, policy digest, or exact predecessor ActionHash. The current `CollateralStake` does not reference a slashing authorization artifact.

### 2.2 Governance threshold-signing contract is not yet sufficient

The inspected `ThresholdSignature` entry includes:

- committee ID;
- signed content hash and description;
- ECDSA signature bytes and optional ML-DSA-65 signature bytes;
- declared signature algorithm;
- signer count and participant IDs;
- a `verified` Boolean;
- signing timestamp.

The current `check_signature_validity` checks non-empty content hash, non-zero signer count, signer count equal to the vector length, and algorithm-dependent signature byte lengths. It does not verify the aggregate signature against a committee public key; it does not prove that signer IDs are unique and members of the referenced committee; and it does not bind the signature to an immutable committee epoch, a governed scope policy, or a slashing-specific payload.

The current `validate_create_signature` ignores the Create action author and invokes the structural checker. The current `validate_update_committee` ignores the Update action and validates only selected properties of the proposed committee value; it does not validate the exact predecessor or establish an authorized committee key/threshold/epoch transition. The current `validate_update_member` preserves participant ID, committee ID and agent identity, but does not by itself establish a trusted DKG qualification ceremony. The current threshold-signing coordinator source contains `create_committee`; the verifier entry point called by Finance Treasury is not implemented there at this snapshot.

These findings are an interface and integrity-contract review, not a claim that every off-chain DKG implementation is broken. They do mean that downstream zomes must not infer authorization from the current entry's `verified` flag.

## 3. Security objective

For a stake update from Active or Unbonding to Slashed or Jailed, every validating peer must be able to establish all of the following:

1. The update references the exact valid predecessor record being transitioned.
2. A valid authorization exists for this exact predecessor ActionHash and exact stake identity.
3. The authorization commits to the exact immutable slashing event and evidence digest.
4. The authorization was made by a committee whose key, membership, threshold, algorithm, scope, epoch and policy were valid at the authorization point under the declared trust model.
5. The cryptographic threshold proof is actually verified, not asserted by an input Boolean.
6. The authorization has not expired, been revoked, been invalidated by a compromise interval, or been consumed for a different operation.
7. The slashing amount, percentage, terminal status and resulting collateral arithmetic match the authorized payload.
8. A replay against another stake, predecessor revision, reason, evidence, amount, committee epoch or destination status is rejected.

This proves authorization provenance under an explicit committee trust model. It does not prove that the slashing evidence is factually true. Evidence verification is a separate predicate appropriate to each reason (e.g. double-signing proof, downtime measurement, Byzantine consensus proof). The system must keep these claims distinct.

## 4. Proposed versioned data model

The following is a protocol shape, not code ready to merge. The exact Rust serialization and hash algorithm must be selected and frozen by tests before implementation.

### 4.1 Canonical authorization payload

Define `StakeSlashingAuthorizationV1` with at least:

| Field | Requirement |
|---|---|
| `protocol` / `version` | Fixed domain and version identifier |
| `authorization_id` | Unique immutable identifier / nonce |
| `stake_action_hash` | Exact predecessor ActionHash |
| `stake_id` | Human-facing ID, additionally checked against predecessor |
| `staker_did` | Must match predecessor |
| `pre_status` | Active or Unbonding, must match predecessor |
| `pre_sap_amount` | Exact pre-transition collateral |
| `target_status` | Slashed or Jailed |
| `slashing_event_digest` | Digest of canonical complete SlashingEvent payload |
| `evidence_digest` | Digest of canonical evidence bytes |
| `reason` | Typed reason |
| `slash_percentage` | Exact authorized percentage |
| `sap_slashed` | Exact amount derived from pre-SAP and percentage |
| `remainder_policy` | Explicit disposition of remainder (return, escrow, burn, etc.) |
| `committee_id` | Exact committee identity |
| `committee_epoch` | Exact immutable DKG/key epoch |
| `committee_public_key_digest` | Commitment to verifying key / DKG output |
| `committee_policy_digest` | Scope, threshold, algorithm, PQ requirement and member-roster commitment |
| `governance_decision_ref` | Exact addressable proposal/tally/decision evidence reference |
| `issued_at`, `expires_at` | Bounded validity interval |
| `authority_state_digest` | Digest of trusted authority state used for verification |

Do not create a second canonical authorization format. The slashing payload is a typed, versioned nested payload inside the canonical action-bound subject owned by #1247. That subject's frozen canonical bytes and profile commitment are what the Governance signer authorizes and what Finance integrity verifies.

AC-145 must add the slashing-specific fields above to the #1247 subject profile (or a separately versioned nested semantic type consumed by #1247), including exact predecessor ActionHash, slashing event/evidence digest, prior stake state, amount/remainder and committee epoch/policy references. It must not independently serialize the same logical fields using ad-hoc JSON or display strings.

The signed bytes must be the exact #1247 canonical subject bytes and profile commitment. Domain separation, integer representation, field order, duplicate rejection, unknown-version behavior and nested semantic-profile commitments remain governed by #1247. #960's cryptographic verification theorem must verify the signature over this exact subject digest. This avoids two competing definitions of the same authorization subject.

### 4.2 Immutable authorization record

Store the canonical payload together with:

- exact committee/authority checkpoint ActionHash or another immutable trust-anchor reference;
- threshold-signature artifact ActionHash;
- canonical payload digest;
- verifier receipt/version if a separately validated verifier receipt is needed;
- signature suite and algorithm identifiers.

The record is append-only. Revoke/compromise/expiry is represented by additional versioned authority events or an independently trusted revocation/compromise checkpoint, not by rewriting the old authorization.

### 4.3 Bind both sides of the mutation

The immutable authorization must be referenced by:

- the new `CollateralStake` state (or a typed update-specific wrapper that commits to the authorization ActionHash); and
- the immutable `SlashingEvent`.

The integrity validators must check that both artifacts refer to the same authorization, exact predecessor and payload digest. A human-readable stake ID or a mutable link is not a sufficient binding.

## 5. Governance threshold-verification prerequisite

A real threshold-verification interface must be implemented and independently qualified before Finance consumes it.

### 5.1 Cryptographic verification

For each supported suite, verify:

- signature bytes are canonical and parse successfully;
- signature verifies against the committee public key for the exact epoch;
- signed digest is the exact domain-separated authorization payload digest;
- algorithm equals the algorithm pinned by committee policy;
- for hybrid mode, every required component verifies; there is no downgrade to the classical component if PQ is required;
- invalid, malformed, truncated, non-canonical or wrong-key signatures fail closed.

Do not rely on `verified: bool`. Either remove it from the trusted decision path or derive it from deterministic verification and make integrity validation independently reproduce that result.

### 5.2 Committee membership and threshold

Resolve a frozen committee roster or a cryptographic commitment to it. Verify:

- participant IDs in the signature are unique;
- each participant is in the committee roster for the exact epoch;
- each is qualified under the committee's validated DKG state;
- `signer_count == unique_valid_signers`;
- `signer_count >= committee.threshold`;
- public key, algorithm, threshold, scope and roster digest all match the exact committee epoch;
- the committee was active and not disbanded/revoked at the authorization time under the trusted authority state.

A declared signer list is not proof that those signers produced the aggregate signature. The signature itself must verify against the committee key and the DKG generation/rotation history must establish why that key represents the authorized committee.

### 5.3 Committee state transitions

Every committee update must fetch and compare the exact predecessor. Key, epoch, threshold, membership, scope, algorithm, `pq_required`, active status and DKG-completion fields must not be freely rewritten.

Key rotation is an explicit transition:
- increments epoch exactly once;
- binds prior committee ActionHash and new committee public-key digest;
- uses a governed transition policy;
- preserves historical epochs for old authorization verification;
- has a clearly defined overlap/activation time;
- includes revocation and compromise semantics.

Do not resolve historical authority by asking for the latest value from mutable links. The validation input must identify an immutable, verifiable authority state.

## 6. Holochain integrity-layer rules

### 6.1 Portable authority proof across separate DNAs

Because the Governance and Finance DNAs have separate DHTs, the Governance threshold signature and committee certificate must be carried into Finance as a self-contained signed proof bundle. A Finance-local immutable StakeSlashingAuthorization Create entry can contain the exact #1247 action subject, #960 cryptographic authorization material, committee certificate, epoch, scope and policy digest, and the signature chain to a trust anchor pinned by Finance DNA properties or a trust-root record whose digest is pinned by those properties.

The Finance integrity callback can then retrieve that local Create record by ActionHash and verify the portable proof using deterministic cryptographic routines. The root of trust cannot be caller-supplied. Committee rotation must be authorized by the preceding trusted epoch (or a DNA-upgrade/root-transition policy) and preserve historical epoch evidence.

A self-contained certificate does not prove that a later revocation was never published elsewhere. The design must state its currentness model: short-lived signed checkpoints, imported revocation/compromise checkpoints, or independently witnessed source-watermark evidence. A claim such as “authorized under committee epoch E and checkpoint C, observed fresh under policy P” is supportable; “globally current and never revoked” is not established merely by embedding a signed record.

This section refines and constrains the earlier dependency-resolution outline: no Finance integrity check may assume direct access to Governance-DNA records.

**Cross-DNA constraint:** Governance and Finance are separate DNAs with separate DHTs. Finance validation cannot use must_get_valid_record to retrieve an arbitrary ActionHash that exists only in the Governance DNA. It also cannot call a remote Governance coordinator zome or use mutable link collections to decide authorization. The Governance query API from #959 may acquire evidence before the Finance write, but the submitted proof must be portable and independently verifiable inside the Finance DNA.

The Finance integrity callback must not call a remote Governance coordinator zome. It must also not use mutable link queries as the authoritative source of the historical signer set.

It should:

1. retrieve the exact original stake record via `must_get_valid_record`;
2. decode the exact expected entry type or fail/defer;
3. retrieve the exact `StakeSlashingAuthorizationV1` by its addressable ActionHash;
4. verify the self-contained threshold-signature and committee/authority checkpoint bundle embedded in the local Finance-DHT authorization record (do not dereference Governance-DNA-only ActionHashes);
5. verify signatures and all payload bindings using deterministic, integrity-compatible code;
6. verify exact slashing-event digest / evidence digest / arithmetic;
7. reject replay, expired authorization and prohibited authority epochs.

Holochain's dependency-validation model needs careful treatment: `must_get_valid_record` validates the CreateRecord dependency, not every future update/delete operation associated with that entry. The protocol should therefore anchor authorization in immutable Create entries and ensure every field used by the proof is committed in that immutable entry. If an authority model depends on later updates or revocations, those must themselves be represented as explicit addressable events/checkpoints that the validator verifies.

If a required dependency is unavailable, validation must remain unresolved/retryable or reject. It must never treat missing authority state as authorization.

## 7. AC-144 compatibility and slashing semantics

AC-144 (#4395) adds fail-closed predecessor retrieval and author-binding for owner-controlled transitions. It keeps the slashing authorization issue separate.

For AC-145:
- owner-controlled Active refresh, Active→Unbonding and Unbonding→Withdrawn remain bound to the original author;
- only slashing terminalization transitions can use a non-staker author;
- each such transition requires a valid exact authorization;
- Unbonding→Slashed/Jailed remains supported only if the authorization binds the exact Unbonding predecessor;
- direct Active/Unbonding→Slashed/Jailed changes without a matching authorization are invalid;
- Withdrawn and already terminal states cannot be slashed again unless a separately specified correction protocol exists;
- reward accounting fields stay immutable in the generic update path.

The remainder-return / burned-amount behavior in the current coordinator needs its own accounting invariant. Ensure `pre_sap_amount = sap_slashed + remainder_returned` (with exact integer rounding policy), and ensure the immutable event and balance mutation are tied to the same authorization and idempotency key. DHT validation alone does not make cross-zome balance calls and stake updates atomic; uncertain partial effects need an explicit reconciliation design.

## 8. Required adversarial and regression matrix

Before release, tests must include at least:

| Attack / fault | Required result |
|---|---|
| Caller submits `verified=true` with random signature bytes | Reject |
| Valid signature for a different committee key | Reject |
| Valid signature for a different committee epoch | Reject |
| Correct signature over another stake's authorization | Reject |
| Same stake ID but different predecessor ActionHash | Reject |
| Modified evidence bytes / changed evidence digest | Reject |
| Modified percentage, amount, reason or terminal status | Reject |
| Duplicate participant IDs in signer vector | Reject |
| One authorized signer repeated to fabricate threshold count | Reject |
| Signer not in the pinned roster | Reject |
| Committee key/threshold/scope rewritten after DKG | Reject |
| Committee disbanded / key revoked / compromise interval applies | Reject or invalidate per explicit historical policy |
| Expired authorization | Reject |
| Replayed authorization on a second update | Reject |
| Two concurrent slashes for the same predecessor | At most one accepted; other conflicts |
| Withdrawal races slashing | One exact predecessor transition wins; no double payout |
| Governance dependency unavailable | Defer/retry or reject; never accept |
| Cross-cell validation sees missing checkpoint | Defer/retry; never infer approval from coordinator success |

Required tests:
- pure canonical payload and signature-vector tests;
- Finance integrity unit tests for all branches;
- Governance threshold-signing integrity tests including real cryptographic verification;
- two-cell / two-agent SweetConductor tests;
- concurrency and crash/restart tests for stake/balance reconciliation;
- mutation tests with spec-blind and historical cases;
- exact-head CI evidence tied to the pinned PR SHA.

## 9. Proof plan

Keep the formal model layered:

**Governance signature theorem**
- accepted authorization implies threshold signature verifies under the pinned committee key/epoch and satisfies signer/threshold/scope policy.

**Stake transition theorem**
- accepted slashing update implies exact predecessor binding and exact authorization payload equality.

**Replay theorem**
- one authorization cannot authorize more than one transition or a different predecessor.

**Accounting theorem**
- every accepted slashing event satisfies exact integer conservation and no duplicate balance effect under the stated idempotency/transaction assumptions.

**Refinement theorem**
- implementation's parsed payload, signature verification, committee resolution and stake update correspond to the approved model for the exact compiled source/build.

TLA+/Apalache should cover concurrent slash/unbond/withdraw, concurrent key rotation/revocation, missing dependencies, network partitions, repeated dispatch and crash points. Lean 4 should prove pure canonical encoding, authorization-predicate and arithmetic lemmas first. Do not claim proof of the entire asynchronous Holochain conductor from a sequential model.

## 10. Existing shared assurance dependencies

AC-145 should integrate with these existing work items rather than create parallel mechanisms:

| Work item | Responsibility consumed by AC-145 |
|---|---|
| #959 | Typed/versioned Governance threshold-signing provider/query contract |
| #960 | Cryptographic signature, committee, threshold, signer and scope authorization theorem |
| #1247 | Canonical action-bound subject and signing bytes |
| #1248 | One-shot consumption, deterministic execution identity and effect reconciliation |
| #1134 / #1151 | Treasury-specific large-value DKG threshold continuity; related dependency chain, not the staking theorem |

The Treasury findings reinforce the shared verifier/API gap, but they do not replace AC-145's stake-specific predecessor, slashing-event and collateral-accounting theorem.

## 11. SOTA comparison and measurable targets

The differentiator should be proof-carrying, predecessor-bound authority, not a bespoke threshold-signature algorithm.

Compare:
- existing Mycelix threshold-signing implementation;
- direct Ed25519 multisignature/quorum certificates over canonical payloads;
- a properly implemented DKG aggregate ECDSA profile;
- hybrid classical/PQ profile where the committee's threat model requires it.

Metrics:
- zero invalid-signature acceptances in the frozen corpus;
- zero signer-count inflation via duplicate IDs;
- zero stale/rotated committee key acceptance;
- zero authorization replay across different predecessors;
- zero direct unauthorized slashing transitions;
- 100% mutation kill for frozen critical historical/white-box/spec-blind corpus;
- p50/p95/p99 signature verification latency and payload bytes at 3/5/7/10/20 signers;
- governance checkpoint and committee-rotation requalification latency;
- false rejection/DEFER rate and availability under declared partitions;
- measured reconciliation cases after injected partial failure.

Do not compare this to a general-purpose signature library using only throughput: authority correctness, epoch handling, stale-key rejection and replay resistance are non-compensatory.

## 12. Current qualification statement

This document records a researched design. It does not qualify the current threshold-signing zome or slashing path. The AC-144 PR #6961 is open and its dedicated Finance Exact-Head Qualification passed on its recorded exact head; its SweetConductor integration remains unqualified. AC-145 implementation must not be represented as complete until the threshold-verification prerequisite, immutable authorization artifact, Finance integrity binding and real multi-conductor tests all pass.