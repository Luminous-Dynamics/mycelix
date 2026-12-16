# Usage Verification Receipt v1 (proposal)

**Status:** proposed contract, JSON Schema and synthetic known-answer vector only. This directory does not change the current Attribution runtime, establish verifier admission, prove ZK-STARK soundness, or qualify a production security boundary.

Related: [ATTRIBUTION-SEC-002 #6953](https://github.com/Luminous-Dynamics/mycelix/issues/6953), [integrity transition PR #6952](https://github.com/Luminous-Dynamics/mycelix/pull/6952), [ORSE typed evidence-dependency work #6917](https://github.com/Luminous-Dynamics/mycelix/issues/6917).

## 1. Why a separate receipt

The source `UsageAttestation` is the claimant's immutable assertion/proof package. A verifier's result is a different fact, made by a different actor under a particular proof profile, software build, key generation and policy snapshot.

Do not rewrite the source attestation to carry one mutable `verified: bool`. Store one immutable `UsageVerificationReceiptV1` per verifier evaluation. Corrections, revocations, re-evaluations and later policy changes are new records referencing earlier records.

This addresses a concrete gap in the public `main` snapshot inspected at base `85e00d2a225169e878032b14357f43b723dd4657`:

- `mycelix-attribution/verifier/src/main.rs` signs a Boolean verdict into a delimiter-concatenated message, but `SubmitPayload` omits the verdict.
- `mycelix-attribution/zomes/usage/coordinator/src/lib.rs` accepts the public key/signature as caller fields and sets `verified = true` without verifying the signature or recovering its verdict.
- The public `UsageAttestation` entry does not itself carry the public-input vector that the CLI may use to verify the proof; the receipt must bind the exact public-input bytes/digest and schema.
- `verify_commitment` currently performs a 32-byte shape check; it does not recompute a witness commitment. The proof/AIR may bind public inputs, but this function must not be described as independent witness verification.

PR #6952 is a focused integrity-layer hardening step and explicitly leaves verifier authenticity, key admission, competing sibling receipts and the multi-agent DHT bypass test unresolved. This proposal is for the separate #6953 follow-up; it does not replace #6952.

## 2. Receipt semantics

The JSON contract is `schema.json`. Unknown fields are rejected at every object level.

Outcomes are deliberately not Boolean:

| Outcome | Meaning | Can count as positive proof? |
|---|---|---|
| `verified` | This verifier reports that the exact proof passed the exact declared verification profile. | Only after signature, key admission, profile, time, source binding and policy checks pass. |
| `rejected` | The verifier reports that the proof did not satisfy the profile. | No. |
| `indeterminate` | Verification could not produce a qualified result (missing inputs, unsupported profile, unavailable source, malformed evidence, etc.). | No. |
| `not_evaluated` | No evaluation was performed. | No. |

A valid signature over `rejected` remains a rejection. Signature validity authenticates the receipt author and bytes; it does not turn a negative result into a positive one.

A qualified `verified` receipt means only that an admitted verifier, under the bound profile/build/policy and within the bound time context, reported a proof accepted by that profile. It does **not** prove that the underlying real-world usage assertion is true, that the witness was independently observed, that the proof system is sound, or that the verifier is competent beyond its admitted scope.

## 3. Signed subject and provenance bindings

The receipt binds:

1. Exact Holochain attestation action hash and entry hash.
2. SHA-256 of the exact canonical attestation entry bytes.
3. Dependency ID and subject DID repeated from the bound source record (the verifier must reject mismatches).
4. Digests of the witness commitment, proof bytes, public inputs and statement.
5. Proof system/version, AIR ID/version, public-input schema digest and versioned verification-profile digest.
6. Verifier DID, canonical key ID, positive generation number, exact key-generation action hash and generation digest.
7. Exact key-admission and verifier-DID-to-agent/key binding receipt references.
8. Verifier executable/build digest, verifier-policy digest and trust/identity snapshot digest.
9. Explicit signature-scheme ID (v1 is Ed25519 only).
10. Trusted-time receipt, accepted frontier digest and the full conservative verification-time interval.

The sample action hashes are 39-byte synthetic encodings. In the real adapter they must be canonical Holochain `ActionHash` / `EntryHash` bytes encoded as unpadded base64url. SHA-256 values are lowercase 64-character hex strings. The JSON representation encodes u64 values as canonical decimal strings to avoid JSON/JavaScript precision loss; leading zeros and values outside u64 are invalid.

### Why both key generation and key admission?

A key label or public key is not a trust root. A receipt must resolve to one exact immutable key generation and separately establish that the generation was admitted for this verifier role/profile at the relevant time.

Identity work already separates key-generation identity, record binding, historical lineage and trusted activation in #316, #324, #333 and #337. These are distinct owner theorems, not proof that the Attribution caller has completed their integration. The implementation must consume the exact owner outputs and preserve their claim ceilings. It must not copy their key-generation or signature-scheme semantics into a second registry.

The Holochain action timestamp is author-chain provenance, not an independently trusted wall clock. The receipt therefore carries a trusted-time receipt reference and a conservative interval `[lower, upper]`. For a key generation valid on `[valid_from, valid_until)`, historical eligibility requires the entire uncertainty interval to fit:

`valid_from <= lower && upper < valid_until`.

If the trusted-time receipt, accepted frontier, key-generation lineage, verifier admission, or agent/DID binding cannot be resolved, the receipt remains unqualified/indeterminate. Do not backdate key authority from a self-reported timestamp.

## 4. Canonical signing transcript

The signature is Ed25519 over the exact binary transcript below—not over serialized JSON and not over concatenated unescaped strings.

- Domain prefix (exact bytes): `mycelix:attribution:usage-verification-receipt:v1\0`.
- Fields follow the fixed tag order below. No duplicate, missing, unknown or reordered tags are allowed.
- Each field is encoded as `u16be(tag) || u32be(length) || value_bytes`.
- Strings are their exact UTF-8 bytes; reject NUL/control characters and leading/trailing whitespace. Do not silently Unicode-normalize.
- SHA-256 fields are their 32 raw digest bytes (decode lowercase hex).
- Holochain action/entry hashes are 39 raw bytes (decode unpadded base64url).
- Integers are unsigned big-endian: schema version u16; outcome u8; key generation and trusted-time bounds u64.
- The signature object itself is outside the signed payload. Its `algorithm` and `payload_encoding` must match the signed `signature_scheme_id` and this contract.

| Tag | Field | Value encoding |
|---:|---|---|
| 1 | schema_id | UTF-8 |
| 2 | schema_version | u16be |
| 3 | outcome | u8: verified=1, rejected=2, indeterminate=3, not_evaluated=4 |
| 10–12 | attestation action hash, entry hash, entry digest | raw 39, raw 39, raw 32 bytes |
| 13–14 | dependency_id, subject_did | UTF-8 |
| 15–18 | commitment, proof, public-input, statement digests | raw 32 bytes each |
| 20–23 | proof system, version, AIR ID, AIR version | UTF-8 |
| 24 | public-input schema digest | raw 32 bytes |
| 25–27 | profile ID, version, profile digest | UTF-8, UTF-8, raw 32 bytes |
| 30–32 | verifier DID, key ID, key generation | UTF-8, UTF-8, u64be |
| 33–36 | key-generation action hash, generation digest, key-admission receipt, agent-binding receipt | raw 39, raw 32, raw 39, raw 39 bytes |
| 37–39 | verifier build, policy, trust-snapshot digests | raw 32 bytes each |
| 40 | signature_scheme_id | UTF-8 |
| 41–42 | trusted-time receipt action hash, accepted-frontier digest | raw 39, raw 32 bytes |
| 43–44 | verification-time lower and upper bounds | u64be each |
| 45 | verification_time_basis | UTF-8 |

The receipt identifier is `SHA-256(canonical_payload)`. It is not a caller-supplied mutable field. The Holochain action hash remains the DHT record locator; it is not substituted for the receipt payload digest.

### Public-input canonicalization

The `public_inputs_sha256` value is SHA-256 over the exact public-input bytes defined by the bound `public_inputs_schema_digest_sha256`. For the current Attribution AIR, the present CLI expects eight u64 values. The adapter must freeze their order, integer width, endianness and statement meaning in the profile; it must not hash JSON text or accept a caller-chosen alternate encoding.

## 5. Qualification pipeline (owner composition)

A receipt is not qualified merely because its schema validates or its signature verifies. The future runtime must independently establish, in order:

1. **Source binding:** action hash, entry hash, canonical entry digest and repeated dependency/subject fields match the actual DHT record.
2. **Transcript:** reconstruct canonical TLV bytes; verify receipt ID and Ed25519 signature over those exact bytes.
3. **Key resolution:** resolve the exact key generation action/digest; reject same-key-ID substitution and competing/ambiguous generations.
4. **Admission and signer binding:** resolve the admitted verifier identity, role/scope, key generation, key validity and binding from the verifier DID to the exact public key. The Holochain action author is the receipt submitter/relayer; it is not automatically the verifier. If publication policy restricts who may relay a receipt, qualify that submitter authority separately. A self-declared public key is never self-authenticating.
5. **Trusted time:** verify the time receipt and accepted frontier; require the full uncertainty interval to be within the key-generation and policy validity windows. Holochain action time alone is insufficient.
6. **Profile/build:** require an admitted proof profile, AIR/public-input schema, verifier build and policy snapshot. Unsupported or revoked profiles are not positive.
7. **Proof:** run the actual proof verifier on the exact proof and public inputs. Missing or malformed public inputs are `indeterminate` or `rejected` according to the frozen profile; never silently accept.
8. **Policy projection:** derive effective status from qualified immutable receipts under a named policy. Do not treat count of receipts, public keys, agents, organizations or IDs as independent support.

A conflict between qualified verifier results stays explicit (`conflict`/indeterminate pending the applicable policy). No universal quorum is specified here: the existing owner policy decides which verifiers and thresholds are admissible. Deduplication uses receipt identity and source/failure-domain lineage; multiple receipts from one shared verifier failure domain do not become independent votes.

## 6. Append-only lifecycle and migration

- Preserve the original `UsageAttestation` as the claimant's assertion/proof subject.
- Add `UsageVerificationReceiptV1` as a separate immutable entry; no update/delete path for the receipt.
- Corrections, re-evaluations and revocations are separate immutable records referencing the exact prior receipt and reason.
- The old `UsageAttestation.verified` flag is legacy compatibility metadata during migration. It is not authoritative evidence and must not override receipt-derived status.
- A later key revocation or trust-policy change may alter *current* qualification but must not rewrite the historical as-known-at result. Recompute a new current projection at the new accepted frontier.
- Identical receipt replay is idempotent and does not increase quorum. Conflicting receipts are preserved, not overwritten.
- Do not delete old attestations on revocation if audit history must remain available; represent revocation in append-only lifecycle state.

## 7. Adversarial qualification matrix

| ID | Mutation / attack | Required result |
|---|---|---|
| UVR-NEG-001 | Change outcome after signing | Signature invalid |
| UVR-NEG-002 | Sign `rejected` with a valid admitted key | Authenticated rejection; never positive |
| UVR-NEG-003 | Replay signature against another attestation action hash | Signature invalid |
| UVR-NEG-004 | Alter proof, public-input or statement digest | Signature invalid |
| UVR-NEG-005 | Supply correct-length but invalid signature | Reject |
| UVR-NEG-006 | Valid signature from unknown/unadmitted/wrong-role key | Not qualified |
| UVR-NEG-007 | Reuse same key ID with another generation/public key | Exact generation resolution fails |
| UVR-NEG-008 | Key activated after trusted verification-time interval | Not historically eligible |
| UVR-NEG-009 | Missing/stale/contradictory time receipt or frontier | Indeterminate; no positive |
| UVR-NEG-010 | Verifier DID differs from Holochain action-author binding | Reject |
| UVR-NEG-011 | Unsupported AIR/profile/build or schema digest | Indeterminate/rejected per profile; never positive |
| UVR-NEG-012 | Conflicting qualified verifier outcomes | Preserve conflict; no last-write-wins |
| UVR-NEG-013 | Duplicate receipt replay | Idempotent; no extra quorum |
| UVR-NEG-014 | Key/policy revoked after receipt | Historical result preserved; current projection recomputed |
| UVR-NEG-015 | Missing public-input bytes or digest | Schema/qualification fails closed |

Positive controls must cover a valid admitted key/profile and valid proof, an authenticated negative verdict, a valid old generation that is still historically eligible, and an explicit indeterminate result.

## 8. Known-answer vector and validation

`UVR1-KAT-001.json` freezes one synthetic receipt, exact canonical payload bytes, SHA-256, public key and Ed25519 signature.

The vector was checked independently during authoring:
- Draft 2020-12 schema validates the receipt.
- The 1,170-byte canonical payload hashes to `ff700795b9ec07eec604dfd4fae637fdbc50e44e7d503adcd9f9e7fc952b67c1`.
- Ed25519 verification succeeds for the fixed test key.
- The private seed is disclosed solely to make the test vector reproducible; it is not a real credential.
- The sample key-admission, agent-binding and trusted-time action hashes are placeholders, not live DHT records.

This is a contract/schema/KAT result only. It is not Rust compilation, Holochain integrity validation, a multi-agent Sweettest, a cryptographic audit, an implementation pass, or a SOTA result.

## 9. Required next implementation slices

1. Rust receipt types and canonical TLV encoder/decoder with this KAT as an exact-head host test.
2. Ed25519 verification over the reconstructed payload, resolving the public key only through the admitted key-generation owner.
3. CLI payload update: explicit outcome, public-input digest, profile/build/policy and exact key/time references; remove delimiter-concatenated message signing.
4. New immutable Holochain receipt entry and DHT integrity rules; no update/delete.
5. A policy-owned projection that distinguishes receipt-authentic, verifier-admitted, proof-accepted, historically eligible, current and conflicting states.
6. Multi-agent Sweettest that publishes forged direct DHT actions from a modified coordinator and proves all peers reject them.
7. Cross-language known-answer parity and historical replay tests against key rotation, late revocation and trusted-time uncertainty.

Until these slices pass, keep #6953 open and do not present `verified=true` as a qualified institutional trust assertion.
