# Cross-hApp payment recovery contract v0.1

**Status:** implemented fail-closed state semantics; automatic reconciliation is not yet implemented.

## Why the additional state exists

A cross-hApp payment uses the stable idempotency key `(source_happ, reference)`. The coordinator persists a `Processing` marker before calling `payments.transfer_sap`.

The current SAP transfer path performs the sender debit and recipient credit as separate writes. A non-Ok response or transport error therefore cannot establish that no effect occurred: the sender debit may have committed before a later step failed or before its acknowledgement was lost.

The bridge must not convert that ambiguous result into a confident `Failed` status. It now attempts to persist `Indeterminate` with no completion timestamp. If that update itself fails, `Processing` remains in place, and both states block another transfer attempt under the same reference.

## State machine

| From | To | Meaning |
|---|---|---|
| Pending | Processing | Persist stable intent before the transfer call |
| Processing | Completed | Transfer call returned affirmative success and the completion marker was persisted |
| Processing | Failed | Reserved for a future positively established no-effect result |
| Processing | Indeterminate | Transfer response/error cannot prove whether every value leg committed |

No transition leaves `Indeterminate` in this version. In particular, integrity validation rejects both `Indeterminate -> Completed` and `Indeterminate -> Failed`. No completion timestamp is allowed while the status is `Indeterminate`.

Refund and dispute paths remain reserved for their own validated protocols.

## Caller recovery rules

1. Reuse the exact original `source_happ` and `reference`. Do not create a replacement reference to evade a hold.
2. Call `verify_payment_status` / SDK `BridgeClient.verifyPaymentStatus` to read the latest visible record.
3. Treat `Processing` and `Indeterminate` as mutation holds. The lookup does not itself establish sender debit, recipient credit or external finality.
4. Do not automatically retry `transfer_sap` after an ambiguous result.
5. Do not manually promote the record to `Completed` or `Failed`. A future reconciliation protocol must prove the state of every transfer leg and append the evidence before a terminal transition is permitted.

The read-only lookup is for visibility and operational response; it is not an independent effect witness.

## Evidence in this change

- Integrity unit tests allow `Processing -> Indeterminate` only without a completion timestamp.
- Integrity unit tests reject `Indeterminate -> Completed`, `Indeterminate -> Failed`, and `Pending -> Indeterminate`.
- The ignored sweettest conductor case initializes an empty sender balance, triggers a transfer error at the debit boundary, verifies the stable payment reference is recorded as `Indeterminate`, and verifies retrying the same reference remains blocked.
- SDK client tests verify that a found `Indeterminate` record is preserved by the read-only lookup and an unknown reference returns `null`.

**Test limitation:** the zero-balance integration case exercises an error at the debit boundary. It does not simulate a successful debit followed by a failed credit, nor a dropped acknowledgement after a partial effect. The conservative state rule is applied to all ambiguous non-Ok/error outcomes because those cases cannot be excluded from the transfer-call response alone.

## What this does not solve

This change does not make the debit/credit pair atomic, add a durable cross-zome outbox, add provider-side idempotency, or implement independent settlement observation. It prevents the current bridge from claiming a determinate failure and inviting an unsafe retry where the transfer outcome is unknown. A dedicated reconciliation service and effect ledger remain necessary for safe terminal resolution.
