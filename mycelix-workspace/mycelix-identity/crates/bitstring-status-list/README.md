# Mycelix Bitstring Status List core — reference implementation v0.1

This crate implements the W3C Verifiable Credentials Bitstring Status List v1.0 wire-level core in Rust:

- 131,072-bit (16 KiB) default minimum and configurable larger lists;
- W3C's left-most-bit-first index convention (index 0 is the high bit of byte 0);
- GZIP then Multibase base64url-no-padding encoding with the `u` prefix;
- separate `revocation` and `suspension` lists, with revocation irreversible and suspension reversible;
- W3C credential-status pointers and an unsigned `BitstringStatusListCredential` JSON shape;
- restoration from persisted uncompressed or W3C-encoded list bytes for restart/republication;
- randomly sampled index selection behind an atomic durable reservation-store contract.

## Important integration boundary

This is not a live publisher and does not produce signed credentials. `unsigned_credential()` returns an unsigned payload only. The caller must sign it with the issuer's configured VC proof mechanism, publish it at the exact HTTPS URL used by `statusListCredential`, and make that endpoint dereferenceable.

The `IndexReservationStore` implementation is security-critical. It must atomically reserve `(status-list URL, purpose, index)` across all writers. The included in-memory test store is not suitable for production. A DHT lookup alone is not a uniqueness transaction; use a single serialized issuer-cell/source-chain writer or a storage backend with a unique constraint and durable commits. Restore/reconcile the private allocation registry before allocating after restart.

The crate does not verify VC proofs, fetch HTTP, validate issuer trust, check list freshness, interpret arbitrary custom `statusPurpose` values, implement HTTP caching/OHTTP/CDN delivery, or enforce care-service effects. Those remain explicit integration tasks. Unknown or missing evidence must result in HOLD/INDETERMINATE at the authorization boundary, not ACTIVE.

## Current source-tree finding

The current Mycelix identity issuer still emits `statusListIndex: "0"` and `statusListCredential: None` when `enable_revocation` is true. This crate does not silently change that path. The next integration PR should wire a durable allocator and publisher URL before using the new pointer in issued credentials.

## Local verification status

The crate includes Rust unit tests and a W3C Recommendation fixture. The preparation environment did not have `rustc` or `cargo`, so the Rust tests have not been executed here. A CI result is required before claiming that this Rust crate compiles or passes tests.
