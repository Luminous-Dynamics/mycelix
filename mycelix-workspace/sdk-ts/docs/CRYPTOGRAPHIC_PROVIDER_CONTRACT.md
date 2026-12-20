# Mycelix TypeScript PQC provider contract

## Status

The SDK bridge module is an envelope, registry and provider boundary. It is not
itself a cryptographic implementation. No built-in provider is configured by
default. Key generation and signing fail closed without an explicitly injected
provider; verification reports `verificationStatus: unavailable` and
`valid: false` when no provider is configured.

The previous implementation generated unrelated random public/private byte
arrays, produced HMACs with the private bytes, recomputed HMACs using public
bytes, and then ignored failed comparisons while returning `valid: true`.
That behavior is removed by this change.

## Provider requirements

A production provider must use a reviewed implementation of the exact
algorithm and parameter set, validate key encodings, bind signatures to the
provided transcript, and reject all malformed or invalid signatures. The
provider's `assuranceLevel` is an application-supplied declaration, not a
certification; review and deployment evidence remain necessary.

Unit tests use an explicitly named `test-only` HMAC fixture. It is a symmetric
test double and is not ML-DSA, SLH-DSA, Ed25519 or a post-quantum signature.

## Algorithm identity

Pre-standardization `Dilithium3`/`Dilithium5` and `SPHINCS+` names are not
silently aliased to final FIPS 204 ML-DSA or FIPS 205 SLH-DSA identifiers.
Falcon512 is a different signature family and is never assigned an ML-DSA
identifier. Legacy names remain in the TypeScript union only so old records can
be parsed and migrated explicitly; new key generation/signing rejects them.

ML-KEM is key encapsulation, not a signature algorithm. Ed25519 is classical,
not post-quantum. The Ed25519 + ML-DSA hybrid label is not presented as a
standardized construction by this module.

The `ALGORITHM_IDS` values are Mycelix-private protocol identifiers. They are
not registered COSE/JOSE algorithm numbers or multicodec allocations.

## Signature transcript v2

Version 2 signs a domain-separated, length-prefixed transcript containing the
protocol version, algorithm identifier, key ID, signer DID, signing time,
content hash and nonce. Cross-hApp message bodies use deterministic key
ordering over constrained JSON values. Old envelopes without protocol version
2 fail closed and require an explicit migration/re-signing policy.

## Replay and historical key retention

Nonce reservations are created before awaiting provider verification to avoid
concurrent duplicate acceptance. Invalid signatures release reservations;
successful verification retains them for the configured replay window.
Capacity exhaustion fails closed. The in-memory key manager does not delete
revoked or expired public keys, because those records can be required for
historical signature assessment. Durable retention and bitemporal compromise
assessment belong to the application layer.

## Not yet provided

- A production Rust/WASM/Node provider adapter.
- FIPS 204/205 known-answer test integration for the selected provider.
- Side-channel review, key custody/HSM integration and algorithm-specific
  malformed-key fuzzing.
- COSE/JOSE wire interoperability and independent cross-language vectors.
- External cryptographic audit.

Until those gates are met, the SDK bridge must not be described as providing
production PQC signatures on its own.
