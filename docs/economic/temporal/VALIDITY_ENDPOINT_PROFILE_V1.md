# Mycelix canonical validity endpoint payload profile V1

Status: research/reference profile. This profile is implemented in
`tools/economic/temporal-range-index/reference/go/endpoint_mapper.go`.
It is not yet a promoted production schema and does not reinterpret legacy
JSON assertion payloads.

## Purpose

A validity interval is derived from separate, accepted endpoint assertions.
Endpoints must carry the same explicit `validity_interval_ref`. Subject/claim
identity alone is insufficient: a subject may have several disjoint validity
episodes, including revocation followed by re-issuance.

The profile represents intervals as half-open ranges:

```
valid_from <= query_instant < valid_to
```

A finite end is exclusive. An open end exists only when an explicit
`VALIDITY_OPEN_END` endpoint is supplied. An absent `VALID_TO` endpoint is
not an open interval.

## Canonical payload encoding

The payload is binary and versioned by the eight-byte magic `MYCITAE1`.
All strings are non-empty UTF-8, each at most 1,024 encoded bytes. Each string
is prefixed by its unsigned 16-bit big-endian byte length. Payloads are at most
5 KiB.

Field order:

1. Magic: 8 bytes, ASCII `MYCITAE1`.
2. `assertion_id`: u16 length + UTF-8 bytes.
3. `subject_ref`: u16 length + UTF-8 bytes.
4. `claim_id`: u16 length + UTF-8 bytes.
5. `validity_interval_ref`: u16 length + UTF-8 bytes.
6. Endpoint kind: one byte.
7. Kind-specific payload:
   - `0x01 VALID_FROM`: signed i64 seconds (two's-complement bit pattern, big-endian) + u32 nanoseconds (big-endian).
   - `0x02 VALID_TO`: same 12-byte instant representation.
   - `0x03 OPEN_END`: no instant bytes.

Nanoseconds must be in [0, 1,000,000,000). Unknown tags, empty/oversized
strings, invalid UTF-8, truncation, non-zero instant data on OPEN_END, and
trailing bytes are rejected. The assertion digest in the canonical knowledge
receipt is SHA-256 of these exact payload bytes.

## Pairing rules

Pairing is scoped by the verifier query, accepted owner history/cut, verifier,
and immutable policy epoch already bound in the accepted receipt and query
scope. For one exact `validity_interval_ref`:

- exactly one `VALID_FROM` is required;
- exactly one terminal endpoint is required: one `VALID_TO` or one
  `VALIDITY_OPEN_END`;
- finite and open terminal assertions cannot coexist;
- endpoints with different interval references are never paired;
- multiple starts or multiple terminal endpoints are Conflict;
- missing start or terminal endpoint is Incomplete / Indeterminate;
- a start/end pair whose end is not after the start is rejected by the
  interval-record validator.

The output is ordered by the bytewise lexical order of
`validity_interval_ref`. Each interval projection preserves both endpoint
assertion IDs, receipt digests, payload digests, exact endpoint times, owner
sequences, and log leaf indices. Its interval-record receipt digest commits to
the exact scope, owner/history/cut, interval identity, subject/claim, and both
endpoint commitments.

## Complete-prefix replay boundary

The Go mapper does not accept a detached endpoint list as proof of completeness.
It replays the declared owner-log prefix:

- every log leaf index must be present exactly once and in order;
- owner sequence order and declared gap ranges must map to those leaf indices;
- every canonical knowledge receipt leaf must have exactly one projection;
- the projection's canonical receipt bytes, owner, verifier, policy epoch,
  assertion ID, sequence, receipt digest, assertion digest, and payload bytes
  must match;
- ordinary non-receipt owner-log leaves remain included in the log-root replay;
- the RFC 9162 owner-log root is recomputed using the streaming MTH accumulator;
- every recognized temporal receipt payload must decode under this exact
  endpoint profile before any interval is emitted;
- the resulting interval-tree root must match the owner binding in the replay
  audit path.

The result states `ReceiptLogRootRecomputedButTrustExternal`: the inventory
reconstructs the root, but the checkpoint/signature/key/witness system that
authenticates the root is a separate layer. A Merkle proof is not a source of
root trust by itself.

## Corrections and concurrency

This V1 endpoint mapper deliberately does not resolve corrections. If an
owner prefix contains multiple starts or terminal endpoints for one interval
reference, it returns Conflict rather than choosing the last timestamp, the
largest sequence, or the lexically last assertion.

A future correction profile must include explicit supersession references and
correction lineage, resolve only against a verifier-accepted causal frontier,
and distinguish a unique maximal correction from concurrent incomparable
heads. Corrections must not change interval identity. No wall clock or
last-writer-wins rule may be substituted for the frontier semantics.

## Compatibility

Legacy JSON assertions (including historical synthetic fixtures) do not
automatically satisfy this binary profile and cannot be promoted to complete
interval projections by guessing date fields or pairing endpoints by subject
and claim. A future migration must be explicit, versioned, and produce new
canonical payload bytes and receipts. Existing receipt digests and historical
proof roots must not be silently rewritten.

## Qualification and nonclaims

The exact-head Go workflow checks canonical decoding, strict pairing,
full-owner-prefix replay, interval-root reconstruction, and endpoint mapping
benchmarks. The benchmark is a smoke harness, not stable performance
qualification. Independent Rust temporal-interval profile parity, correction
resolution, authenticated signed checkpoints, independent witnesses/gossip,
and production key lifecycle remain unimplemented.

This profile proves a deterministic mapping from the supplied canonical
accepted endpoint assertions under the exact scope and owner prefix. It does
not prove real-world event truth, trusted time, legal effect, global absence,
or authority to make payments or other external mutations.
