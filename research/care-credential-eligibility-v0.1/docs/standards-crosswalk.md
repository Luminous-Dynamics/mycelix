# Standards Crosswalk

| Reference | Existing contribution | Deliberate reuse | Mycelix-specific missing composition |
|---|---|---|---|
| W3C VC Data Model 2.0 | Credential model and credentialStatus extension point | Keep portable VC/status references; do not invent a new VC model | Join issuer credential ID to Commons durable action hash and holder |
| W3C Bitstring Status List v1.0 | Compact issuer status for revocation/suspension; holder-stapled delivery | Use issuer-signed BitstringStatusListCredential with exact statusListCredential URL and allocated statusListIndex | Current issuance sets index "0" and statusListCredential=None; no usable status-list VC pointer/publisher/index allocator is demonstrated |
| OpenFGA consistency modes | Per-query choice between latency and higher consistency | Select freshness/consistency mode per risk of the requested effect | Distinguish INDETERMINATE from ACTIVE and retain a task/issuer receipt |
| OAuth 2.0 Token Revocation, RFC 7009 | Revocation endpoint behavior and propagation limitations for resource servers | Treat revocation as distributed propagation, not a single successful RPC | Tie issuer revocation freshness to the care task and independent consent |

## W3C Bitstring details material to the Mycelix source audit

Section 2.1 requires statusListIndex to be a non-negative base-10 integer string and statusListCredential to be a URL whose dereferenced VC type includes BitstringStatusListCredential. Section 2.2 requires the list VC type, credentialSubject type, statusPurpose and credentialSubject.encodedList. The index is the only link from the entry to its status bit. The status-list VC's own id is OPTIONAL. Bind the retrieved response to the exact dereference URL from the entry pointer instead of requiring the optional id field. The original VC issuer and the status-list VC issuer may differ. See https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/.

The source audit found Mycelix assigns index "0" and statusListCredential=None. Zero is valid by itself; the missing URL prevents dereferencing. Reusing zero for multiple credentials on one list and purpose would alias all of them to the same bit. The optional status-entry id is not the list URL. The local adapter profile also requires HTTPS and a snapshot digest/freshness window; those are stricter project controls, not W3C MUST requirements.

## Non-claims

This crosswalk does not claim W3C certification, OAuth conformance, OpenFGA equivalence, global consistency or novelty of least privilege/revocation. The incremental hypothesis is about composing existing standards into a testable care workflow with explicit identity mapping, evidence freshness, separate consent and no false-positive ACTIVE from missing local evidence.

## Extensibility and generation details

W3C specifies statusPurpose as one or more strings. The profile treats known revocation/suspension semantics as actionable; an unknown ecosystem-defined string is held as INDETERMINATE until its meaning is governed and implemented. W3C's generation procedure defaults to 131,072 entries, requires a GZIP-compressed bitstring represented as Multibase base64url, defines bit order, recommends random index assignment, and recommends privacy-preserving publication such as OHTTP or a third-party CDN. The local oracle does not yet perform any of those generation/transport/decoding steps; it only validates the adapter's assertions and pointer shape. See [the Recommendation's data model](https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/#bitstringstatuslistcredential), [generation algorithm](https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/#generate-algorithm), and [privacy considerations](https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/#privacy-considerations).

Holochain's DHT receipts establish that specific peers validated and stored operations, not that every verifier has an up-to-date view forever. This is why an unqualified missing link cannot serve as an issuer-issued ACTIVE attestation; see the [validation receipts documentation](https://developer.holochain.org/build/validation-receipts/).
