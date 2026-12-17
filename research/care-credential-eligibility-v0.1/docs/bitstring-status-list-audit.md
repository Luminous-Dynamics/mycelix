# Bitstring Status List Source Audit

**Finding:** the current Identity VC issuance path does not populate a dereferenceable W3C Bitstring Status List pointer.

Source reviewed:
- mycelix-workspace/mycelix-identity/zomes/verifiable_credential/coordinator/src/lib.rs, issuance block around lines 298–304.
- mycelix-workspace/mycelix-identity/zomes/verifiable_credential/integrity/src/lib.rs, CredentialStatus model around lines 93–105.

The current issuance object has type = BitstringStatusListEntry, statusPurpose = revocation, statusListIndex = "0", and statusListCredential = None.

W3C Bitstring Status List v1.0 requires a non-negative decimal-string index and a URL in statusListCredential whose dereferenced VC has type including BitstringStatusListCredential. The statusListIndex is the only link from the credential to its status bit. The optional status-entry id is not a substitute for the list URL. A status list VC places encodedList inside credentialSubject, whose type is BitstringStatusList; the subject's statusPurpose is one or more strings. See the W3C Recommendation §§2.1–2.2: https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/.

**Index 0 is valid.** The defect is the absent list URL, which makes the pointer unusable, and the absence of a list issuer/index allocation path in the reviewed issuance block. Assigning every credential index 0 would cause collisions once credentials are associated with the same status list and purpose.

The status-list VC's own id is optional in W3C v1.0. The adapter must bind the response to the exact URL it dereferenced from the entry pointer; an optional id is not a required dereference receipt. The status-list VC's own id is OPTIONAL in W3C v1.0. A verifier binds the returned object to the exact URI it actually dereferenced from the entry pointer; the optional id field is not a required dereference receipt. The W3C standard permits the status-list credential issuer to differ from the original VC issuer. Mycelix therefore needs a distinct trust policy for status-list issuers; the reference adapter models that separation. It additionally requires a local audit digest and freshness window. Those are local controls, not W3C wire fields.

## Required implementation before claiming Bitstring Status List support

1. Maintain a BitstringStatusListCredential publisher with an issuer key, protected update path and status-list URI.
2. Allocate unique randomized indexes per (status-list URI, statusPurpose). Serialize allocation so concurrent issuance cannot reserve the same slot.
3. Issue each VC with both the allocated statusListIndex and exact statusListCredential URL. Do not substitute the optional entry id.
4. Generate/sign status-list VCs with credentialSubject.type = BitstringStatusList, the relevant purpose(s), and GZIP-compressed Multibase base64url credentialSubject.encodedList.
5. Publish validity bounds and version/digest receipts; test stale-list rejection and update propagation.
6. Verify the status-list issuer separately from the original VC issuer, and attest the exact dereference URL.
7. Add cross-language known-answer vectors for decompression, bit ordering, index extraction and signature verification.

Until that lifecycle exists, strict issuance should not claim W3C Bitstring Status List status. Either defer the credentialStatus pointer in strict mode or use a separate, clearly named Mycelix revocation mechanism rather than emitting an incomplete standard-shaped object.

## Local reference check

src/bitstring_status.py checks pointer shape, list VC type/purpose, placement of credentialSubject.encodedList, dereference URL binding, separate status-list issuer trust, adapter-asserted proof validation, freshness and the decoded 1-bit status. It does not fetch the VC, verify its proof, decompress the list or decode the bit. benchmarks/bench_status_list_v0.py is a deterministic negative-control sweep, not an interoperability result.

## Additional normative generation and privacy requirements

The W3C generation algorithm defaults to a minimum of 131,072 entries unless an ecosystem specification establishes a different lower bound. The encoded list is Multibase base64url without padding over a GZIP-compressed bitstring; the uncompressed bitstring must be at least 16 KB, with index zero at the left-most bit. The current oracle deliberately does not fetch, decompress, expand, check minimum length or independently decode a bit. Its tiny fixture string is a shape test only, not a valid production list. See [W3C §3.1](https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/#generate-algorithm) and [§2.2](https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/#bitstringstatuslistcredential).

Issuers SHOULD publish status-list credentials through privacy-preserving delivery that does not expose which holder/credential is being checked, such as Oblivious HTTP or a CDN not operated by the issuer. Holder stapling can avoid a verifier fetch; a verifier may reject a stapled list when it needs a fresher version. Design the eventual adapter around cacheable public lists, bounded validity/freshness, and no per-credential query to the original issuer where possible. See [W3C §3.1](https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/#generate-algorithm) and [§6.4](https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/#content-distribution-networks).

W3C defines `statusPurpose` as one or more strings; common standardized purposes include `revocation`, `suspension`, `refresh`, and `message`, but the string is extensible. The reference validator therefore distinguishes a malformed empty/non-string purpose from an unrecognized custom purpose: the latter is **INDETERMINATE** under this care-specific profile, because its semantics are not implemented here. See [W3C §2.1–2.2](https://www.w3.org/TR/2025/REC-vc-bitstring-status-list-20250515/#bitstringstatuslistentry).
