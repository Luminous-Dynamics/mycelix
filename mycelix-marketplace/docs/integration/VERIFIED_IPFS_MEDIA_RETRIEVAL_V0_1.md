# Verified IPFS media retrieval v0.1

**Status:** Architecture contract and source gap documented; verified-fetch dependency not yet added  
**Target integration:** canonical Leptos app and its existing `frontend-leptos/bridge` npm build  
**Date:** 17 December 2026

## 1. Problem

The Marketplace Listing DTO contains `photos_ipfs_cids`, but a CID is an expected content identifier, not proof that bytes returned by a URL match that identifier. A direct `<img src="https://gateway/ipfs/{cid}">` trusts the gateway's response unless the browser verifies the content.

Public IPFS gateways are best-effort infrastructure. They can be unavailable, rate-limited, blocked or changed. The public utilities should not be treated as production origins or as the Marketplace's own availability guarantees.

## 2. Recommended browser path

Use `@helia/verified-fetch` for browser subresources such as `<img>`:

- Accept only an `ipfs://` URI after parsing and validating the CID and path.
- Resolve the content through the Helia/verified-fetch browser mechanism.
- Verify retrieved bytes against the CID before making them available as a browser resource.
- Reuse one configured retrieval instance per application session; do not instantiate a node/fetch stack for every image.
- Respect abort signals, visibility/lazy loading, concurrency limits, byte-size limits and media type allowlists.
- Cache verified immutable content by CID, not by seller-supplied mutable URL.
- Surface unavailable, invalid-CID, unsupported-media, integrity-failure and timeout states separately.
- Never silently fall back to an unverified gateway URL after verification fails.

IPFS documentation describes `verifiedFetch('ipfs://{CID}/path')` for browser subresources; the verified-fetch package checks bytes against their CID and may use direct peer retrieval with trustless gateway fallback. Verify exact package/API behavior and compatibility at implementation time.

## 3. Integration location

The existing `frontend-leptos/bridge` is the canonical TypeScript/esbuild integration point. Its `package.json` currently pins `@holochain/client@0.20.5`, MessagePack and buffer; its build emits `apps/marketplace-web/public/holochain-bridge.js`.

A verified media adapter should be a distinct module/export (e.g. `createVerifiedMediaUrl` / `VerifiedMediaProvider`), not folded into zome-call transport. This avoids mixing Holochain authority and media retrieval trust.

The dependency and `package-lock.json` must be generated together by a real npm install/lockfile workflow. Do not guess lockfile integrity values or manually invent transitive dependency records. The current local discovery PR intentionally stops at CID-reference display until this lockfile operation can be performed reproducibly.

## 4. Trust and privacy properties

- CID verification establishes that retrieved bytes match the requested content identifier. It does **not** establish copyright, consent, seller identity, factuality, safety, product authenticity or claim truth.
- A valid CID may refer to malicious or inappropriate content. Apply media-type and byte-size restrictions, decode safely, avoid SVG/script execution, and keep untrusted markup inert.
- Do not leak private buyer criteria through media gateway requests. Media retrieval should be keyed only by the public CID and explicit path.
- Avoid third-party analytics/image proxy leakage by default.
- Alt text must come from creator/seller-provided descriptive metadata or a carefully worded neutral fallback; do not infer product features from pixels.
- Product media rights, licence and takedown/dispute state need separate provenance fields.

## 5. Failure semantics

| Failure | UI behavior |
|---|---|
| CID syntax invalid | Show invalid reference; do not fetch |
| Retrieval timeout/unavailable | Show retryable unavailable state; retain CID |
| Bytes do not verify against CID | Show integrity failure; never display those bytes |
| Unsupported or disallowed media type | Show unsupported media state |
| Size limit exceeded | Abort and show media limit state |
| Component unmounted | Abort outstanding work and release object URL/resources |
| Cache hit for same CID | Reuse previously verified immutable bytes only if cache policy remains valid |

Do not replace an integrity failure with a generic "image unavailable" that hides the security distinction. Provide a non-technical explanation with a machine-readable diagnostic code for logs.

## 6. Performance and qualification

Benchmark separately:
- cold retrieval latency p50/p95;
- warm verified cache latency p50/p95;
- bytes transferred and time-to-first-render;
- peer vs trustless-gateway route distribution where observable;
- abort effectiveness and memory retained after navigation;
- concurrency limits under many listing cards.

Security gates:
- zero unverified bytes rendered;
- zero redirect fallback to plain unverified gateway URLs;
- malformed CID/path, wrong codec, wrong digest and truncated response negative tests;
- content type and byte limit enforced;
- abort/resource cleanup on route change;
- no raw query, budget or private buyer constraints in media requests.

These are release gates, not current achievements.

## 7. Sources

- IPFS docs: Gateway changes and verified-fetch guidance — https://docs.ipfs.tech/how-to/gateway-best-practices/
- IPFS verified fetch package — https://www.npmjs.com/package/@helia/verified-fetch
- IPFS browser and service-worker gateway overview — https://blog.ipfs.tech/
- Current CID parsing/content verification — https://docs.ipfs.tech/concepts/content-addressing/
