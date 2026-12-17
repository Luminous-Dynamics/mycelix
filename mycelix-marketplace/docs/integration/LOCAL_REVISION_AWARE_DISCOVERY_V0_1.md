# Local revision-aware discovery v0.1

**Status:** Implementation candidate on `feat/marketplace-local-discovery-query-20261217`  
**Base:** the exact head of the fork-aware Leptos migration branch  
**Scope:** local browse/query over an already validated `ListingCatalogSnapshotV1`

## Why this exists

The canonical Leptos client already reads a versioned listing snapshot and validates its local update-graph states. The browse experience builds a reusable `ListingBrowseIndex` once per immutable snapshot, then applies text/category/sort queries without revalidating or normalizing the whole catalogue on every keystroke. This makes the UI more efficient without promoting local observation into authority it does not contain.

This module is deliberately a local read-model operation. It does not call the Search zome, remote embedding service, reservation coordinator, seller messaging, payments or transaction mutations.

## Result lanes

| Lane | Source condition | User-facing meaning |
|---|---|---|
| Active | one locally observed head, listing status Active | active local candidate; not global-currentness or stock reservation |
| Inactive | one locally observed head, status Sold/Inactive/Deleted | retained state evidence; not purchasable |
| Conflict | multiple locally observed update-tree heads | all heads remain visible; no branch is chosen |

A search query may cause a conflict group to appear when one head matches, but the entire group is preserved. The query must not hide a sibling head or implicitly choose one.

## Query behavior

- Multi-term, case-insensitive AND matching over pre-normalized listing title, description and category label.
- The immutable index precomputes normalized text and title once when the snapshot changes; each query filters/sorts indexed references and clones only the returned view models.
- Optional category filter using the actual Marketplace `ListingCategory` enum.
- Deterministic sort by locally observed update timestamp or title A–Z; action hashes are stable tie-breakers.
- Search and sort run in the browser over the validated snapshot.
- Empty results mean "no match in this local observed snapshot", not "no matching listing exists in Marketplace".

No stemming, fuzzy matching, vector search, cross-lingual retrieval or remote query assist is claimed.

## Listing media

The canonical Listing DTO already contains `photos_ipfs_cids`. The Leptos listing card renders the first CID that passes a path-segment safety check, lazy-loads it via fixed IPFS gateways, and falls back to an explicit image-unavailable state. The path guard blocks URL path/query/fragment injection; it is not a cryptographic CID parser. The listing title is only a temporary alt-text fallback because the source DTO has no creator-authored media description/rights metadata.

## Deliberately omitted

### Price sorting

The current canonical Listing wire type has `price_cents` but no explicit currency field. It formats the value as dollars, but a generic marketplace client should not silently compare numeric minor units across currencies. Price sorting and budget filtering are withheld until currency/price semantics are explicit and validated.

### Inventory or availability claims

`quantity_available` is seller-authored listing data. The UI must label it as seller-reported. It is not a reservation or authoritative inventory observation. The current inventory reducer PR #7030 is a pure deterministic reducer over an admissible ordered event stream and explicitly does not implement distributed reservation admission.

### Global freshness/completeness

A `single_observed_head` is one update-tree leaf visible to this conductor. It is not proof of global DHT convergence, catalogue completeness, or a current seller offer. Coverage counters remain visible.

## Performance measurement

The local query benchmark separates two costs: `ListingBrowseIndex::from_snapshot` build time and repeated query-only latency at 25, 100, 1,000 and 10,000 listing roots. The benchmark uses synthetic records, fixed term/category queries and local in-memory data; it is not an end-to-end browser latency or SOTA comparison. Report build time and query p50/p95 separately.

## Qualification

The module validates the snapshot before filtering. Unit tests cover:
- multi-term AND search and case handling;
- category filtering;
- inactive records excluded from active results;
- conflicts remain separate and retain all observed heads;
- deterministic local sort;
- one-time index construction and repeat queries against the same immutable snapshot;
- query-index isolation from later mutation of the source snapshot object;
- empty result semantics and coverage retention;
- malformed snapshot rejection.

The existing pinned workflow `.github/workflows/furnishing-discovery-audit.yml` uses Rust 1.94.0 and runs `cargo fmt`, domain/client tests, explicit fixture mode, strict Clippy and the revision projection benchmark. It is activated for PR changes under `frontend-leptos/crates/marketplace-client/**` and `apps/marketplace-web/src/**`.

A green pure-unit workflow would establish the local query semantics for that exact source head. It would not prove live catalogue completeness, DHT freshness, seller-authoritative stock, search SOTA, or production readiness.

## Benchmark plan

Keep benchmark families distinct:

1. **Local browse semantics:** exact filters, conflict preservation, deterministic ordering, and latency over 25/100/1,000/10,000 synthetic roots.
2. **Mycelix human-judged intent corpus:** 300–500 queries spanning exact, substitute, complement, repair, rental, service, capability and multi-constraint tasks; use human relevance and relation labels.
3. **External product-search benchmarks:** WANDS (English product retrieval), Amazon ESCI (Exact/Substitute/Complement/Irrelevant) and MIPR (Chinese text+image Taobao search). MIPR's published Qwen3-VL reranker nDCG@10 of 60.11 is an external reference only; it is not a transferable Mycelix baseline.
4. **Safety and integrity:** hard-constraint false eligibility, unknown-as-pass, conflict suppression, unjudged-result exposure, price/currency correctness, and false inventory/availability claims.

Report nDCG@10, MRR and Recall@50 alongside per-relation confusion, conflict visibility, judged coverage, p50/p95 latency, and memory/index cost. Do not collapse them into one score.

## South African intent seed coverage

A starter set of 48 synthetic, unjudged English (South Africa) queries is maintained at `mycelix-marketplace/benchmarks/search/sa-local-intent/queries-en-ZA-v0.1.jsonl`. It spans product, repair, rental, service, capability, group purchasing and multi-path needs. The workflow checks only its structural integrity. These rows are not user logs, relevance labels or evidence of search quality. The annotation protocol requires independent judgments and native-speaker review before adding Afrikaans, isiZulu, isiXhosa, Sesotho, Setswana or code-switched variants.

## Next work

See `MARKETPLACE_CATALOGUE_DATA_MODEL_GAPS_V0_1.md` for the source-backed gap between the current Listing DTO and the target product-family / variant / seller-offer / cost / evidence / availability model.

- Add explicit currency and offer identity before price-aware cross-seller ranking.
- Add independent seller Offer projections only when source-backed zome types exist.
- Add product-group / variant identity without inheriting seller offer or stock.
- Keep conflict resolution controls absent until the relevant authority evidence is present.
- Build a South African, multilingual, consented benchmark rather than treating Chinese or English shopping data as a proxy for local query quality.
