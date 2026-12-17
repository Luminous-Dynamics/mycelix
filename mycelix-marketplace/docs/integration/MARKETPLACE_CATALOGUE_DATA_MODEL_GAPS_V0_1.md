# Marketplace catalogue data-model gaps v0.1

**Status:** Source-backed gap analysis; proposed target model only  
**Current source:** canonical `marketplace-domain::Listing` and `ListingOutput` on the fork-aware Leptos migration branch  
**Purpose:** prevent the frontend from inventing product, offer, cost, evidence or inventory facts that the current DTO cannot represent

## 1. Current Listing contract

The current typed Listing contains:

- title and free-text description;
- integer `price_cents`;
- one broad `ListingCategory`;
- IPFS photo CIDs;
- seller-reported `quantity_available`;
- listing lifecycle status;
- one listing-level `EpistemicClassification`;
- created/updated timestamps.

`ListingOutput` adds the exact observed action hash and seller agent key. The revision-aware read returns a stable listing root, local observed update-tree state, head records, and counters describing the local link snapshot.

This is useful for a first listing vertical slice. It is not yet a normalized product catalogue plus commercial offer model.

## 2. Current limitations and safe UI behavior

| Missing or ambiguous data | Why it matters | Safe current behavior |
|---|---|---|
| Explicit ISO currency | `price_cents` cannot safely be compared across currencies | Display the legacy source-formatted amount with provenance; withhold cross-listing price sort/budget filters until currency is explicit |
| Required/optional landed-cost components | Delivery, tax, handling, assembly and deposits may change the true total | Do not label headline price as delivered total |
| Product-family / variant identity | Width/color/material variants should group, but exact configurations need their own identity | Keep existing Listing records separate; do not infer family/variant equivalence from title similarity |
| Seller-specific Offer identity | Two sellers can offer one product variant with distinct terms and condition | Treat each Listing as its own seller-authored listing; don't merge by title or image |
| Condition (new/used/refurbished) | Condition changes value, warranty and eligibility | Do not infer condition from listing text or epistemic class |
| Claim-level evidence records | Listing-level epistemic classification doesn't say which fact is supported by which source | Show the classification as a listing-level source field, not a verified product badge |
| Claim issuer, method and scope | A repairability/material/safety claim may apply to one batch, variant or test context | Do not use claim text as filterable verified fact |
| Valid time and recorded/known time | Late or revoked evidence can alter historical interpretation | Do not render an unversioned claim as timeless |
| Offer revision and terms revision | Price, delivery and terms can change independently of product identity | Bind any future action to exact offer revision/terms digest |
| Locality-scoped availability | A quantity in a listing is not a current stock observation for a specific delivery zone | Label quantity as seller-reported; never call it reserved or confirmed stock |
| Image rights / media metadata | IPFS CID alone does not express copyright, consent, derivative rights or alt text | Render only safe CID path segments through fixed gateways; label gateway failure; treat rights/alt metadata as separate claims |
| Trust/reputation evidence | Legacy Svelte browse code assigns placeholder seller trust scores (85/80) and uses them for sorting/badges | Do not port these placeholders into canonical Leptos; show actual sourced claim/proof state or explicitly unknown |
| Product type / attributes | Broad categories like Home & Garden are insufficient for furniture/geometry filtering | Keep item identity review-required; don't claim dimensions or compatibility |
| Delivery/fulfilment commitment | Locality, route, lead time and fulfilment terms aren't represented | Don't claim local delivery or delivery dates based only on seller location |

## 3. Paradigm: canonical thing, commercial offer, and proof are separate graphs

A stronger model separates:

### Product family
Represents a durable family identity and declares the exact dimensions across which variants differ. Example: a modular desk family varying by width and surface material. It has no seller price, quantity or availability.

### Product variant
Represents one exact configuration with stable attributes, identifier(s), revision and product-specific media. A 120 cm desk is not interchangeable with a 140 cm desk just because both belong to the same family.

### Seller offer
Represents one seller's commercial terms for one exact variant: condition, currency, amount, offer revision, warranty/returns, delivery scope, lead time, and whether it is an active quote or an offer ready for acceptance. Two sellers can point to the same variant but have separate offers.

### Cost breakdown
Represents required/optional/included/conditional cost components in one currency and minor-unit exponent. Each amount is confirmed, estimated or unknown and references a source/validity interval. A confirmed total exists only when all required components are confirmed.

### Availability observation
Represents an observation for one exact offer revision and location/fulfilment scope. It identifies authority class, observation/recording times, freshness policy and source. Public index/seller assertion/external feed remain distinct from inventory authority.

### Claim/evidence record
Represents a predicate/value asserted about a product, variant, batch, offer or seller, together with claimant/issuer, epistemic class, source/method, scope, valid time, recorded time, and dispute/revocation lineage.

### Reservation / transaction
A reservation is a capacity-affecting commitment bound to an exact Offer revision, seller authority, quantity, terms and idempotency intent. A purchase/transaction is a separate durable agreement. A pure reducer over an ordered event stream does not itself establish distributed admission or global exclusivity.

## 4. Media and legacy UX audit

The old Svelte `PhotoGallery.svelte` constructs public IPFS gateway URLs from listing CIDs and the browse page retries a second gateway. The canonical Leptos card previously showed `PROVENANCE / IMAGE PENDING` despite the DTO carrying `photos_ipfs_cids`. The current local discovery branch displays safe CID references and an explicit "verified image retrieval not connected" state; it does not hotlink public gateways.

IPFS documentation now recommends `@helia/verified-fetch` for browser subresources such as `<img>`. The verified-fetch path resolves `ipfs://` references and verifies retrieved bytes against the CID. Public gateways such as `ipfs.io` and `dweb.link` are best-effort and are not trusted/always-available image origins; production needs a managed/self-hosted retrieval and cache strategy. The branch has not yet added verified-fetch because the canonical bridge is pinned by `package-lock.json` and a dependency lockfile must be generated by a real npm install workflow, not manually guessed.

The local CID guard blocks path/query/fragment injection only. It is not a CID parser, content verification, rights check or alt-text validator. Media rights, licence/consent, creator-supplied alt text, MIME type, byte-size limits and moderation are separate requirements.

The legacy Svelte browse page assigns hard-coded placeholder seller trust scores (85 for live-loaded rows and 80 for mock rows). Its "Highest Trust Score" sort and trust badges are not evidence-backed. Do not port these into Leptos. A future reputation/proof surface should display source, claim scope, proof state, validity and dispute/revocation rather than one synthetic score.

## 5. Migration plan

1. Preserve existing Listing wire DTO and legacy endpoints for compatibility.
2. Add new versioned read models and explicit entry types only after coordinator/integrity source review.
3. Introduce product family and variant identity separately from seller offers.
4. Add currency and offer terms before cross-seller price comparison.
5. Add claim-level evidence and bitemporal semantics before verified attribute filters.
6. Add locality-scoped inventory observations and explicit authority before stock labels.
7. Bind reservation/purchase mutations to exact offer revision and terms digest; use the versioned listing-revision guard as a separate precondition, not a substitute for offer/stock authority.
8. Maintain a legacy projection lane: old Listing can be displayed, but missing currency, condition, terms, claim scope or stock authority remain unknown.
9. Migrate public SSR/structured data only when the product/variant/offer record satisfies the relevant eligibility rules.

No synthetic DTO should be wired to a non-existent zome function. Every frontend field must map to a verified source field or be labelled as a proposed future contract.

## 6. Benchmark consequences

Measure independently:

- product family grouping precision/recall, over-merge and under-merge;
- seller-offer binding correctness and cross-offer contamination (target: zero);
- currency/price comprehension and complete-cost correctness;
- stale/wrong-locality offer or availability display rate;
- claim-scope/issuer/temporal interpretation accuracy;
- duplicate intent/reservation effects and admission conflicts;
- product fit vs commercial actionability false-positive rate.

For search, use WANDS, ESCI and MIPR as distinct external tasks, not interchangeable SOTA scores. MIPR is Chinese multimodal intent-to-product retrieval; WANDS is English home-furnishing relevance; ESCI supplies exact/substitute/complement/irrelevant distinctions. Build a separately judged South African multilingual/code-switching and service/repair/capability corpus.

## 7. Exit criteria before production use

- Every data field is source-backed by an integrity/coordinator schema and validation rule.
- Currency is explicit, not inferred.
- Product group cannot carry price/availability; seller Offer binds to one exact variant.
- Cost totals fail closed with required unknown components.
- Availability matches exact offer revision and location scope with authority and freshness evidence.
- Claim classes cannot be silently upgraded by signatures or seller ratings.
- A purchase/reservation action rechecks exact current offer/terms and authoritative capacity.
- Snapshot, offer and claim replay can reproduce what was known at the decision time.
