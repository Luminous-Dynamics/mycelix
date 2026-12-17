//! Pure local discovery over an already validated listing-revision snapshot.
//!
//! Build a `ListingBrowseIndex` once when the snapshot changes, then reuse it
//! for keystroke-level local queries. This module does not call the Search zome,
//! infer global freshness, or turn seller-reported quantity into reserved stock.

use crate::{validate_listing_catalog_snapshot_v1, ClientError};
use std::collections::{BTreeMap, BTreeSet};

use marketplace_domain::{
    ActionHash, ListingCatalogSnapshotV1, ListingCategory, ListingOutput,
    ListingResolutionState, ListingStatus,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ListingBrowseSort {
    /// BM25 lexical relevance with a 2x title-field weight.
    #[default]
    Relevance,
    /// Newest timestamp on the locally observed listing action first.
    RecentlyUpdated,
    /// Stable alphabetical ordering by listing title.
    TitleAscending,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ListingBrowseQuery {
    /// Whitespace-delimited terms; every term must occur in the local text index.
    pub text: String,
    pub category: Option<ListingCategory>,
    pub sort: ListingBrowseSort,
}

impl Default for ListingBrowseQuery {
    fn default() -> Self {
        Self {
            text: String::new(),
            category: None,
            sort: ListingBrowseSort::Relevance,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ListingBrowseItem {
    pub root_listing_hash: ActionHash,
    pub listing: ListingOutput,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ListingConflictGroup {
    pub root_listing_hash: ActionHash,
    /// All locally observed branches are retained. Search may cause the group
    /// to appear, but never removes a non-matching branch or selects a winner.
    pub heads: Vec<ListingOutput>,
    pub revision_count: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ListingBrowseCoverage {
    pub observed_link_count: u32,
    pub unique_listing_count: u32,
    pub single_observed_head_count: u32,
    pub concurrent_head_listing_count: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ListingBrowseResult {
    pub active: Vec<ListingBrowseItem>,
    pub inactive: Vec<ListingBrowseItem>,
    pub conflicts: Vec<ListingConflictGroup>,
    pub coverage: ListingBrowseCoverage,
}

impl ListingBrowseResult {
    pub fn is_empty(&self) -> bool {
        self.active.is_empty() && self.inactive.is_empty() && self.conflicts.is_empty()
    }
}

#[derive(Clone, Debug)]
struct IndexedSearchDocument {
    normalized_title: String,
    title_terms: BTreeMap<String, u32>,
    body_terms: BTreeMap<String, u32>,
    title_length: usize,
    body_length: usize,
    category: ListingCategory,
}

#[derive(Clone, Debug)]
struct IndexedListingItem {
    item: ListingBrowseItem,
    document: IndexedSearchDocument,
}

#[derive(Clone, Debug)]
struct IndexedConflictGroup {
    group: ListingConflictGroup,
    /// One document per branch, used only to decide whether the whole conflict
    /// group is relevant to the query.
    documents: Vec<IndexedSearchDocument>,
}

/// Validated, reusable local search index for one immutable catalogue snapshot.
///
/// Construct this once per snapshot and call `query` as the participant changes
/// text/category/sort controls. A new snapshot requires a new index.
#[derive(Clone, Debug)]
pub struct ListingBrowseIndex {
    active: Vec<IndexedListingItem>,
    inactive: Vec<IndexedListingItem>,
    conflicts: Vec<IndexedConflictGroup>,
    document_frequency: BTreeMap<String, usize>,
    average_title_length: f64,
    average_body_length: f64,
    document_count: usize,
    coverage: ListingBrowseCoverage,
}

impl ListingBrowseIndex {
    /// Validates the snapshot once and precomputes normalized search documents.
    pub fn from_snapshot(snapshot: &ListingCatalogSnapshotV1) -> Result<Self, ClientError> {
        validate_listing_catalog_snapshot_v1(snapshot)?;

        let mut active = Vec::new();
        let mut inactive = Vec::new();
        let mut conflicts = Vec::new();

        for resolution in &snapshot.listings {
            match &resolution.state {
                ListingResolutionState::SingleObservedHead => {
                    let listing = resolution.sole_observed_head.as_ref().ok_or_else(|| {
                        ClientError::Decode(
                            "validated single-head resolution lost its observed head".into(),
                        )
                    })?;
                    let indexed = IndexedListingItem {
                        item: ListingBrowseItem {
                            root_listing_hash: resolution.root_listing_hash.clone(),
                            listing: listing.clone(),
                        },
                        document: search_document(&listing.listing),
                    };

                    if matches!(&listing.listing.status, ListingStatus::Active) {
                        active.push(indexed);
                    } else {
                        inactive.push(indexed);
                    }
                }
                ListingResolutionState::ConcurrentHeads => {
                    let heads = resolution.heads.clone();
                    let documents = heads
                        .iter()
                        .map(|head| search_document(&head.listing))
                        .collect();
                    conflicts.push(IndexedConflictGroup {
                        group: ListingConflictGroup {
                            root_listing_hash: resolution.root_listing_hash.clone(),
                            heads,
                            revision_count: resolution.revision_count,
                        },
                        documents,
                    });
                }
            }
        }

        let mut document_frequency = BTreeMap::<String, usize>::new();
        let mut total_title_length = 0_usize;
        let mut total_body_length = 0_usize;
        let mut document_count = 0_usize;

        for document in active
            .iter()
            .map(|item| &item.document)
            .chain(inactive.iter().map(|item| &item.document))
            .chain(
                conflicts
                    .iter()
                    .flat_map(|group| group.documents.iter()),
            )
        {
            document_count += 1;
            total_title_length += document.title_length;
            total_body_length += document.body_length;

            let mut unique_terms = BTreeSet::new();
            unique_terms.extend(document.title_terms.keys().cloned());
            unique_terms.extend(document.body_terms.keys().cloned());
            for term in unique_terms {
                *document_frequency.entry(term).or_default() += 1;
            }
        }

        let average_title_length = if document_count == 0 {
            1.0
        } else {
            total_title_length as f64 / document_count as f64
        };
        let average_body_length = if document_count == 0 {
            1.0
        } else {
            total_body_length as f64 / document_count as f64
        };

        Ok(Self {
            active,
            inactive,
            conflicts,
            document_frequency,
            average_title_length,
            average_body_length,
            document_count,
            coverage: ListingBrowseCoverage {
                observed_link_count: snapshot.observed_link_count,
                unique_listing_count: snapshot.unique_listing_count,
                single_observed_head_count: snapshot.single_observed_head_count,
                concurrent_head_listing_count: snapshot.concurrent_head_listing_count,
            },
        })
    }

    /// Executes a local query over pre-normalized documents. No validation,
    /// network call, remote embedding request, or mutation occurs here.
    pub fn query(&self, query: &ListingBrowseQuery) -> ListingBrowseResult {
        let terms = query_terms(&query.text);

        let mut active = self
            .active
            .iter()
            .filter(|item| matches_document(&item.document, query.category.as_ref(), &terms))
            .collect::<Vec<_>>();
        let mut inactive = self
            .inactive
            .iter()
            .filter(|item| matches_document(&item.document, query.category.as_ref(), &terms))
            .collect::<Vec<_>>();
        let mut conflicts = self
            .conflicts
            .iter()
            .filter(|group| {
                group
                    .documents
                    .iter()
                    .any(|doc| matches_document(doc, query.category.as_ref(), &terms))
            })
            // If one branch matches, return every observed branch. Never filter
            // branch evidence in a way that could imply a preferred head.
            .map(|group| group.group.clone())
            .collect::<Vec<_>>();

        let ranking = RankingContext {
            terms: &terms,
            document_frequency: &self.document_frequency,
            average_title_length: self.average_title_length,
            average_body_length: self.average_body_length,
            document_count: self.document_count,
        };
        sort_indexed_items(&mut active, query.sort, &ranking);
        sort_indexed_items(&mut inactive, query.sort, &ranking);
        conflicts.sort_by_key(|group| group.root_listing_hash.to_holochain_b64());

        ListingBrowseResult {
            active: active.into_iter().map(|item| item.item.clone()).collect(),
            inactive: inactive.into_iter().map(|item| item.item.clone()).collect(),
            conflicts,
            coverage: self.coverage,
        }
    }
}

/// One-shot convenience wrapper. Interactive UIs should prefer
/// `ListingBrowseIndex::from_snapshot` once and reuse `query`.
pub fn browse_listing_snapshot(
    snapshot: &ListingCatalogSnapshotV1,
    query: &ListingBrowseQuery,
) -> Result<ListingBrowseResult, ClientError> {
    Ok(ListingBrowseIndex::from_snapshot(snapshot)?.query(query))
}

fn tokenize(text: &str) -> Vec<String> {
    text.to_lowercase()
        .split(|character: char| !character.is_alphanumeric())
        .filter(|token| !token.is_empty())
        .map(str::to_owned)
        .collect()
}

fn token_frequencies(text: &str) -> BTreeMap<String, u32> {
    let mut frequencies = BTreeMap::new();
    for token in tokenize(text) {
        *frequencies.entry(token).or_default() += 1;
    }
    frequencies
}

fn term_length(terms: &BTreeMap<String, u32>) -> usize {
    terms.values().map(|frequency| *frequency as usize).sum()
}

fn search_document(listing: &marketplace_domain::Listing) -> IndexedSearchDocument {
    let title_terms = token_frequencies(&listing.title);
    let body_text = format!("{} {}", listing.description, listing.category.label());
    let body_terms = token_frequencies(&body_text);
    let title_length = term_length(&title_terms);
    let body_length = term_length(&body_terms);
    IndexedSearchDocument {
        normalized_title: listing.title.to_lowercase(),
        title_terms,
        body_terms,
        title_length,
        body_length,
        category: listing.category.clone(),
    }
}

fn query_terms(query: &str) -> Vec<String> {
    let mut seen = BTreeSet::new();
    tokenize(query)
        .into_iter()
        .filter(|term| seen.insert(term.clone()))
        .collect()
}

fn matches_document(
    document: &IndexedSearchDocument,
    category: Option<&ListingCategory>,
    terms: &[String],
) -> bool {
    if let Some(category) = category {
        if &document.category != category {
            return false;
        }
    }

    terms.iter().all(|term| {
        document.title_terms.contains_key(term) || document.body_terms.contains_key(term)
    })
}

fn bm25_field_score(
    term_frequency: u32,
    document_length: usize,
    average_document_length: f64,
    document_count: usize,
    document_frequency: usize,
) -> f64 {
    if term_frequency == 0 || document_count == 0 {
        return 0.0;
    }

    let n = document_count as f64;
    let df = document_frequency.min(document_count) as f64;
    let inverse_document_frequency = (1.0 + (n - df + 0.5) / (df + 0.5)).ln();
    let k1 = 1.2;
    let b = 0.75;
    let tf = term_frequency as f64;
    let length = document_length as f64;
    let average = average_document_length.max(1.0);
    let normalization = tf + k1 * (1.0 - b + b * length / average);

    inverse_document_frequency * (tf * (k1 + 1.0)) / normalization
}

struct RankingContext<'a> {
    terms: &'a [String],
    document_frequency: &'a BTreeMap<String, usize>,
    average_title_length: f64,
    average_body_length: f64,
    document_count: usize,
}

fn bm25_score(document: &IndexedSearchDocument, context: &RankingContext<'_>) -> f64 {
    context.terms.iter().fold(0.0, |score, term| {
        let document_frequency = context
            .document_frequency
            .get(term)
            .copied()
            .unwrap_or_default();
        let title_score = bm25_field_score(
            document.title_terms.get(term).copied().unwrap_or_default(),
            document.title_length,
            context.average_title_length,
            context.document_count,
            document_frequency,
        );
        let body_score = bm25_field_score(
            document.body_terms.get(term).copied().unwrap_or_default(),
            document.body_length,
            context.average_body_length,
            context.document_count,
            document_frequency,
        );
        score + 2.0 * title_score + body_score
    })
}

fn sort_indexed_items(
    items: &mut [&IndexedListingItem],
    sort: ListingBrowseSort,
    ranking: &RankingContext<'_>,
) {
    items.sort_by(|left, right| {
        let primary = match sort {
            ListingBrowseSort::Relevance => {
                bm25_score(&right.document, ranking)
                    .total_cmp(&bm25_score(&left.document, ranking))
                    .then_with(|| {
                        right
                            .item
                            .listing
                            .listing
                            .updated_at
                            .cmp(&left.item.listing.listing.updated_at)
                    })
            }
            ListingBrowseSort::RecentlyUpdated => right
                .item
                .listing
                .listing
                .updated_at
                .cmp(&left.item.listing.listing.updated_at),
            ListingBrowseSort::TitleAscending => left
                .document
                .normalized_title
                .cmp(&right.document.normalized_title),
        };

        primary
            .then_with(|| {
                left.item.root_listing_hash
                    .to_holochain_b64()
                    .cmp(&right.item.root_listing_hash.to_holochain_b64())
            })
            .then_with(|| {
                left.item.listing.listing_hash
                    .to_holochain_b64()
                    .cmp(&right.item.listing.listing_hash.to_holochain_b64())
            })
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use marketplace_domain::{
        AgentPubKey, EmpiricalLevel, EpistemicClassification, Listing,
        ListingObservationScope, ListingResolution, ListingResolutionReason,
        MaterialityLevel, NormativeLevel, TimestampMicros,
    };

    fn hash(byte: u8) -> ActionHash {
        ActionHash::new(vec![byte; 39])
    }

    fn seller() -> AgentPubKey {
        AgentPubKey::new(vec![9; 39])
    }

    fn output(
        hash_byte: u8,
        title: &str,
        description: &str,
        category: ListingCategory,
        status: ListingStatus,
        price_cents: u64,
        updated_micros: i64,
    ) -> ListingOutput {
        ListingOutput {
            listing_hash: hash(hash_byte),
            seller_agent_id: seller(),
            listing: Listing {
                title: title.into(),
                description: description.into(),
                price_cents,
                category,
                photos_ipfs_cids: Vec::new(),
                quantity_available: 4,
                status,
                epistemic: EpistemicClassification {
                    empirical: EmpiricalLevel::E1Testimonial,
                    normative: NormativeLevel::N0Personal,
                    materiality: MaterialityLevel::M1Temporal,
                },
                created_at: TimestampMicros(1),
                updated_at: TimestampMicros(updated_micros),
            },
        }
    }

    fn single(root: u8, head: ListingOutput) -> ListingResolution {
        ListingResolution {
            root_listing_hash: hash(root),
            policy_version: 1,
            observation_scope: ListingObservationScope::LocalDhtUpdateGraph,
            state: ListingResolutionState::SingleObservedHead,
            reason: ListingResolutionReason::SingleObservedHead,
            sole_observed_head: Some(head.clone()),
            heads: vec![head],
            revision_count: 1,
        }
    }

    fn conflict(root: u8, heads: Vec<ListingOutput>) -> ListingResolution {
        ListingResolution {
            root_listing_hash: hash(root),
            policy_version: 1,
            observation_scope: ListingObservationScope::LocalDhtUpdateGraph,
            state: ListingResolutionState::ConcurrentHeads,
            reason: ListingResolutionReason::ConcurrentObservedHeads,
            sole_observed_head: None,
            heads,
            revision_count: 3,
        }
    }

    fn snapshot(listings: Vec<ListingResolution>) -> ListingCatalogSnapshotV1 {
        let single_count = listings
            .iter()
            .filter(|item| item.state == ListingResolutionState::SingleObservedHead)
            .count() as u32;
        let conflict_count = listings.len() as u32 - single_count;
        let unique_count = listings.len() as u32;
        ListingCatalogSnapshotV1 {
            policy_version: 1,
            coverage: marketplace_domain::ListingCatalogCoverage::LocalObservedLinksOnly,
            observed_link_count: unique_count,
            unique_listing_count: unique_count,
            single_observed_head_count: single_count,
            concurrent_head_listing_count: conflict_count,
            listings,
        }
    }

    fn sample_snapshot() -> ListingCatalogSnapshotV1 {
        snapshot(vec![
            single(
                1,
                output(
                    11, "Restored Oak Desk", "Solid timber writing desk",
                    ListingCategory::HomeGarden, ListingStatus::Active, 38_500, 30,
                ),
            ),
            single(
                2,
                output(
                    12, "Steel Monitor Stand", "Powder coated stand",
                    ListingCategory::Electronics, ListingStatus::Active, 12_000, 20,
                ),
            ),
            single(
                3,
                output(
                    13, "Old Oak Desk", "Previous listing state",
                    ListingCategory::HomeGarden, ListingStatus::Sold, 34_000, 10,
                ),
            ),
            conflict(
                4,
                vec![
                    output(
                        14, "Oak Desk Revision A", "Solid oak desk",
                        ListingCategory::HomeGarden, ListingStatus::Active, 35_000, 40,
                    ),
                    output(
                        15, "Oak Desk Revision B", "Revised solid oak desk",
                        ListingCategory::HomeGarden, ListingStatus::Active, 36_000, 41,
                    ),
                ],
            ),
        ])
    }

    #[test]
    fn multi_term_search_is_case_insensitive_and_requires_all_terms() {
        let result = browse_listing_snapshot(
            &sample_snapshot(),
            &ListingBrowseQuery {
                text: "OAK SOLID".into(),
                ..ListingBrowseQuery::default()
            },
        )
        .unwrap();

        assert_eq!(result.active.len(), 1);
        assert_eq!(result.active[0].listing.listing.title, "Restored Oak Desk");
        assert_eq!(result.conflicts.len(), 1);
        assert_eq!(result.conflicts[0].heads.len(), 2);
    }

    #[test]
    fn category_filter_is_applied_to_single_heads_and_conflict_groups() {
        let result = browse_listing_snapshot(
            &sample_snapshot(),
            &ListingBrowseQuery {
                category: Some(ListingCategory::Electronics),
                ..ListingBrowseQuery::default()
            },
        )
        .unwrap();

        assert_eq!(result.active.len(), 1);
        assert_eq!(result.active[0].listing.listing.title, "Steel Monitor Stand");
        assert!(result.inactive.is_empty());
        assert!(result.conflicts.is_empty());
    }

    #[test]
    fn inactive_listing_never_enters_active_lane() {
        let result =
            browse_listing_snapshot(&sample_snapshot(), &ListingBrowseQuery::default()).unwrap();

        assert_eq!(result.active.len(), 2);
        assert_eq!(result.inactive.len(), 1);
        assert!(result
            .inactive
            .iter()
            .all(|item| !matches!(&item.listing.listing.status, ListingStatus::Active)));
    }

    #[test]
    fn concurrent_heads_never_enter_active_or_inactive_lanes() {
        let result =
            browse_listing_snapshot(&sample_snapshot(), &ListingBrowseQuery::default()).unwrap();

        assert_eq!(result.conflicts.len(), 1);
        assert_eq!(result.conflicts[0].heads.len(), 2);
        assert_eq!(result.conflicts[0].revision_count, 3);
        assert!(result.active.iter().all(|item| item.root_listing_hash != hash(4)));
        assert!(result.inactive.iter().all(|item| item.root_listing_hash != hash(4)));
    }

    #[test]
    fn conflict_keeps_all_heads_when_only_one_matches_query() {
        let result = browse_listing_snapshot(
            &sample_snapshot(),
            &ListingBrowseQuery {
                text: "revision a".into(),
                ..ListingBrowseQuery::default()
            },
        )
        .unwrap();

        assert!(result.active.is_empty());
        assert_eq!(result.conflicts.len(), 1);
        assert_eq!(result.conflicts[0].heads.len(), 2);
    }

    #[test]
    fn recent_and_title_sorts_are_deterministic() {
        let snapshot = snapshot(vec![
            single(
                1,
                output(
                    11, "Zulu Desk", "Writing desk",
                    ListingCategory::HomeGarden, ListingStatus::Active, 20_000, 10,
                ),
            ),
            single(
                2,
                output(
                    12, "Alpha Desk", "Writing desk",
                    ListingCategory::HomeGarden, ListingStatus::Active, 30_000, 30,
                ),
            ),
        ]);

        let recent = browse_listing_snapshot(&snapshot, &ListingBrowseQuery::default()).unwrap();
        assert_eq!(recent.active[0].listing.listing.title, "Alpha Desk");

        let alpha = browse_listing_snapshot(
            &snapshot,
            &ListingBrowseQuery {
                sort: ListingBrowseSort::TitleAscending,
                ..ListingBrowseQuery::default()
            },
        )
        .unwrap();
        assert_eq!(alpha.active[0].listing.listing.title, "Alpha Desk");
        assert_eq!(alpha.active[1].listing.listing.title, "Zulu Desk");
    }

    #[test]
    fn seller_reported_quantity_is_preserved_but_not_reinterpreted() {
        let result =
            browse_listing_snapshot(&sample_snapshot(), &ListingBrowseQuery::default()).unwrap();

        assert_eq!(result.active[0].listing.listing.quantity_available, 4);
        // This module only returns the source field. It makes no reservation or
        // live-stock claim; callers must use the UI label "seller-reported".
    }

    #[test]
    fn invalid_catalogue_snapshot_fails_closed() {
        let mut invalid = sample_snapshot();
        invalid.unique_listing_count += 1;

        assert!(browse_listing_snapshot(&invalid, &ListingBrowseQuery::default()).is_err());
    }

    #[test]
    fn empty_match_set_preserves_local_coverage_but_no_results() {
        let result = browse_listing_snapshot(
            &sample_snapshot(),
            &ListingBrowseQuery {
                text: "no such listing".into(),
                ..ListingBrowseQuery::default()
            },
        )
        .unwrap();

        assert!(result.is_empty());
        assert_eq!(result.coverage.unique_listing_count, 4);
        assert_eq!(result.coverage.concurrent_head_listing_count, 1);
    }

    #[test]
    fn bm25_relevance_prefers_title_matches_over_body_only_matches() {
        let fixture = snapshot(vec![
            single(
                1,
                output(
                    11,
                    "Oak Desk",
                    "Solid timber furniture",
                    ListingCategory::HomeGarden,
                    ListingStatus::Active,
                    38_500,
                    10,
                ),
            ),
            single(
                2,
                output(
                    12,
                    "Writing Table",
                    "Oak desk for a compact office",
                    ListingCategory::HomeGarden,
                    ListingStatus::Active,
                    35_000,
                    99,
                ),
            ),
        ]);
        let index = ListingBrowseIndex::from_snapshot(&fixture).unwrap();
        let result = index.query(&ListingBrowseQuery {
            text: "oak desk".into(),
            sort: ListingBrowseSort::Relevance,
            ..ListingBrowseQuery::default()
        });

        assert_eq!(result.active.len(), 2);
        assert_eq!(result.active[0].listing.listing.title, "Oak Desk");
    }

    #[test]
    fn tokenizer_normalizes_punctuation_and_deduplicates_terms() {
        assert_eq!(
            query_terms("  OAK, desk! oak  "),
            vec!["oak".to_string(), "desk".to_string()]
        );
    }

    #[test]
    fn bm25_empty_query_falls_back_to_local_recency() {
        let fixture = snapshot(vec![
            single(
                1,
                output(
                    11,
                    "Older Desk",
                    "Writing surface",
                    ListingCategory::HomeGarden,
                    ListingStatus::Active,
                    10_000,
                    10,
                ),
            ),
            single(
                2,
                output(
                    12,
                    "Newer Desk",
                    "Writing surface",
                    ListingCategory::HomeGarden,
                    ListingStatus::Active,
                    12_000,
                    20,
                ),
            ),
        ]);
        let index = ListingBrowseIndex::from_snapshot(&fixture).unwrap();
        let result = index.query(&ListingBrowseQuery::default());

        assert_eq!(result.active[0].listing.listing.title, "Newer Desk");
    }

    #[test]
    fn prebuilt_index_can_be_reused_across_different_queries() {
        let index = ListingBrowseIndex::from_snapshot(&sample_snapshot()).unwrap();
        let oak = index.query(&ListingBrowseQuery {
            text: "oak".into(),
            ..ListingBrowseQuery::default()
        });
        let electronics = index.query(&ListingBrowseQuery {
            category: Some(ListingCategory::Electronics),
            ..ListingBrowseQuery::default()
        });

        assert_eq!(oak.active.len(), 1);
        assert_eq!(electronics.active.len(), 1);
        assert_eq!(oak.coverage, electronics.coverage);
    }

    #[test]
    fn index_is_detached_from_later_snapshot_mutation() {
        let mut snapshot = sample_snapshot();
        let index = ListingBrowseIndex::from_snapshot(&snapshot).unwrap();

        if let Some(head) = snapshot.listings[0].sole_observed_head.as_mut() {
            head.listing.title = "Mutated after index construction".into();
        }

        let result = index.query(&ListingBrowseQuery::default());
        assert_eq!(result.active[0].listing.listing.title, "Restored Oak Desk");
    }
}
