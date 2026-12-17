//! Pure local discovery over an already validated listing-revision snapshot.
//!
//! Build a `ListingBrowseIndex` once when the snapshot changes, then reuse it
//! for keystroke-level local queries. This module does not call the Search zome,
//! infer global freshness, or turn seller-reported quantity into reserved stock.

use crate::{validate_listing_catalog_snapshot_v1, ClientError};
use marketplace_domain::{
    ActionHash, ListingCatalogSnapshotV1, ListingCategory, ListingOutput,
    ListingResolutionState, ListingStatus,
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ListingBrowseSort {
    /// Newest timestamp on the locally observed listing action first.
    #[default]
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
            sort: ListingBrowseSort::RecentlyUpdated,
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
    normalized_text: String,
    normalized_title: String,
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

        Ok(Self {
            active,
            inactive,
            conflicts,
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

        sort_indexed_items(&mut active, query.sort);
        sort_indexed_items(&mut inactive, query.sort);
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

fn search_document(listing: &marketplace_domain::Listing) -> IndexedSearchDocument {
    IndexedSearchDocument {
        normalized_text: format!(
            "{} {} {}",
            listing.title,
            listing.description,
            listing.category.label()
        )
        .to_lowercase(),
        normalized_title: listing.title.to_lowercase(),
        category: listing.category.clone(),
    }
}

fn query_terms(query: &str) -> Vec<String> {
    query
        .to_lowercase()
        .split_whitespace()
        .map(str::to_owned)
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

    terms
        .iter()
        .all(|term| document.normalized_text.contains(term))
}

fn sort_indexed_items(items: &mut [&IndexedListingItem], sort: ListingBrowseSort) {
    items.sort_by(|left, right| {
        let primary = match sort {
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
