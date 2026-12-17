//! Pure local discovery over an already validated listing-revision snapshot.
//!
//! This module does not call the Search zome, infer global freshness, or turn
//! seller-reported quantity into reserved inventory. Callers must validate the
//! snapshot before presenting it as a local observation.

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

/// Search, filter and order a validated local revision snapshot.
///
/// A single observed head means one update-tree leaf was visible to this
/// conductor. It is not a global-currentness guarantee. Concurrent heads are
/// always a separate conflict group and never enter the active/inactive lanes.
pub fn browse_listing_snapshot(
    snapshot: &ListingCatalogSnapshotV1,
    query: &ListingBrowseQuery,
) -> Result<ListingBrowseResult, ClientError> {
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

                if !matches_query(&listing.listing, query) {
                    continue;
                }

                let item = ListingBrowseItem {
                    root_listing_hash: resolution.root_listing_hash.clone(),
                    listing: listing.clone(),
                };

                if matches!(&listing.listing.status, ListingStatus::Active) {
                    active.push(item);
                } else {
                    inactive.push(item);
                }
            }
            ListingResolutionState::ConcurrentHeads => {
                // Keep the complete fork visible if any branch matches. Do not
                // filter individual heads: hiding one could imply a winner.
                let has_matching_head = resolution
                    .heads
                    .iter()
                    .any(|head| matches_query(&head.listing, query));
                if has_matching_head {
                    conflicts.push(ListingConflictGroup {
                        root_listing_hash: resolution.root_listing_hash.clone(),
                        heads: resolution.heads.clone(),
                        revision_count: resolution.revision_count,
                    });
                }
            }
        }
    }

    sort_items(&mut active, query.sort);
    sort_items(&mut inactive, query.sort);
    conflicts.sort_by_key(|group| group.root_listing_hash.to_holochain_b64());

    Ok(ListingBrowseResult {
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

fn matches_query(
    listing: &marketplace_domain::Listing,
    query: &ListingBrowseQuery,
) -> bool {
    if let Some(category) = &query.category {
        if &listing.category != category {
            return false;
        }
    }

    let terms = query
        .text
        .split_whitespace()
        .map(str::to_lowercase)
        .collect::<Vec<_>>();
    if terms.is_empty() {
        return true;
    }

    let searchable = format!(
        "{} {} {}",
        listing.title,
        listing.description,
        listing.category.label()
    )
    .to_lowercase();

    terms.iter().all(|term| searchable.contains(term))
}

fn sort_items(items: &mut [ListingBrowseItem], sort: ListingBrowseSort) {
    items.sort_by(|left, right| {
        let primary = match sort {
            ListingBrowseSort::RecentlyUpdated => right
                .listing
                .listing
                .updated_at
                .cmp(&left.listing.listing.updated_at),
            ListingBrowseSort::TitleAscending => left
                .listing
                .listing
                .title
                .to_lowercase()
                .cmp(&right.listing.listing.title.to_lowercase()),
        };

        primary
            .then_with(|| {
                left.root_listing_hash
                    .to_holochain_b64()
                    .cmp(&right.root_listing_hash.to_holochain_b64())
            })
            .then_with(|| {
                left.listing
                    .listing_hash
                    .to_holochain_b64()
                    .cmp(&right.listing.listing_hash.to_holochain_b64())
            })
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use marketplace_domain::{
        AgentPubKey, EmpiricalLevel, EpistemicClassification, Listing, ListingObservationScope,
        ListingResolution, ListingResolutionReason, MaterialityLevel, NormativeLevel, TimestampMicros,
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
}
