//! Local query/filter benchmark over a prebuilt revision-aware snapshot.
//!
//! Reports index construction separately from repeated query-only latency.
//! Snapshot construction is outside both timed regions. No network or model
//! inference is involved.

use marketplace_client::{ListingBrowseIndex, ListingBrowseQuery, ListingBrowseSort};
use marketplace_domain::{
    ActionHash, AgentPubKey, EmpiricalLevel, EpistemicClassification, Listing,
    ListingCatalogCoverage, ListingCatalogSnapshotV1, ListingCategory, ListingObservationScope,
    ListingOutput, ListingResolution, ListingResolutionReason, ListingResolutionState,
    ListingStatus, MaterialityLevel, NormativeLevel, TimestampMicros,
};
use std::{
    hint::black_box,
    time::{Duration, Instant},
};

fn hash(tag: u8, index: usize) -> ActionHash {
    let mut bytes = [tag; 39];
    bytes[31..39].copy_from_slice(&(index as u64).to_be_bytes());
    ActionHash::new(bytes.to_vec())
}

fn output(tag: u8, index: usize, suffix: &str) -> ListingOutput {
    ListingOutput {
        listing_hash: hash(tag, index),
        seller_agent_id: AgentPubKey::new(vec![0x42; 39]),
        listing: Listing {
            title: format!("Synthetic desk listing {index} {suffix}"),
            description: "Synthetic local browse fixture for a writing desk".into(),
            price_cents: 10_000 + index as u64,
            category: if index.is_multiple_of(3) {
                ListingCategory::HomeGarden
            } else {
                ListingCategory::Electronics
            },
            photos_ipfs_cids: Vec::new(),
            quantity_available: 1 + u32::try_from(index % 4).unwrap_or(0),
            status: if index.is_multiple_of(17) {
                ListingStatus::Sold
            } else {
                ListingStatus::Active
            },
            epistemic: EpistemicClassification {
                empirical: EmpiricalLevel::E1Testimonial,
                normative: NormativeLevel::N0Personal,
                materiality: MaterialityLevel::M2Persistent,
            },
            created_at: TimestampMicros(1_000),
            updated_at: TimestampMicros(index as i64),
        },
    }
}

fn resolution(index: usize) -> ListingResolution {
    let root = hash(0x10, index);
    if index.is_multiple_of(10) {
        let heads = vec![output(0x20, index, "branch-a"), output(0x21, index, "branch-b")];
        ListingResolution {
            root_listing_hash: root,
            policy_version: 1,
            observation_scope: ListingObservationScope::LocalDhtUpdateGraph,
            state: ListingResolutionState::ConcurrentHeads,
            reason: ListingResolutionReason::ConcurrentObservedHeads,
            sole_observed_head: None,
            revision_count: 3,
            heads,
        }
    } else {
        let listing = output(0x10, index, "single-head");
        ListingResolution {
            root_listing_hash: root,
            policy_version: 1,
            observation_scope: ListingObservationScope::LocalDhtUpdateGraph,
            state: ListingResolutionState::SingleObservedHead,
            reason: ListingResolutionReason::SingleObservedHead,
            sole_observed_head: Some(listing.clone()),
            heads: vec![listing],
            revision_count: 1,
        }
    }
}

fn corpus(size: usize) -> ListingCatalogSnapshotV1 {
    let listings = (0..size).map(resolution).collect::<Vec<_>>();
    let conflicts = u32::try_from(
        listings
            .iter()
            .filter(|row| row.state == ListingResolutionState::ConcurrentHeads)
            .count(),
    )
    .unwrap_or(u32::MAX);
    let count = u32::try_from(size).unwrap_or(u32::MAX);
    ListingCatalogSnapshotV1 {
        policy_version: 1,
        coverage: ListingCatalogCoverage::LocalObservedLinksOnly,
        observed_link_count: count,
        unique_listing_count: count,
        single_observed_head_count: count.saturating_sub(conflicts),
        concurrent_head_listing_count: conflicts,
        listings,
    }
}

fn percentile(samples: &[Duration], percent: usize) -> Duration {
    let index = samples.len().saturating_sub(1) * percent / 100;
    samples[index]
}

fn main() {
    for (size, iterations) in [(25, 100), (100, 100), (1_000, 30), (10_000, 10)] {
        let frozen = corpus(size);
        let query = ListingBrowseQuery {
            text: "synthetic desk writing".into(),
            category: Some(ListingCategory::HomeGarden),
            sort: ListingBrowseSort::RecentlyUpdated,
        };
        let build_start = Instant::now();
        let index = ListingBrowseIndex::from_snapshot(black_box(&frozen))
            .expect("synthetic revision snapshot must validate");
        let index_build = build_start.elapsed();

        let mut samples = Vec::with_capacity(iterations);
        let mut active_count = 0;
        let mut conflict_count = 0;
        for _ in 0..iterations {
            let start = Instant::now();
            let result = index.query(black_box(&query));
            samples.push(start.elapsed());
            active_count = result.active.len();
            conflict_count = result.conflicts.len();
            black_box((active_count, conflict_count));
        }
        samples.sort_unstable();
        println!(
            "roots={size} iterations={iterations} active={active_count} conflicts={conflict_count} index_build_ms={:.3} query_p50_ms={:.3} query_p95_ms={:.3}",
            index_build.as_secs_f64() * 1_000.0,
            percentile(&samples, 50).as_secs_f64() * 1_000.0,
            percentile(&samples, 95).as_secs_f64() * 1_000.0,
        );
    }
}
