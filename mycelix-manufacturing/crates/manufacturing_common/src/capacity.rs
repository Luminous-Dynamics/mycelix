// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Deterministic, evidence-agnostic temporal capacity arithmetic.
//!
//! This module answers one narrow question: given a resource's declared
//! concurrent capacity over a fully-covered time horizon, do the supplied
//! reservations exceed that capacity at any instant?
//!
//! It does not authenticate capacity claims, establish that a resource is
//! qualified, or prove that a reservation is authoritative. Those checks
//! belong at the evidence/coordination boundary before this calculation.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// A resource whose concurrent capacity may vary across a planning horizon.
///
/// Capacity is measured in a single, explicit unit for the whole pool, e.g.
/// "parallel_machine_slots" or "test_bays". It is not a throughput rate.
/// Production rates (pieces/hour, tonnes/day, km/year) require a separate
/// quantity-and-duration model and must not be compared directly to slots.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CapacityPool {
    pub resource_id: String,
    pub unit: String,
    pub window_start_micros: i64,
    pub window_end_micros: i64,
    /// Sorted, contiguous segments covering the complete assessment window.
    pub segments: Vec<CapacitySegment>,
}

/// Capacity available over a half-open interval [start, end).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CapacitySegment {
    pub start_micros: i64,
    pub end_micros: i64,
    pub capacity_units: u64,
}

/// A reservation consumes a number of concurrent resource units over
/// [start, end). A reservation ending exactly when another begins does not
/// overlap the second reservation.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CapacityReservation {
    pub reservation_id: String,
    pub resource_id: String,
    pub unit: String,
    pub start_micros: i64,
    pub end_micros: i64,
    pub units: u64,
}

/// An interval during which committed reservations exceed declared capacity.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CapacityConflict {
    pub start_micros: i64,
    pub end_micros: i64,
    pub reserved_units: u64,
    pub capacity_units: u64,
    pub overage_units: u64,
}

/// Deterministic result for one resource and one fully-covered horizon.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CapacityAssessment {
    pub feasible: bool,
    pub peak_reserved_units: u64,
    /// Lowest declared capacity among intervals that attain the peak load.
    /// For an empty reservation set, this is the lowest pool segment capacity.
    pub peak_capacity_units: u64,
    pub peak_overage_units: u64,
    pub conflicts: Vec<CapacityConflict>,
}

/// Input or arithmetic errors. Missing evidence is not represented here:
/// callers must not construct a CapacityPool until its source and authority
/// have been checked by the relevant qualification layer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CapacityError {
    MissingResourceId,
    MissingUnit,
    InvalidPoolWindow,
    MissingCapacitySegments,
    InvalidSegmentWindow {
        index: usize,
    },
    NonContiguousSegments {
        index: usize,
    },
    MissingReservationId,
    DuplicateReservationId(String),
    InvalidReservationWindow(String),
    ZeroReservationUnits(String),
    UnitMismatch {
        reservation_id: String,
        expected: String,
        actual: String,
    },
    ArithmeticOverflow,
}

impl CapacityPool {
    /// Validate structural invariants without assessing reservations.
    pub fn validate(&self) -> Result<(), CapacityError> {
        if self.resource_id.trim().is_empty() {
            return Err(CapacityError::MissingResourceId);
        }
        if self.unit.trim().is_empty() {
            return Err(CapacityError::MissingUnit);
        }
        if self.window_start_micros >= self.window_end_micros {
            return Err(CapacityError::InvalidPoolWindow);
        }
        if self.segments.is_empty() {
            return Err(CapacityError::MissingCapacitySegments);
        }

        let mut expected_start = self.window_start_micros;
        for (index, segment) in self.segments.iter().enumerate() {
            if segment.start_micros >= segment.end_micros {
                return Err(CapacityError::InvalidSegmentWindow { index });
            }
            if segment.start_micros != expected_start {
                return Err(CapacityError::NonContiguousSegments { index });
            }
            expected_start = segment.end_micros;
        }

        if expected_start != self.window_end_micros {
            return Err(CapacityError::NonContiguousSegments {
                index: self.segments.len(),
            });
        }
        Ok(())
    }
}

/// Evaluate all reservations for the pool's resource.
///
/// Reservations for other resources are ignored. Reservations for this
/// resource are validated even if they lie outside the assessment horizon.
/// Intersecting reservations are clipped to the horizon. All time intervals
/// use half-open semantics: [start, end).
pub fn assess_capacity(
    pool: &CapacityPool,
    reservations: &[CapacityReservation],
) -> Result<CapacityAssessment, CapacityError> {
    pool.validate()?;

    // At each timestamp, aggregate the units ending and starting there.
    // Ends are applied before starts, implementing half-open interval rules.
    let mut events: BTreeMap<i64, (u64, u64)> = BTreeMap::new();
    let mut seen_ids = BTreeSet::new();

    for reservation in reservations {
        if reservation.resource_id != pool.resource_id {
            continue;
        }
        if reservation.reservation_id.trim().is_empty() {
            return Err(CapacityError::MissingReservationId);
        }
        if !seen_ids.insert(reservation.reservation_id.clone()) {
            return Err(CapacityError::DuplicateReservationId(
                reservation.reservation_id.clone(),
            ));
        }
        if reservation.start_micros >= reservation.end_micros {
            return Err(CapacityError::InvalidReservationWindow(
                reservation.reservation_id.clone(),
            ));
        }
        if reservation.units == 0 {
            return Err(CapacityError::ZeroReservationUnits(
                reservation.reservation_id.clone(),
            ));
        }
        if reservation.unit != pool.unit {
            return Err(CapacityError::UnitMismatch {
                reservation_id: reservation.reservation_id.clone(),
                expected: pool.unit.clone(),
                actual: reservation.unit.clone(),
            });
        }

        let start = reservation.start_micros.max(pool.window_start_micros);
        let end = reservation.end_micros.min(pool.window_end_micros);
        if start >= end {
            continue;
        }

        let start_event = events.entry(start).or_insert((0, 0));
        start_event.1 = start_event
            .1
            .checked_add(reservation.units)
            .ok_or(CapacityError::ArithmeticOverflow)?;

        let end_event = events.entry(end).or_insert((0, 0));
        end_event.0 = end_event
            .0
            .checked_add(reservation.units)
            .ok_or(CapacityError::ArithmeticOverflow)?;
    }

    // Include every capacity boundary. This means each interval between
    // adjacent points has one unambiguous capacity value and reservation load.
    let mut points = BTreeSet::new();
    points.insert(pool.window_start_micros);
    points.insert(pool.window_end_micros);
    for segment in &pool.segments {
        points.insert(segment.start_micros);
        points.insert(segment.end_micros);
    }
    for timestamp in events.keys() {
        points.insert(*timestamp);
    }
    let points: Vec<i64> = points.into_iter().collect();

    let mut active_units = 0_u64;
    let mut peak_reserved_units = 0_u64;
    // With no reservations, report the minimum capacity across the full horizon.
    // Once a positive peak is observed, the loop tracks the minimum capacity
    // among intervals attaining that peak.
    let mut peak_capacity_units = pool
        .segments
        .iter()
        .map(|segment| segment.capacity_units)
        .min()
        .unwrap_or(0);
    let mut peak_overage_units = 0_u64;
    let mut conflicts: Vec<CapacityConflict> = Vec::new();
    let mut segment_index = 0_usize;

    for pair in points.windows(2) {
        let start = pair[0];
        let end = pair[1];
        if start >= end {
            continue;
        }

        if let Some((ending, starting)) = events.get(&start) {
            active_units = active_units
                .checked_sub(*ending)
                .ok_or(CapacityError::ArithmeticOverflow)?;
            active_units = active_units
                .checked_add(*starting)
                .ok_or(CapacityError::ArithmeticOverflow)?;
        }

        while segment_index < pool.segments.len()
            && pool.segments[segment_index].end_micros <= start
        {
            segment_index += 1;
        }
        let segment = pool
            .segments
            .get(segment_index)
            .ok_or(CapacityError::InvalidPoolWindow)?;

        if segment.start_micros > start || segment.end_micros < end {
            return Err(CapacityError::InvalidPoolWindow);
        }

        if active_units > peak_reserved_units {
            peak_reserved_units = active_units;
            peak_capacity_units = segment.capacity_units;
        } else if active_units == peak_reserved_units
            && segment.capacity_units < peak_capacity_units
        {
            peak_capacity_units = segment.capacity_units;
        }

        if active_units > segment.capacity_units {
            let overage = active_units - segment.capacity_units;
            peak_overage_units = peak_overage_units.max(overage);
            if let Some(previous) = conflicts.last_mut()
                && previous.end_micros == start
                && previous.reserved_units == active_units
                && previous.capacity_units == segment.capacity_units
                && previous.overage_units == overage
            {
                previous.end_micros = end;
                continue;
            }
            conflicts.push(CapacityConflict {
                start_micros: start,
                end_micros: end,
                reserved_units: active_units,
                capacity_units: segment.capacity_units,
                overage_units: overage,
            });
        }
    }

    Ok(CapacityAssessment {
        feasible: conflicts.is_empty(),
        peak_reserved_units,
        peak_capacity_units,
        peak_overage_units,
        conflicts,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pool(segments: Vec<CapacitySegment>) -> CapacityPool {
        CapacityPool {
            resource_id: "transformer-test-bay".into(),
            unit: "parallel_test_slots".into(),
            window_start_micros: 0,
            window_end_micros: 20,
            segments,
        }
    }

    fn segment(start: i64, end: i64, capacity: u64) -> CapacitySegment {
        CapacitySegment {
            start_micros: start,
            end_micros: end,
            capacity_units: capacity,
        }
    }

    fn reservation(id: &str, start: i64, end: i64, units: u64) -> CapacityReservation {
        CapacityReservation {
            reservation_id: id.into(),
            resource_id: "transformer-test-bay".into(),
            unit: "parallel_test_slots".into(),
            start_micros: start,
            end_micros: end,
            units,
        }
    }

    #[test]
    fn empty_reservations_are_feasible() {
        let result = assess_capacity(&pool(vec![segment(0, 20, 2)]), &[]).unwrap();
        assert!(result.feasible);
        assert_eq!(result.peak_reserved_units, 0);
        assert_eq!(result.peak_capacity_units, 2);
        assert!(result.conflicts.is_empty());
    }

    #[test]
    fn overlapping_reservations_report_exact_conflict_interval() {
        let reservations = vec![reservation("a", 0, 10, 1), reservation("b", 5, 15, 2)];
        let result = assess_capacity(&pool(vec![segment(0, 20, 2)]), &reservations).unwrap();

        assert!(!result.feasible);
        assert_eq!(result.peak_reserved_units, 3);
        assert_eq!(result.peak_overage_units, 1);
        assert_eq!(
            result.conflicts,
            vec![CapacityConflict {
                start_micros: 5,
                end_micros: 10,
                reserved_units: 3,
                capacity_units: 2,
                overage_units: 1,
            }]
        );
    }

    #[test]
    fn touching_half_open_reservations_do_not_overlap() {
        let reservations = vec![reservation("a", 0, 10, 1), reservation("b", 10, 20, 1)];
        let result = assess_capacity(&pool(vec![segment(0, 20, 1)]), &reservations).unwrap();
        assert!(result.feasible);
        assert_eq!(result.peak_reserved_units, 1);
    }

    #[test]
    fn variable_capacity_detects_shift_or_maintenance_bottleneck() {
        let reservations = vec![reservation("a", 0, 7, 1), reservation("b", 5, 10, 1)];
        let result = assess_capacity(
            &pool(vec![segment(0, 5, 2), segment(5, 20, 1)]),
            &reservations,
        )
        .unwrap();

        assert!(!result.feasible);
        assert_eq!(result.conflicts[0].start_micros, 5);
        assert_eq!(result.conflicts[0].end_micros, 7);
        assert_eq!(result.conflicts[0].capacity_units, 1);
    }

    #[test]
    fn reservations_are_clipped_to_the_assessment_horizon() {
        let reservations = vec![reservation("a", -5, 5, 1)];
        let result = assess_capacity(&pool(vec![segment(0, 20, 1)]), &reservations).unwrap();
        assert!(result.feasible);
        assert_eq!(result.peak_reserved_units, 1);
    }

    #[test]
    fn other_resources_are_ignored() {
        let mut other = reservation("other", 0, 20, 99);
        other.resource_id = "different-machine".into();
        let result = assess_capacity(&pool(vec![segment(0, 20, 1)]), &[other]).unwrap();
        assert!(result.feasible);
    }

    fn discrete_tick_oracle(
        pool: &CapacityPool,
        reservations: &[CapacityReservation],
    ) -> CapacityAssessment {
        let mut conflicts: Vec<CapacityConflict> = Vec::new();
        let mut peak_reserved_units = 0_u64;
        let mut peak_capacity_units = pool
            .segments
            .iter()
            .map(|segment| segment.capacity_units)
            .min()
            .unwrap_or(0);
        let mut peak_overage_units = 0_u64;

        // Deliberately simple O(T*R) oracle for small integer-tick domains.
        for tick in pool.window_start_micros..pool.window_end_micros {
            let reserved_units: u64 = reservations
                .iter()
                .filter(|r| {
                    r.resource_id == pool.resource_id
                        && r.start_micros <= tick
                        && tick < r.end_micros
                })
                .map(|r| r.units)
                .sum();
            let capacity_units = pool
                .segments
                .iter()
                .find(|s| s.start_micros <= tick && tick < s.end_micros)
                .expect("validated test pool covers each tick")
                .capacity_units;

            if reserved_units > peak_reserved_units {
                peak_reserved_units = reserved_units;
                peak_capacity_units = capacity_units;
            } else if reserved_units == peak_reserved_units && capacity_units < peak_capacity_units
            {
                peak_capacity_units = capacity_units;
            }

            if reserved_units > capacity_units {
                let overage = reserved_units - capacity_units;
                peak_overage_units = peak_overage_units.max(overage);
                if let Some(previous) = conflicts.last_mut()
                    && previous.end_micros == tick
                    && previous.reserved_units == reserved_units
                    && previous.capacity_units == capacity_units
                    && previous.overage_units == overage
                {
                    previous.end_micros = tick + 1;
                    continue;
                }
                conflicts.push(CapacityConflict {
                    start_micros: tick,
                    end_micros: tick + 1,
                    reserved_units,
                    capacity_units,
                    overage_units: overage,
                });
            }
        }

        CapacityAssessment {
            feasible: conflicts.is_empty(),
            peak_reserved_units,
            peak_capacity_units,
            peak_overage_units,
            conflicts,
        }
    }

    fn all_small_capacity_profiles(length: usize) -> Vec<Vec<u64>> {
        let mut profiles = vec![Vec::new()];
        for _ in 0..length {
            let mut next = Vec::new();
            for prefix in &profiles {
                for capacity in 0..=2 {
                    let mut row = prefix.clone();
                    row.push(capacity);
                    next.push(row);
                }
            }
            profiles = next;
        }
        profiles
    }

    #[test]
    fn event_sweep_matches_discrete_oracle_for_exhaustive_small_domains() {
        let horizon = 4_i64;
        let intervals: Vec<(i64, i64)> = (0..horizon)
            .flat_map(|start| ((start + 1)..=horizon).map(move |end| (start, end)))
            .collect();

        for capacities in all_small_capacity_profiles(horizon as usize) {
            let mut segments = Vec::new();
            let mut start = 0_i64;
            let mut current = capacities[0];
            for (tick, &next_capacity) in capacities.iter().enumerate().skip(1) {
                if next_capacity != current {
                    segments.push(segment(start, tick as i64, current));
                    start = tick as i64;
                    current = next_capacity;
                }
            }
            segments.push(segment(start, horizon, current));
            let p = CapacityPool {
                resource_id: "transformer-test-bay".into(),
                unit: "parallel_test_slots".into(),
                window_start_micros: 0,
                window_end_micros: horizon,
                segments,
            };

            // Exhaust every subset of the ten possible unit reservations.
            for mask in 0_u64..(1_u64 << intervals.len()) {
                let reservations: Vec<_> = intervals
                    .iter()
                    .enumerate()
                    .filter(|(index, _)| (mask & (1_u64 << *index)) != 0)
                    .map(|(index, (start, end))| {
                        reservation(&format!("r-{index}"), *start, *end, 1)
                    })
                    .collect();

                let actual = assess_capacity(&p, &reservations).unwrap();
                let expected = discrete_tick_oracle(&p, &reservations);
                assert_eq!(actual, expected, "capacities={capacities:?}, mask={mask}");
            }
        }
    }

    #[test]
    fn splitting_equal_capacity_segments_does_not_change_conflict_output() {
        let reservations = vec![reservation("a", 0, 10, 1), reservation("b", 2, 8, 2)];
        let single = pool(vec![segment(0, 20, 2)]);
        let split = pool(vec![segment(0, 5, 2), segment(5, 20, 2)]);
        assert_eq!(
            assess_capacity(&single, &reservations).unwrap(),
            assess_capacity(&split, &reservations).unwrap()
        );
    }

    #[test]
    fn splitting_a_reservation_into_adjacent_intervals_preserves_load() {
        let p = pool(vec![segment(0, 20, 1)]);
        let original = vec![
            reservation("whole", 0, 10, 1),
            reservation("other", 3, 7, 1),
        ];
        let split = vec![
            reservation("left", 0, 5, 1),
            reservation("right", 5, 10, 1),
            reservation("other", 3, 7, 1),
        ];
        assert_eq!(
            assess_capacity(&p, &original).unwrap(),
            assess_capacity(&p, &split).unwrap()
        );
    }

    #[test]
    fn reservation_order_does_not_change_assessment() {
        let p = pool(vec![segment(0, 20, 1)]);
        let first = vec![
            reservation("a", 0, 8, 1),
            reservation("b", 4, 12, 1),
            reservation("c", 10, 18, 1),
        ];
        let reversed = first.iter().cloned().rev().collect::<Vec<_>>();
        assert_eq!(
            assess_capacity(&p, &first).unwrap(),
            assess_capacity(&p, &reversed).unwrap()
        );
    }

    #[test]
    fn duplicate_reservation_ids_are_rejected() {
        let reservations = vec![reservation("same", 0, 5, 1), reservation("same", 5, 10, 1)];
        assert_eq!(
            assess_capacity(&pool(vec![segment(0, 20, 2)]), &reservations),
            Err(CapacityError::DuplicateReservationId("same".into()))
        );
    }

    #[test]
    fn unit_mismatch_is_rejected() {
        let mut item = reservation("bad-unit", 0, 5, 1);
        item.unit = "machine_minutes".into();
        assert!(matches!(
            assess_capacity(&pool(vec![segment(0, 20, 2)]), &[item]),
            Err(CapacityError::UnitMismatch { .. })
        ));
    }

    #[test]
    fn zero_capacity_segment_represents_shutdown() {
        let p = pool(vec![segment(0, 10, 0), segment(10, 20, 1)]);
        assert!(p.validate().is_ok());

        let result = assess_capacity(&p, &[]).unwrap();
        assert!(result.feasible);
        assert_eq!(result.peak_capacity_units, 0);
    }

    #[test]
    fn reservation_during_zero_capacity_shutdown_conflicts() {
        let p = pool(vec![segment(0, 10, 0), segment(10, 20, 1)]);
        let result = assess_capacity(&p, &[reservation("during-shutdown", 3, 7, 1)]).unwrap();

        assert!(!result.feasible);
        assert_eq!(result.peak_overage_units, 1);
        assert_eq!(result.conflicts[0].capacity_units, 0);
        assert_eq!(result.conflicts[0].start_micros, 3);
        assert_eq!(result.conflicts[0].end_micros, 7);
    }

    #[test]
    fn capacity_segments_must_cover_window_without_gaps() {
        let invalid = pool(vec![segment(0, 5, 1), segment(6, 20, 1)]);
        assert_eq!(
            invalid.validate(),
            Err(CapacityError::NonContiguousSegments { index: 1 })
        );
    }

    #[test]
    fn capacity_segments_must_not_overlap() {
        let invalid = pool(vec![segment(0, 12, 1), segment(10, 20, 1)]);
        assert_eq!(
            invalid.validate(),
            Err(CapacityError::NonContiguousSegments { index: 1 })
        );
    }

    #[test]
    fn duplicate_events_that_overflow_u64_are_rejected() {
        let reservations = vec![
            reservation("a", 0, 10, u64::MAX),
            reservation("b", 0, 10, 1),
        ];
        assert_eq!(
            assess_capacity(&pool(vec![segment(0, 20, u64::MAX)]), &reservations),
            Err(CapacityError::ArithmeticOverflow)
        );
    }

    #[test]
    fn invalid_reservation_window_is_rejected() {
        let item = reservation("bad-window", 5, 5, 1);
        assert_eq!(
            assess_capacity(&pool(vec![segment(0, 20, 2)]), &[item]),
            Err(CapacityError::InvalidReservationWindow("bad-window".into()))
        );
    }

    #[test]
    fn zero_reservation_units_are_rejected() {
        let item = reservation("zero", 0, 5, 0);
        assert_eq!(
            assess_capacity(&pool(vec![segment(0, 20, 2)]), &[item]),
            Err(CapacityError::ZeroReservationUnits("zero".into()))
        );
    }

    #[test]
    fn reservations_for_other_resource_do_not_trigger_unit_mismatch() {
        let mut item = reservation("other", 0, 10, 1);
        item.resource_id = "other-resource".into();
        item.unit = "unrelated-unit".into();
        let result = assess_capacity(&pool(vec![segment(0, 20, 1)]), &[item]).unwrap();
        assert!(result.feasible);
    }
    #[test]
    fn uniform_time_translation_preserves_capacity_assessment() {
        let original_pool = pool(vec![segment(0, 6, 2), segment(6, 20, 1)]);
        let original_reservations = vec![
            reservation("a", -4, 3, 1),
            reservation("b", 2, 9, 1),
            reservation("c", 7, 12, 1),
        ];
        let expected = assess_capacity(&original_pool, &original_reservations).unwrap();

        let offset = 1_000_i64;
        let mut translated_pool = original_pool.clone();
        translated_pool.window_start_micros += offset;
        translated_pool.window_end_micros += offset;
        for segment in &mut translated_pool.segments {
            segment.start_micros += offset;
            segment.end_micros += offset;
        }

        let mut translated_reservations = original_reservations.clone();
        for item in &mut translated_reservations {
            item.start_micros += offset;
            item.end_micros += offset;
        }

        let mut actual = assess_capacity(&translated_pool, &translated_reservations).unwrap();
        for conflict in &mut actual.conflicts {
            conflict.start_micros -= offset;
            conflict.end_micros -= offset;
        }

        assert_eq!(actual, expected);
    }

    #[test]
    fn uniform_capacity_scaling_preserves_feasibility_and_conflict_intervals() {
        let original_pool = pool(vec![segment(0, 5, 2), segment(5, 20, 1)]);
        let original_reservations = vec![
            reservation("a", 0, 10, 1),
            reservation("b", 5, 9, 1),
        ];
        let expected = assess_capacity(&original_pool, &original_reservations).unwrap();

        let factor = 3_u64;
        let mut scaled_pool = original_pool.clone();
        for segment in &mut scaled_pool.segments {
            segment.capacity_units *= factor;
        }

        let scaled_reservations = original_reservations
            .iter()
            .cloned()
            .map(|mut item| {
                item.units *= factor;
                item
            })
            .collect::<Vec<_>>();
        let actual = assess_capacity(&scaled_pool, &scaled_reservations).unwrap();

        assert_eq!(actual.feasible, expected.feasible);
        assert_eq!(
            actual.peak_reserved_units,
            expected.peak_reserved_units * factor
        );
        assert_eq!(
            actual.peak_capacity_units,
            expected.peak_capacity_units * factor
        );
        assert_eq!(
            actual.peak_overage_units,
            expected.peak_overage_units * factor
        );
        assert_eq!(actual.conflicts.len(), expected.conflicts.len());
        for (actual_conflict, expected_conflict) in
            actual.conflicts.iter().zip(&expected.conflicts)
        {
            assert_eq!(actual_conflict.start_micros, expected_conflict.start_micros);
            assert_eq!(actual_conflict.end_micros, expected_conflict.end_micros);
            assert_eq!(
                actual_conflict.reserved_units,
                expected_conflict.reserved_units * factor
            );
            assert_eq!(
                actual_conflict.capacity_units,
                expected_conflict.capacity_units * factor
            );
            assert_eq!(
                actual_conflict.overage_units,
                expected_conflict.overage_units * factor
            );
        }
    }

}
