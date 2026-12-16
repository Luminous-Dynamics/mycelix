// Copyright (C) 2026 Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Deterministic rate-matched virtual-event versus uniform-frame comparison.
//!
//! This benchmark oracle compares two representations of the same supplied
//! high-rate scalar log-intensity trace. It matches the number of state updates,
//! reports encoded bytes from an explicitly supplied record-size model, and
//! evaluates zero-order-hold reconstruction error. It does not measure physical
//! sensor latency, photon dose, wall-plug energy, noise, refractory behavior,
//! analog bandwidth, transport loss, or camera-specific event encoding.

use crate::virtual_event::{
    LogIntensitySample, VirtualEventError, VirtualEventization, virtual_eventize,
};
use crate::{IdealThresholds, Polarity};

/// Explicit record-size assumptions for one scalar-channel benchmark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RateMatchConfig {
    /// Encoded bytes for the absolute log-intensity anchor carried by the event stream.
    pub event_anchor_record_bytes: u64,
    /// Encoded bytes per virtual event, including timestamp interval and polarity.
    pub event_record_bytes: u64,
    /// Encoded bytes per uniformly sampled absolute frame observation.
    pub frame_record_bytes: u64,
}

/// Why a rate-matched virtual comparison could not be produced.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RateMatchError {
    Eventization(VirtualEventError),
    ZeroEventAnchorRecordBytes,
    ZeroEventRecordBytes,
    ZeroFrameRecordBytes,
    EncodedByteCountOverflow,
}

/// Rate-matched comparison of ideal virtual events and uniformly sampled frames.
#[derive(Clone, Debug, PartialEq)]
pub struct RateMatchedComparison {
    /// Ideal virtual eventization, including its absolute anchor.
    pub eventization: VirtualEventization,
    /// Source-sample indices chosen by the deterministic uniform frame sampler.
    pub frame_sample_indices: Vec<usize>,
    /// Number of event updates including the absolute anchor.
    pub event_update_count: usize,
    /// Number of absolute frame updates; equal to event_update_count.
    pub frame_update_count: usize,
    /// Root-mean-square log-intensity reconstruction error for event updates.
    pub event_rmse: f64,
    /// Root-mean-square log-intensity reconstruction error for uniform frames.
    pub frame_rmse: f64,
    /// Event anchor plus virtual event payload bytes under RateMatchConfig.
    pub event_encoded_bytes: u64,
    /// Uniform frame payload bytes under RateMatchConfig.
    pub frame_encoded_bytes: u64,
    /// Source trace duration, if it contains at least two samples.
    pub source_duration_ns: Option<u64>,
    /// Virtual event rate over the source trace duration, if defined.
    pub event_rate_hz: Option<f64>,
    /// Uniform-frame update rate over the source trace duration, if defined.
    pub frame_update_rate_hz: Option<f64>,
    /// Fraction of adjacent source-sample intervals that generated an event.
    ///
    /// This is a trace-specific activity statistic, not a universal camera
    /// activity coefficient or a hardware admission threshold.
    pub event_activity_fraction: Option<f64>,
}

/// Select sample_count approximately uniform source indices.
///
/// For two or more samples the first and last source points are always included.
/// A one-sample trace selects index zero. A request for more observations than
/// source samples is rejected rather than duplicating frames and overstating
/// independent updates.
pub fn uniform_frame_sample_indices(
    source_sample_count: usize,
    sample_count: usize,
) -> Option<Vec<usize>> {
    if source_sample_count == 0 || sample_count == 0 || sample_count > source_sample_count {
        return None;
    }
    if sample_count == 1 {
        return Some(vec![0]);
    }

    let last = source_sample_count - 1;
    let denominator = sample_count - 1;
    Some(
        (0..sample_count)
            .map(|index| index * last / denominator)
            .collect(),
    )
}


/// Select approximately uniform frame timestamps from an irregular source trace.
///
/// The first and last source samples are included when sample_count is greater
/// than one. Intermediate target times are equally spaced over the acquisition
/// duration; the nearest available source sample is selected, with deterministic
/// earlier-sample tie-breaking and enough remaining indices reserved to avoid
/// duplicate updates. The trace timestamps must be strictly increasing.
pub fn uniform_frame_sample_indices_by_time(
    trace: &[LogIntensitySample],
    sample_count: usize,
) -> Option<Vec<usize>> {
    let source_sample_count = trace.len();
    if source_sample_count == 0
        || sample_count == 0
        || sample_count > source_sample_count
        || trace
            .windows(2)
            .any(|pair| pair[1].timestamp_ns <= pair[0].timestamp_ns)
    {
        return None;
    }
    if sample_count == 1 {
        return Some(vec![0]);
    }

    let start_ns = trace[0].timestamp_ns as u128;
    let end_ns = trace[source_sample_count - 1].timestamp_ns as u128;
    let duration_ns = end_ns - start_ns;
    let denominator = (sample_count - 1) as u128;
    let mut selected = Vec::with_capacity(sample_count);
    let mut previous_index = None;

    for sample_position in 0..sample_count {
        let target_ns =
            start_ns + duration_ns * sample_position as u128 / denominator;
        let min_index = previous_index.map_or(0, |index| index + 1);
        let remaining_after = sample_count - sample_position - 1;
        let max_index = source_sample_count - 1 - remaining_after;
        let candidates = &trace[min_index..=max_index];
        let insertion = candidates.partition_point(|sample| {
            (sample.timestamp_ns as u128) < target_ns
        });
        let upper_index = min_index + insertion;

        let chosen_index = if upper_index > max_index {
            max_index
        } else if upper_index == min_index {
            upper_index
        } else {
            let lower_index = upper_index - 1;
            let lower_distance = target_ns - trace[lower_index].timestamp_ns as u128;
            let upper_distance = trace[upper_index].timestamp_ns as u128 - target_ns;
            if lower_distance <= upper_distance {
                lower_index
            } else {
                upper_index
            }
        };

        selected.push(chosen_index);
        previous_index = Some(chosen_index);
    }

    Some(selected)
}

fn rmse(expected: &[f64], reconstructed: &[f64]) -> f64 {
    let squared_error = expected
        .iter()
        .zip(reconstructed.iter())
        .map(|(target, estimate)| {
            let error = target - estimate;
            error * error
        })
        .sum::<f64>();
    (squared_error / expected.len() as f64).sqrt()
}

/// Compare ideal virtual-event and uniform-frame reconstruction at equal update
/// count over one source trace.
///
/// Both estimators use zero-order hold:
/// - event state begins at the absolute anchor and changes by the calibrated
///   ON/OFF threshold when a virtual event is observed;
/// - frame state changes to the exact source log-intensity at each selected
///   uniform frame sample.
///
/// The comparison intentionally keeps update count, encoded bytes and physical
/// cost separate. Different record sizes can make the methods unequal in bytes
/// even though their update counts match. Physical cost is not estimated here.
pub fn compare_rate_matched(
    trace: &[LogIntensitySample],
    thresholds: IdealThresholds,
    config: RateMatchConfig,
) -> Result<RateMatchedComparison, RateMatchError> {
    if config.event_anchor_record_bytes == 0 {
        return Err(RateMatchError::ZeroEventAnchorRecordBytes);
    }
    if config.event_record_bytes == 0 {
        return Err(RateMatchError::ZeroEventRecordBytes);
    }
    if config.frame_record_bytes == 0 {
        return Err(RateMatchError::ZeroFrameRecordBytes);
    }

    let eventization = virtual_eventize(trace, thresholds).map_err(RateMatchError::Eventization)?;

    let event_update_count = eventization.events.len() + 1;
    let frame_sample_indices =
        uniform_frame_sample_indices_by_time(trace, event_update_count)
            .ok_or(RateMatchError::EncodedByteCountOverflow)?;
    let frame_update_count = frame_sample_indices.len();

    let mut event_estimates = Vec::with_capacity(trace.len());
    let mut event_reference = eventization.anchor.log_intensity;
    let mut event_cursor = 0usize;

    for (sample_index, _) in trace.iter().enumerate() {
        while event_cursor < eventization.events.len()
            && eventization.events[event_cursor].source_sample_index == sample_index
        {
            event_reference += match eventization.events[event_cursor].polarity {
                Polarity::On => thresholds.on(),
                Polarity::Off => -thresholds.off(),
            };
            event_cursor += 1;
        }
        event_estimates.push(event_reference);
    }

    let mut frame_estimates = Vec::with_capacity(trace.len());
    let mut frame_cursor = 0usize;
    let mut frame_reference = trace[0].log_intensity;

    for (sample_index, sample) in trace.iter().enumerate() {
        if frame_cursor < frame_sample_indices.len()
            && frame_sample_indices[frame_cursor] == sample_index
        {
            frame_reference = sample.log_intensity;
            frame_cursor += 1;
        }
        frame_estimates.push(frame_reference);
    }

    let expected: Vec<f64> = trace.iter().map(|sample| sample.log_intensity).collect();
    let event_rmse = rmse(&expected, &event_estimates);
    let frame_rmse = rmse(&expected, &frame_estimates);

    let event_payload_bytes = (eventization.events.len() as u64)
        .checked_mul(config.event_record_bytes)
        .ok_or(RateMatchError::EncodedByteCountOverflow)?;
    let event_encoded_bytes = config
        .event_anchor_record_bytes
        .checked_add(event_payload_bytes)
        .ok_or(RateMatchError::EncodedByteCountOverflow)?;
    let frame_encoded_bytes = (frame_update_count as u64)
        .checked_mul(config.frame_record_bytes)
        .ok_or(RateMatchError::EncodedByteCountOverflow)?;

    let source_duration_ns = trace
        .last()
        .and_then(|last| {
            trace
                .first()
                .map(|first| last.timestamp_ns - first.timestamp_ns)
        })
        .filter(|duration| *duration > 0);

    let event_rate_hz = source_duration_ns
        .map(|duration| eventization.events.len() as f64 * 1_000_000_000.0 / duration as f64);
    let frame_update_rate_hz = source_duration_ns.map(|duration| {
        frame_update_count.saturating_sub(1) as f64 * 1_000_000_000.0 / duration as f64
    });
    let event_activity_fraction = if trace.len() > 1 {
        Some(eventization.events.len() as f64 / (trace.len() - 1) as f64)
    } else {
        None
    };

    Ok(RateMatchedComparison {
        eventization,
        frame_sample_indices,
        event_update_count,
        frame_update_count,
        event_rmse,
        frame_rmse,
        event_encoded_bytes,
        frame_encoded_bytes,
        source_duration_ns,
        event_rate_hz,
        frame_update_rate_hz,
        event_activity_fraction,
    })
}
