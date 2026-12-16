// Copyright (C) 2026 Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Deterministic virtual eventization of a high-rate log-intensity trace.
//!
//! This is an ideal offline oracle for E93. It does not model sensor noise,
//! temporal low-pass response, refractory suppression, packet transport,
//! pixel mismatch, or physical acquisition latency. Crossing times are retained
//! as intervals between source samples rather than reported as exact times.

use crate::{IdealThresholds, Polarity, ThresholdClassification, TimestampBin};

/// One high-rate source sample in the log-intensity domain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LogIntensitySample {
    /// Source timestamp in nanoseconds.
    pub timestamp_ns: u64,
    /// Natural logarithm of the positive intensity.
    pub log_intensity: f64,
}

/// The first source sample used to anchor the trace-domain log intensity.
///
/// This is not an independent photometric calibration. Physical absolute-scale
/// claims require a separately qualified intensity standard or monitor receipt.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LogIntensityAnchor {
    /// The source-time support of the anchor sample.
    pub timestamp: TimestampBin,
    /// Absolute log-intensity at the anchor.
    pub log_intensity: f64,
}

/// One ideal threshold crossing inferred from adjacent source samples.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VirtualEvent {
    /// Conservative half-open interval containing the threshold-crossing time.
    pub timestamp: TimestampBin,
    /// Index of the source sample at which the crossing was first observed.
    pub source_sample_index: usize,
    /// Threshold-crossing polarity.
    pub polarity: Polarity,
}

/// Complete output of virtual eventization, including its absolute-scale anchor.
#[derive(Clone, Debug, PartialEq)]
pub struct VirtualEventization {
    pub anchor: LogIntensityAnchor,
    pub events: Vec<VirtualEvent>,
}

/// Why a source trace cannot be eventized by this ideal sampled-data oracle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VirtualEventError {
    EmptyTrace,
    NonFiniteLogIntensity { sample_index: usize },
    TimestampNotStrictlyIncreasing { sample_index: usize },
    TimestampIntervalOverflow { sample_index: usize },
    NonFiniteIncrement { sample_index: usize },
    UnresolvedMultipleCrossings { sample_index: usize },
}

/// Convert a sufficiently sampled log-intensity trace into ideal ON/OFF events.
///
/// The first sample is retained as an absolute anchor. Thereafter the reference
/// advances by the calibrated ON or OFF threshold when a crossing is observed.
/// Each event time is the interval from the preceding sample timestamp through
/// the current sample timestamp (represented as a half-open integer-nanosecond
/// interval).
///
/// At most one event may be emitted for a source-sample interval. If the
/// threshold residual after that event still crosses another threshold, the
/// input sampling is insufficient to locate the additional crossing and the
/// function returns UnresolvedMultipleCrossings instead of inventing event
/// times. Callers must supply a higher-rate source trace or an independently
/// measured event stream.
///
/// The oracle only sees the supplied samples. A threshold excursion that rises
/// above a threshold and returns below it entirely between two source samples
/// is unobservable to this routine and will not be synthesized. The source trace
/// must have sufficient temporal bandwidth and sampling density for the intended
/// eventization experiment.
///
/// This routine intentionally omits refractory, low-pass, sensor-noise and
/// transport effects. Its outputs are synthetic/virtual observations only.
pub fn virtual_eventize(
    trace: &[LogIntensitySample],
    thresholds: IdealThresholds,
) -> Result<VirtualEventization, VirtualEventError> {
    let Some(first) = trace.first().copied() else {
        return Err(VirtualEventError::EmptyTrace);
    };

    if !first.log_intensity.is_finite() {
        return Err(VirtualEventError::NonFiniteLogIntensity { sample_index: 0 });
    }

    let anchor_end = first
        .timestamp_ns
        .checked_add(1)
        .ok_or(VirtualEventError::TimestampIntervalOverflow { sample_index: 0 })?;

    let anchor = LogIntensityAnchor {
        timestamp: TimestampBin::new(first.timestamp_ns, anchor_end)
            .map_err(|_| VirtualEventError::TimestampIntervalOverflow { sample_index: 0 })?,
        log_intensity: first.log_intensity,
    };

    let mut reference = first.log_intensity;
    let mut previous_timestamp_ns = first.timestamp_ns;
    let mut events = Vec::new();

    for (sample_index, sample) in trace.iter().copied().enumerate().skip(1) {
        if !sample.log_intensity.is_finite() {
            return Err(VirtualEventError::NonFiniteLogIntensity { sample_index });
        }
        if sample.timestamp_ns <= previous_timestamp_ns {
            return Err(VirtualEventError::TimestampNotStrictlyIncreasing { sample_index });
        }

        let increment = sample.log_intensity - reference;
        if !increment.is_finite() {
            return Err(VirtualEventError::NonFiniteIncrement { sample_index });
        }

        match thresholds
            .classify_increment(increment)
            .map_err(|_| VirtualEventError::NonFiniteIncrement { sample_index })?
        {
            ThresholdClassification::NoCrossing => {}
            ThresholdClassification::Event(polarity) => {
                let signed_threshold = match polarity {
                    Polarity::On => thresholds.on(),
                    Polarity::Off => -thresholds.off(),
                };
                let next_reference = reference + signed_threshold;
                if !next_reference.is_finite() {
                    return Err(VirtualEventError::NonFiniteIncrement { sample_index });
                }

                let residual = sample.log_intensity - next_reference;
                if !residual.is_finite() {
                    return Err(VirtualEventError::NonFiniteIncrement { sample_index });
                }
                if residual >= thresholds.on() || residual <= -thresholds.off() {
                    return Err(VirtualEventError::UnresolvedMultipleCrossings { sample_index });
                }

                // The preceding sample is known not to have crossed the threshold.
                // For integer-nanosecond source samples, the crossing can therefore
                // occur no earlier than the next tick after that sample.
                let start_ns = previous_timestamp_ns
                    .checked_add(1)
                    .ok_or(VirtualEventError::TimestampIntervalOverflow { sample_index })?;
                let end_exclusive_ns = sample
                    .timestamp_ns
                    .checked_add(1)
                    .ok_or(VirtualEventError::TimestampIntervalOverflow { sample_index })?;
                let timestamp = TimestampBin::new(start_ns, end_exclusive_ns)
                    .map_err(|_| VirtualEventError::TimestampIntervalOverflow { sample_index })?;

                events.push(VirtualEvent {
                    timestamp,
                    source_sample_index: sample_index,
                    polarity,
                });
                reference = next_reference;
            }
        }

        previous_timestamp_ns = sample.timestamp_ns;
    }

    Ok(VirtualEventization { anchor, events })
}
