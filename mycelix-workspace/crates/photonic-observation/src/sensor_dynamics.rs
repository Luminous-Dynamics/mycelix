// Copyright (C) 2026 Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Explicit first-order sensor-response and refractory-policy oracle.
//!
//! This is a deterministic offline model, not a device-qualified camera
//! simulator. It exposes the low-pass and refractory assumptions instead of
//! silently folding them into an ideal threshold. The two refractory reference
//! policies are model alternatives that must be distinguished against measured
//! device data.

use crate::virtual_event::{LogIntensitySample, LogIntensityAnchor, VirtualEvent};
use crate::{IdealThresholds, Polarity, ThresholdClassification, TimestampBin};

/// Comparator-reference behavior while an event pixel is refractory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RefractoryReferencePolicy {
    /// Hold the comparator reference. If the excursion persists after dead time,
    /// emit the deferred event at the first observable sample after refractory.
    HoldUntilRefractoryEnds,
    /// Track the filtered signal during refractory. Contrast accumulated during
    /// dead time is discarded, so a blocked threshold crossing is not replayed.
    TrackFilteredSignalDuringRefractory,
}

/// Declared first-order sensor response assumptions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FirstOrderSensorProfile {
    /// First-order low-pass time constant in nanoseconds. Zero bypasses filtering.
    pub low_pass_time_constant_ns: f64,
    /// Refractory duration after an emitted event, in nanoseconds.
    pub refractory_ns: u64,
    /// Explicit model of comparator reference behavior during refractory.
    pub refractory_reference_policy: RefractoryReferencePolicy,
}

/// Why a sensor-response simulation could not be evaluated.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorDynamicsError {
    EmptyTrace,
    InvalidLowPassTimeConstant,
    InvalidCornerFrequency,
    NonFiniteLogIntensity { sample_index: usize },
    TimestampNotStrictlyIncreasing { sample_index: usize },
    TimestampIntervalOverflow { sample_index: usize },
    NonFiniteFilteredValue { sample_index: usize },
    UnresolvedMultipleCrossings { sample_index: usize },
}

/// Deterministic output of the declared sensor-response model.
#[derive(Clone, Debug, PartialEq)]
pub struct SensorDynamicsResult {
    /// First source sample, retained as a trace-domain reference anchor.
    pub anchor: LogIntensityAnchor,
    /// Filtered log-intensity values at each supplied source timestamp.
    pub filtered_samples: Vec<LogIntensitySample>,
    /// Events emitted by the declared threshold and refractory model.
    pub events: Vec<VirtualEvent>,
    /// First threshold crossings observed during refractory. Under the hold
    /// policy some are deferred and emitted once dead time expires; under the
    /// track policy blocked contrast is discarded.
    pub refractory_blocked_crossings: u64,
}

/// Convert a first-order low-pass corner frequency into a time constant.
///
/// This conversion applies only to a single-pole first-order model:
/// tau = 1 / (2 * pi * f_c). A measured multi-pole transfer function must not
/// be collapsed into this value without a declared fit and held-out residuals.
pub fn time_constant_ns_from_corner_hz(
    corner_frequency_hz: f64,
) -> Result<f64, SensorDynamicsError> {
    if !corner_frequency_hz.is_finite() || corner_frequency_hz <= 0.0 {
        return Err(SensorDynamicsError::InvalidCornerFrequency);
    }
    let tau_ns = 1_000_000_000.0 / (2.0 * std::f64::consts::PI * corner_frequency_hz);
    if !tau_ns.is_finite() || tau_ns <= 0.0 {
        return Err(SensorDynamicsError::InvalidCornerFrequency);
    }
    Ok(tau_ns)
}

/// Simulate first-order filtering, ideal ON/OFF thresholds and explicit
/// refractory-reference behavior over a high-rate log-intensity trace.
///
/// The first sample is a trace-domain reference anchor, not independent
/// photometric calibration. The filtered value is updated exactly at supplied
/// source sample times using the first-order exponential response. A threshold
/// crossing is timestamped by an interval beginning after the last known
/// sub-threshold sample. If an event is deferred until refractory ends, the
/// lower timestamp bound is clipped to the refractory-expiry time.
///
/// At most one threshold event may be localized within one source-sample
/// interval; any residual second crossing returns an error rather than inventing
/// an event time. The input sampling must be dense enough to resolve the
/// intended waveform.
///
/// The model omits per-pixel heterogeneity, threshold drift, shot/read noise,
/// saturation, background activity, multi-pole transfer functions, bus
/// arbitration and packet transport. Those must be separately measured or
/// simulated. The two refractory policies are hypotheses, not universal sensor
/// semantics.
pub fn simulate_first_order_sensor(
    trace: &[LogIntensitySample],
    thresholds: IdealThresholds,
    profile: FirstOrderSensorProfile,
) -> Result<SensorDynamicsResult, SensorDynamicsError> {
    if !profile.low_pass_time_constant_ns.is_finite()
        || profile.low_pass_time_constant_ns < 0.0
    {
        return Err(SensorDynamicsError::InvalidLowPassTimeConstant);
    }

    let Some(first) = trace.first().copied() else {
        return Err(SensorDynamicsError::EmptyTrace);
    };
    if !first.log_intensity.is_finite() {
        return Err(SensorDynamicsError::NonFiniteLogIntensity { sample_index: 0 });
    }

    let anchor_end_ns = first
        .timestamp_ns
        .checked_add(1)
        .ok_or(SensorDynamicsError::TimestampIntervalOverflow { sample_index: 0 })?;
    let anchor = LogIntensityAnchor {
        timestamp: TimestampBin::new(first.timestamp_ns, anchor_end_ns)
            .map_err(|_| SensorDynamicsError::TimestampIntervalOverflow { sample_index: 0 })?,
        log_intensity: first.log_intensity,
    };

    let mut filtered_reference = first.log_intensity;
    let mut comparator_reference = first.log_intensity;
    let mut previous_timestamp_ns = first.timestamp_ns;
    let mut last_emitted_sample_time_ns: Option<u64> = None;
    let mut hold_crossing_pending = false;
    let mut refractory_blocked_crossings = 0_u64;
    let mut filtered_samples = Vec::with_capacity(trace.len());
    let mut events = Vec::new();
    filtered_samples.push(first);

    for (sample_index, sample) in trace.iter().copied().enumerate().skip(1) {
        if !sample.log_intensity.is_finite() {
            return Err(SensorDynamicsError::NonFiniteLogIntensity { sample_index });
        }
        if sample.timestamp_ns <= previous_timestamp_ns {
            return Err(SensorDynamicsError::TimestampNotStrictlyIncreasing { sample_index });
        }

        let delta_ns = (sample.timestamp_ns - previous_timestamp_ns) as f64;
        let filtered = if profile.low_pass_time_constant_ns == 0.0 {
            sample.log_intensity
        } else {
            let decay = (-delta_ns / profile.low_pass_time_constant_ns).exp();
            filtered_reference * decay + sample.log_intensity * (1.0 - decay)
        };
        if !filtered.is_finite() {
            return Err(SensorDynamicsError::NonFiniteFilteredValue { sample_index });
        }
        filtered_samples.push(LogIntensitySample {
            timestamp_ns: sample.timestamp_ns,
            log_intensity: filtered,
        });

        let increment = filtered - comparator_reference;
        if !increment.is_finite() {
            return Err(SensorDynamicsError::NonFiniteFilteredValue { sample_index });
        }
        let classification = thresholds
            .classify_increment(increment)
            .map_err(|_| SensorDynamicsError::NonFiniteFilteredValue { sample_index })?;

        let refractory_until_ns = last_emitted_sample_time_ns.map(|last| {
            last.checked_add(profile.refractory_ns).unwrap_or(u64::MAX)
        });
        let in_refractory = refractory_until_ns
            .is_some_and(|refractory_until| sample.timestamp_ns < refractory_until);

        let mut deferred_event_start_ns = None;

        match profile.refractory_reference_policy {
            RefractoryReferencePolicy::HoldUntilRefractoryEnds => {
                if in_refractory {
                    if classification != ThresholdClassification::NoCrossing {
                        if !hold_crossing_pending {
                            refractory_blocked_crossings =
                                refractory_blocked_crossings.saturating_add(1);
                        }
                        hold_crossing_pending = true;
                    } else {
                        hold_crossing_pending = false;
                    }
                } else if hold_crossing_pending {
                    deferred_event_start_ns = refractory_until_ns;
                    hold_crossing_pending = false;
                }
            }
            RefractoryReferencePolicy::TrackFilteredSignalDuringRefractory => {
                if in_refractory {
                    if classification != ThresholdClassification::NoCrossing {
                        refractory_blocked_crossings =
                            refractory_blocked_crossings.saturating_add(1);
                    }
                    comparator_reference = filtered;
                }
            }
        }

        if in_refractory {
            filtered_reference = filtered;
            previous_timestamp_ns = sample.timestamp_ns;
            continue;
        }

        if classification != ThresholdClassification::NoCrossing {
            let polarity = match classification {
                ThresholdClassification::Event(polarity) => polarity,
                ThresholdClassification::NoCrossing => unreachable!(),
            };
            let signed_threshold = match polarity {
                Polarity::On => thresholds.on(),
                Polarity::Off => -thresholds.off(),
            };
            let next_comparator_reference = comparator_reference + signed_threshold;
            if !next_comparator_reference.is_finite() {
                return Err(SensorDynamicsError::NonFiniteFilteredValue { sample_index });
            }

            let residual = filtered - next_comparator_reference;
            if !residual.is_finite() {
                return Err(SensorDynamicsError::NonFiniteFilteredValue { sample_index });
            }
            if residual >= thresholds.on() || residual <= -thresholds.off() {
                return Err(SensorDynamicsError::UnresolvedMultipleCrossings { sample_index });
            }

            let source_interval_start = previous_timestamp_ns
                .checked_add(1)
                .ok_or(SensorDynamicsError::TimestampIntervalOverflow { sample_index })?;
            let crossing_start = deferred_event_start_ns
                .unwrap_or(source_interval_start)
                .max(source_interval_start.min(deferred_event_start_ns.unwrap_or(source_interval_start)));
            let event_start_ns = crossing_start.min(sample.timestamp_ns);
            let event_end_exclusive_ns = sample
                .timestamp_ns
                .checked_add(1)
                .ok_or(SensorDynamicsError::TimestampIntervalOverflow { sample_index })?;
            if event_start_ns >= event_end_exclusive_ns {
                return Err(SensorDynamicsError::TimestampIntervalOverflow { sample_index });
            }

            let timestamp = TimestampBin::new(event_start_ns, event_end_exclusive_ns)
                .map_err(|_| SensorDynamicsError::TimestampIntervalOverflow { sample_index })?;
            events.push(VirtualEvent {
                timestamp,
                source_sample_index: sample_index,
                polarity,
            });
            comparator_reference = next_comparator_reference;
            last_emitted_sample_time_ns = Some(sample.timestamp_ns);
        }

        filtered_reference = filtered;
        previous_timestamp_ns = sample.timestamp_ns;
    }

    Ok(SensorDynamicsResult {
        anchor,
        filtered_samples,
        events,
        refractory_blocked_crossings,
    })
}
