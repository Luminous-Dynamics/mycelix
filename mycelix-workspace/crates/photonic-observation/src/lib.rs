// Copyright (C) 2026 Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Fail-closed observation semantics for event-native photonic inference.
//!
//! This crate is deliberately a contract/oracle layer, not a physical event-camera
//! simulator. It establishes when an interval may contribute negative evidence,
//! how source-event lineage is validated, and how ideal threshold/timestamp
//! primitives behave. Device-specific sensor physics and calibrated likelihoods
//! remain separate research work.

#![forbid(unsafe_code)]

pub mod calibration;
pub mod rate_match;
pub mod sensor_dynamics;

pub use sensor_dynamics::{
    FirstOrderSensorProfile, RefractoryReferencePolicy, SensorDynamicsError, SensorDynamicsResult,
    simulate_first_order_sensor, time_constant_ns_from_corner_hz,
};

pub use calibration::{
    AcquisitionContext, CalibrationProfileManifest, CalibrationQualityError, CalibrationQualityPolicy,
    CalibrationValidationError, PixelCalibrationQuality, PolarityCalibrationQuality,
    validate_calibration_coverage, validate_calibration_quality,
};
pub mod virtual_event;

pub use rate_match::{
    RateMatchConfig, RateMatchError, RateMatchedComparison, compare_rate_matched,
    uniform_frame_sample_indices, uniform_frame_sample_indices_by_time,
};

pub use virtual_event::{
    LogIntensityAnchor, LogIntensitySample, VirtualEvent, VirtualEventError, VirtualEventization,
    virtual_eventize,
};

/// Event polarity under the conventional log-intensity increment sign convention.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Polarity {
    /// Positive log-intensity increment reached the ON threshold.
    On,
    /// Negative log-intensity increment reached the OFF threshold.
    Off,
}

/// The outcome of a single idealized log-intensity increment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThresholdClassification {
    /// The positive or negative threshold was crossed.
    Event(Polarity),
    /// Neither threshold was crossed by this increment.
    ///
    /// This is a pointwise result under the ideal threshold model only. It is not
    /// sufficient by itself to establish an observed no-event interval.
    NoCrossing,
}

/// Errors returned when declaring an ideal threshold model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThresholdError {
    InvalidOnThreshold,
    InvalidOffThreshold,
    NonFiniteIncrement,
}

/// Separate positive magnitudes for ON and OFF log-intensity thresholds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IdealThresholds {
    on: f64,
    off: f64,
}

impl IdealThresholds {
    /// Create an ideal threshold model. Both threshold magnitudes must be finite
    /// and strictly positive.
    pub fn new(on: f64, off: f64) -> Result<Self, ThresholdError> {
        if !on.is_finite() || on <= 0.0 {
            return Err(ThresholdError::InvalidOnThreshold);
        }
        if !off.is_finite() || off <= 0.0 {
            return Err(ThresholdError::InvalidOffThreshold);
        }
        Ok(Self { on, off })
    }

    pub fn on(&self) -> f64 {
        self.on
    }

    pub fn off(&self) -> f64 {
        self.off
    }

    /// Classify one log-intensity increment under the ideal threshold model.
    ///
    /// Equality at either threshold is a crossing. Asymmetric ON/OFF thresholds
    /// are represented explicitly.
    pub fn classify_increment(
        &self,
        increment: f64,
    ) -> Result<ThresholdClassification, ThresholdError> {
        if !increment.is_finite() {
            return Err(ThresholdError::NonFiniteIncrement);
        }

        if increment >= self.on {
            Ok(ThresholdClassification::Event(Polarity::On))
        } else if increment <= -self.off {
            Ok(ThresholdClassification::Event(Polarity::Off))
        } else {
            Ok(ThresholdClassification::NoCrossing)
        }
    }
}

/// A quantized timestamp is an interval, not an exact physical event time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimestampBin {
    /// Inclusive lower bound of the timestamp bin.
    pub start_ns: u64,
    /// Exclusive upper bound of the timestamp bin.
    pub end_exclusive_ns: u64,
}

/// Errors from timestamp quantization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimestampError {
    ZeroQuantum,
    BinEndOverflow,
    InvalidBounds,
}

/// Ordering between two uncertain half-open timestamp intervals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimestampRelation {
    /// Every time in the left interval precedes every time in the right interval.
    Before,
    /// The intervals overlap, so timestamp values alone cannot establish order.
    Overlapping,
    /// Every time in the left interval follows every time in the right interval.
    After,
}

impl TimestampBin {
    /// Construct a validated half-open timestamp interval.
    pub fn new(start_ns: u64, end_exclusive_ns: u64) -> Result<Self, TimestampError> {
        if start_ns >= end_exclusive_ns {
            return Err(TimestampError::InvalidBounds);
        }
        Ok(Self {
            start_ns,
            end_exclusive_ns,
        })
    }

    /// Return the half-open timestamp bin containing the supplied timestamp.
    pub fn containing(timestamp_ns: u64, quantum_ns: u64) -> Result<Self, TimestampError> {
        if quantum_ns == 0 {
            return Err(TimestampError::ZeroQuantum);
        }

        let start_ns = (timestamp_ns / quantum_ns) * quantum_ns;
        let end_exclusive_ns = start_ns
            .checked_add(quantum_ns)
            .ok_or(TimestampError::BinEndOverflow)?;

        Self::new(start_ns, end_exclusive_ns)
    }

    pub fn is_valid(&self) -> bool {
        self.start_ns < self.end_exclusive_ns
    }

    pub fn contains(&self, timestamp_ns: u64) -> bool {
        self.is_valid() && self.start_ns <= timestamp_ns && timestamp_ns < self.end_exclusive_ns
    }

    /// Compare this interval with another without replacing either interval by
    /// its midpoint or lower-bound timestamp.
    pub fn relation_to(&self, other: &Self) -> Result<TimestampRelation, TimestampError> {
        if !self.is_valid() || !other.is_valid() {
            return Err(TimestampError::InvalidBounds);
        }

        if self.end_exclusive_ns <= other.start_ns {
            Ok(TimestampRelation::Before)
        } else if other.end_exclusive_ns <= self.start_ns {
            Ok(TimestampRelation::After)
        } else {
            Ok(TimestampRelation::Overlapping)
        }
    }
}

/// Sensor availability during an observation interval.
///
/// Refractory/dead time and saturation are not valid negative evidence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorState {
    Active,
    Refractory,
    Saturated,
    MaskedOrUnpowered,
    Reconfiguring,
    Unknown,
}

/// Calibration identity and qualification state for an observation interval.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CalibrationState {
    Qualified { calibration_id: String },
    UnknownOrStale,
}

/// Whether event timestamps can be interpreted within the qualified clock model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClockState {
    Synchronized,
    Uncertain,
}

/// End-to-end transport evidence.
///
/// CompleteThrough must be backed by a source-side watermark proving that the
/// sensor-generation stream is complete through the stated time, together with
/// packet continuity after event generation. A host-side packet counter alone
/// cannot establish analog sensor event-generation completeness.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransportEvidence {
    CompleteThrough {
        source_watermark_ns: u64,
        packet_sequence_contiguous: bool,
    },
    GapDetected {
        expected_packet_sequence: u64,
        received_packet_sequence: u64,
    },
    Unknown,
}

/// A candidate interval over which the estimator would like to use no-event
/// evidence. The interval is half-open: start_ns inclusive, end_ns exclusive.
/// Every state supplied here must describe the entire interval, not only its end.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ObservationWindow {
    pub start_ns: u64,
    pub end_ns: u64,
    pub sensor: SensorState,
    pub calibration: CalibrationState,
    pub clock: ClockState,
    pub transport: TransportEvidence,
    pub delivered_event_count: u64,
}

/// Reasons an interval cannot be treated as an observed no-event interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoEventRejection {
    InvalidInterval,
    SensorRefractory,
    SensorSaturated,
    SensorUnavailable,
    SensorStateUnknown,
    CalibrationUnqualified,
    CalibrationIdentityMissing,
    ClockUncertain,
    TransportGap,
    TransportUnknown,
    PacketSequenceDiscontinuous,
    SourceWatermarkInsufficient,
}

/// Result of evaluating whether a window supplies negative event evidence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoEventAssessment {
    /// No event was delivered, and the source/transport observation interval is
    /// qualified sufficiently to use the absence of events as evidence.
    NegativeEvidence,
    /// The interval is complete, but contains one or more delivered events.
    NotEmpty { delivered_event_count: u64 },
    /// The interval cannot be interpreted as a valid no-event interval.
    Rejected(NoEventRejection),
}

impl ObservationWindow {
    /// Fail-closed assessment of a candidate no-event interval.
    ///
    /// The source watermark must cover the full half-open interval and packet
    /// sequence continuity must be established. If hardware cannot provide
    /// source-side completeness evidence, use the Unknown transport state.
    ///
    /// This checks the supplied contract; it does not authenticate the source,
    /// verify calibration signatures, or attest that hardware telemetry is true.
    /// An independent evidence layer must validate those records before callers
    /// construct a qualified ObservationWindow.
    pub fn assess_no_event(&self) -> NoEventAssessment {
        if self.start_ns >= self.end_ns {
            return NoEventAssessment::Rejected(NoEventRejection::InvalidInterval);
        }

        match self.sensor {
            SensorState::Active => {}
            SensorState::Refractory => {
                return NoEventAssessment::Rejected(NoEventRejection::SensorRefractory);
            }
            SensorState::Saturated => {
                return NoEventAssessment::Rejected(NoEventRejection::SensorSaturated);
            }
            SensorState::MaskedOrUnpowered | SensorState::Reconfiguring => {
                return NoEventAssessment::Rejected(NoEventRejection::SensorUnavailable);
            }
            SensorState::Unknown => {
                return NoEventAssessment::Rejected(NoEventRejection::SensorStateUnknown);
            }
        }

        match &self.calibration {
            CalibrationState::Qualified { calibration_id } => {
                if calibration_id.trim().is_empty() {
                    return NoEventAssessment::Rejected(
                        NoEventRejection::CalibrationIdentityMissing,
                    );
                }
            }
            CalibrationState::UnknownOrStale => {
                return NoEventAssessment::Rejected(NoEventRejection::CalibrationUnqualified);
            }
        }

        if self.clock != ClockState::Synchronized {
            return NoEventAssessment::Rejected(NoEventRejection::ClockUncertain);
        }

        match self.transport {
            TransportEvidence::CompleteThrough {
                source_watermark_ns,
                packet_sequence_contiguous,
            } => {
                if !packet_sequence_contiguous {
                    return NoEventAssessment::Rejected(
                        NoEventRejection::PacketSequenceDiscontinuous,
                    );
                }
                if source_watermark_ns < self.end_ns {
                    return NoEventAssessment::Rejected(
                        NoEventRejection::SourceWatermarkInsufficient,
                    );
                }
            }
            TransportEvidence::GapDetected { .. } => {
                return NoEventAssessment::Rejected(NoEventRejection::TransportGap);
            }
            TransportEvidence::Unknown => {
                return NoEventAssessment::Rejected(NoEventRejection::TransportUnknown);
            }
        }

        if self.delivered_event_count > 0 {
            return NoEventAssessment::NotEmpty {
                delivered_event_count: self.delivered_event_count,
            };
        }

        NoEventAssessment::NegativeEvidence
    }
}

/// Event identity assigned by the sensor/source before packet transport.
///
/// The timestamp is retained as a half-open interval to preserve quantization
/// and clock uncertainty. Source sequence numbers establish event lineage;
/// overlapping timestamp intervals do not establish a precise physical time
/// order and must be propagated as uncertainty by downstream estimators.
///
/// source_event_sequence is global to the source stream. pixel_event_sequence,
/// when present, must be assigned at the source before packet transport; it must
/// never be reconstructed from a possibly incomplete host-side event list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EventRecord {
    pub epoch_id: u64,
    pub source_event_sequence: u64,
    pub pixel_event_sequence: Option<u64>,
    pub timestamp: TimestampBin,
    pub x: u16,
    pub y: u16,
    pub polarity: Polarity,
}

/// Why two events cannot be used as a consecutive threshold-predecessor pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineageError {
    EpochChanged {
        previous_epoch: u64,
        current_epoch: u64,
    },
    PixelChanged {
        previous_x: u16,
        previous_y: u16,
        current_x: u16,
        current_y: u16,
    },
    InvalidTimestampInterval,
    TimestampRegression {
        previous: TimestampBin,
        current: TimestampBin,
    },
    SourceSequenceRegression {
        previous_sequence: u64,
        current_sequence: u64,
    },
    SourceSequenceOverflow,
    PixelSequenceOverflow,
    SourceSequenceGap {
        expected_sequence: u64,
        observed_sequence: u64,
    },
    PixelSequenceGap {
        expected_sequence: u64,
        observed_sequence: u64,
    },
}

/// Validate that current is the next event for the same pixel in the same epoch.
///
/// Source-global sequence numbers may skip because events from other pixels are
/// interleaved. If both records carry source-assigned per-pixel counters, those
/// counters must be consecutive. If either counter is unavailable, the
/// conservative fallback requires global source sequences to be consecutive.
pub fn validate_predecessor(
    previous: &EventRecord,
    current: &EventRecord,
) -> Result<(), LineageError> {
    if previous.epoch_id != current.epoch_id {
        return Err(LineageError::EpochChanged {
            previous_epoch: previous.epoch_id,
            current_epoch: current.epoch_id,
        });
    }

    if previous.x != current.x || previous.y != current.y {
        return Err(LineageError::PixelChanged {
            previous_x: previous.x,
            previous_y: previous.y,
            current_x: current.x,
            current_y: current.y,
        });
    }

    if !previous.timestamp.is_valid() || !current.timestamp.is_valid() {
        return Err(LineageError::InvalidTimestampInterval);
    }

    if previous.timestamp.relation_to(&current.timestamp) == Ok(TimestampRelation::After) {
        return Err(LineageError::TimestampRegression {
            previous: previous.timestamp,
            current: current.timestamp,
        });
    }

    if current.source_event_sequence <= previous.source_event_sequence {
        return Err(LineageError::SourceSequenceRegression {
            previous_sequence: previous.source_event_sequence,
            current_sequence: current.source_event_sequence,
        });
    }

    match (previous.pixel_event_sequence, current.pixel_event_sequence) {
        (Some(previous_sequence), Some(current_sequence)) => {
            let expected_sequence = previous_sequence
                .checked_add(1)
                .ok_or(LineageError::PixelSequenceOverflow)?;
            if current_sequence != expected_sequence {
                return Err(LineageError::PixelSequenceGap {
                    expected_sequence,
                    observed_sequence: current_sequence,
                });
            }
        }
        _ => {
            let expected_sequence = previous
                .source_event_sequence
                .checked_add(1)
                .ok_or(LineageError::SourceSequenceOverflow)?;
            if current.source_event_sequence != expected_sequence {
                return Err(LineageError::SourceSequenceGap {
                    expected_sequence,
                    observed_sequence: current.source_event_sequence,
                });
            }
        }
    }

    Ok(())
}
