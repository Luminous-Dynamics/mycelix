use photonic_observation::{
    CalibrationState, ClockState, EventRecord, IdealThresholds, LineageError,
    NoEventAssessment, NoEventRejection, ObservationWindow, Polarity, SensorState,
    ThresholdClassification, ThresholdError, TimestampBin, TimestampError,
    TransportEvidence, validate_predecessor,
};

fn complete_empty_window() -> ObservationWindow {
    ObservationWindow {
        start_ns: 10,
        end_ns: 20,
        sensor: SensorState::Active,
        calibration: CalibrationState::Qualified {
            calibration_id: "calibration-2026-12-16-A".to_owned(),
        },
        clock: ClockState::Synchronized,
        transport: TransportEvidence::CompleteThrough {
            source_watermark_ns: 20,
            packet_sequence_contiguous: true,
        },
        delivered_event_count: 0,
    }
}

fn event(sequence: u64, timestamp_ns: u64, epoch_id: u64) -> EventRecord {
    EventRecord {
        epoch_id,
        source_event_sequence: sequence,
        timestamp_ns,
        x: 4,
        y: 7,
        polarity: Polarity::On,
    }
}

#[test]
fn complete_active_empty_window_is_negative_evidence() {
    assert_eq!(
        complete_empty_window().assess_no_event(),
        NoEventAssessment::NegativeEvidence
    );
}

#[test]
fn refractory_silence_is_not_negative_evidence() {
    let mut window = complete_empty_window();
    window.sensor = SensorState::Refractory;
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::SensorRefractory)
    );
}

#[test]
fn saturation_is_not_negative_evidence() {
    let mut window = complete_empty_window();
    window.sensor = SensorState::Saturated;
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::SensorSaturated)
    );
}

#[test]
fn masked_or_unpowered_sensor_is_not_negative_evidence() {
    let mut window = complete_empty_window();
    window.sensor = SensorState::MaskedOrUnpowered;
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::SensorUnavailable)
    );
}

#[test]
fn unknown_sensor_state_fails_closed() {
    let mut window = complete_empty_window();
    window.sensor = SensorState::Unknown;
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::SensorStateUnknown)
    );
}

#[test]
fn unknown_or_stale_calibration_fails_closed() {
    let mut window = complete_empty_window();
    window.calibration = CalibrationState::UnknownOrStale;
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::CalibrationUnqualified)
    );
}

#[test]
fn empty_calibration_identity_fails_closed() {
    let mut window = complete_empty_window();
    window.calibration = CalibrationState::Qualified {
        calibration_id: "  ".to_owned(),
    };
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::CalibrationIdentityMissing)
    );
}

#[test]
fn uncertain_clock_fails_closed() {
    let mut window = complete_empty_window();
    window.clock = ClockState::Uncertain;
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::ClockUncertain)
    );
}

#[test]
fn detected_transport_gap_is_not_no_event_evidence() {
    let mut window = complete_empty_window();
    window.transport = TransportEvidence::GapDetected {
        expected_packet_sequence: 12,
        received_packet_sequence: 14,
    };
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::TransportGap)
    );
}

#[test]
fn unknown_transport_completeness_fails_closed() {
    let mut window = complete_empty_window();
    window.transport = TransportEvidence::Unknown;
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::TransportUnknown)
    );
}

#[test]
fn discontinuous_packet_sequence_fails_closed() {
    let mut window = complete_empty_window();
    window.transport = TransportEvidence::CompleteThrough {
        source_watermark_ns: 20,
        packet_sequence_contiguous: false,
    };
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::PacketSequenceDiscontinuous)
    );
}

#[test]
fn source_watermark_must_cover_the_full_window() {
    let mut window = complete_empty_window();
    window.transport = TransportEvidence::CompleteThrough {
        source_watermark_ns: 19,
        packet_sequence_contiguous: true,
    };
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::SourceWatermarkInsufficient)
    );
}

#[test]
fn an_invalid_or_empty_interval_is_rejected() {
    let mut window = complete_empty_window();
    window.end_ns = window.start_ns;
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::Rejected(NoEventRejection::InvalidInterval)
    );
}

#[test]
fn delivered_events_mean_the_window_is_not_empty() {
    let mut window = complete_empty_window();
    window.delivered_event_count = 3;
    assert_eq!(
        window.assess_no_event(),
        NoEventAssessment::NotEmpty {
            delivered_event_count: 3
        }
    );
}

#[test]
fn consecutive_source_events_can_form_a_predecessor_pair() {
    assert_eq!(
        validate_predecessor(&event(8, 100, 2), &event(9, 100, 2)),
        Ok(())
    );
}

#[test]
fn a_missing_source_event_cannot_be_silently_bridged() {
    assert_eq!(
        validate_predecessor(&event(8, 100, 2), &event(10, 120, 2)),
        Err(LineageError::SequenceGap {
            expected_sequence: 9,
            observed_sequence: 10,
        })
    );
}

#[test]
fn a_sensor_restart_starts_a_new_lineage_epoch() {
    assert_eq!(
        validate_predecessor(&event(8, 100, 2), &event(9, 120, 3)),
        Err(LineageError::EpochChanged {
            previous_epoch: 2,
            current_epoch: 3,
        })
    );
}

#[test]
fn timestamp_regression_is_rejected_even_with_contiguous_sequence() {
    assert_eq!(
        validate_predecessor(&event(8, 120, 2), &event(9, 100, 2)),
        Err(LineageError::TimestampRegression {
            previous_timestamp_ns: 120,
            current_timestamp_ns: 100,
        })
    );
}

#[test]
fn asymmetric_ideal_thresholds_classify_on_and_off_separately() {
    let thresholds = IdealThresholds::new(0.2, 0.4).unwrap();
    assert_eq!(
        thresholds.classify_increment(0.2).unwrap(),
        ThresholdClassification::Event(Polarity::On)
    );
    assert_eq!(
        thresholds.classify_increment(-0.4).unwrap(),
        ThresholdClassification::Event(Polarity::Off)
    );
    assert_eq!(
        thresholds.classify_increment(0.1).unwrap(),
        ThresholdClassification::NoCrossing
    );
    assert_eq!(
        thresholds.classify_increment(-0.3).unwrap(),
        ThresholdClassification::NoCrossing
    );
}

#[test]
fn non_positive_or_non_finite_thresholds_are_rejected() {
    assert_eq!(
        IdealThresholds::new(0.0, 0.2),
        Err(ThresholdError::InvalidOnThreshold)
    );
    assert_eq!(
        IdealThresholds::new(0.2, f64::NAN),
        Err(ThresholdError::InvalidOffThreshold)
    );
}

#[test]
fn non_finite_intensity_increment_is_rejected() {
    let thresholds = IdealThresholds::new(0.2, 0.3).unwrap();
    assert_eq!(
        thresholds.classify_increment(f64::INFINITY),
        Err(ThresholdError::NonFiniteIncrement)
    );
}

#[test]
fn quantized_timestamp_is_preserved_as_a_half_open_interval() {
    let bin = TimestampBin::containing(27, 10).unwrap();
    assert_eq!(
        bin,
        TimestampBin {
            start_ns: 20,
            end_exclusive_ns: 30
        }
    );
    assert!(bin.contains(20));
    assert!(bin.contains(27));
    assert!(!bin.contains(30));
}

#[test]
fn zero_timestamp_quantum_is_rejected() {
    assert_eq!(
        TimestampBin::containing(27, 0),
        Err(TimestampError::ZeroQuantum)
    );
}

#[test]
fn timestamp_bin_end_overflow_is_rejected() {
    assert_eq!(
        TimestampBin::containing(u64::MAX, 2),
        Err(TimestampError::BinEndOverflow)
    );
}
