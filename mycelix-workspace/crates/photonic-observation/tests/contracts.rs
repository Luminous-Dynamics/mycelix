use photonic_observation::{
    AcquisitionContext, CalibrationProfileManifest, CalibrationQualityError,
    CalibrationQualityPolicy, CalibrationState, CalibrationValidationError, ClockState, EventRecord,
    EventRecord, FirstOrderSensorProfile, IdealThresholds, LineageError, LogIntensitySample,
    NoEventAssessment, NoEventRejection, ObservationWindow, PixelCalibrationQuality, Polarity,
    PolarityCalibrationQuality, RateMatchConfig, RateMatchError, RefractoryReferencePolicy,
    SensorDynamicsError, SensorState, ThresholdClassification, ThresholdError, TimestampBin,
    TimestampError, TimestampRelation, TransportEvidence, VirtualEventError, compare_rate_matched,
    simulate_first_order_sensor, time_constant_ns_from_corner_hz, uniform_frame_sample_indices,
    uniform_frame_sample_indices_by_time, validate_calibration_coverage,
    validate_calibration_quality, validate_predecessor, virtual_eventize,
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

fn event(
    source_sequence: u64,
    pixel_sequence: Option<u64>,
    timestamp_ns: u64,
    epoch_id: u64,
) -> EventRecord {
    EventRecord {
        epoch_id,
        source_event_sequence: source_sequence,
        pixel_event_sequence: pixel_sequence,
        timestamp: TimestampBin {
            start_ns: timestamp_ns,
            end_exclusive_ns: timestamp_ns + 1,
        },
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
fn reconfiguring_sensor_is_not_negative_evidence() {
    let mut window = complete_empty_window();
    window.sensor = SensorState::Reconfiguring;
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
fn consecutive_per_pixel_events_allow_interleaved_other_pixels() {
    assert_eq!(
        validate_predecessor(&event(8, Some(4), 100, 2), &event(10, Some(5), 120, 2),),
        Ok(())
    );
}

#[test]
fn a_per_pixel_sequence_gap_cannot_be_silently_bridged() {
    assert_eq!(
        validate_predecessor(&event(8, Some(4), 100, 2), &event(10, Some(6), 120, 2),),
        Err(LineageError::PixelSequenceGap {
            expected_sequence: 5,
            observed_sequence: 6,
        })
    );
}

#[test]
fn absent_pixel_counters_require_global_source_adjacency() {
    assert_eq!(
        validate_predecessor(&event(8, None, 100, 2), &event(10, None, 120, 2),),
        Err(LineageError::SourceSequenceGap {
            expected_sequence: 9,
            observed_sequence: 10,
        })
    );
}

#[test]
fn mixed_pixel_counter_availability_uses_conservative_global_fallback() {
    assert_eq!(
        validate_predecessor(&event(8, Some(4), 100, 2), &event(9, None, 120, 2),),
        Ok(())
    );
}

#[test]
fn events_from_different_pixels_cannot_be_predecessors() {
    let mut next = event(9, Some(5), 120, 2);
    next.x = 5;
    assert_eq!(
        validate_predecessor(&event(8, Some(4), 100, 2), &next),
        Err(LineageError::PixelChanged {
            previous_x: 4,
            previous_y: 7,
            current_x: 5,
            current_y: 7,
        })
    );
}

#[test]
fn a_sensor_restart_starts_a_new_lineage_epoch() {
    assert_eq!(
        validate_predecessor(&event(8, Some(4), 100, 2), &event(9, Some(5), 120, 3),),
        Err(LineageError::EpochChanged {
            previous_epoch: 2,
            current_epoch: 3,
        })
    );
}

#[test]
fn timestamp_regression_is_rejected_even_with_contiguous_sequences() {
    assert_eq!(
        validate_predecessor(&event(8, Some(4), 120, 2), &event(9, Some(5), 100, 2),),
        Err(LineageError::TimestampRegression {
            previous: TimestampBin {
                start_ns: 120,
                end_exclusive_ns: 121,
            },
            current: TimestampBin {
                start_ns: 100,
                end_exclusive_ns: 101,
            },
        })
    );
}

#[test]
fn source_sequence_regression_is_rejected() {
    assert_eq!(
        validate_predecessor(&event(10, Some(4), 100, 2), &event(9, Some(5), 120, 2),),
        Err(LineageError::SourceSequenceRegression {
            previous_sequence: 10,
            current_sequence: 9,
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

fn event_with_interval(
    source_sequence: u64,
    pixel_sequence: Option<u64>,
    timestamp: TimestampBin,
    epoch_id: u64,
) -> EventRecord {
    EventRecord {
        epoch_id,
        source_event_sequence: source_sequence,
        pixel_event_sequence: pixel_sequence,
        timestamp,
        x: 4,
        y: 7,
        polarity: Polarity::On,
    }
}

#[test]
fn overlapping_timestamp_intervals_preserve_uncertainty_but_not_lineage() {
    let previous = event_with_interval(
        8,
        Some(4),
        TimestampBin {
            start_ns: 100,
            end_exclusive_ns: 110,
        },
        2,
    );
    let current = event_with_interval(
        10,
        Some(5),
        TimestampBin {
            start_ns: 105,
            end_exclusive_ns: 115,
        },
        2,
    );

    assert_eq!(
        previous.timestamp.relation_to(&current.timestamp),
        Ok(TimestampRelation::Overlapping)
    );
    assert_eq!(validate_predecessor(&previous, &current), Ok(()));
}

#[test]
fn touching_half_open_timestamp_bins_have_definite_order() {
    let previous = TimestampBin {
        start_ns: 100,
        end_exclusive_ns: 110,
    };
    let current = TimestampBin {
        start_ns: 110,
        end_exclusive_ns: 120,
    };

    assert_eq!(
        previous.relation_to(&current),
        Ok(TimestampRelation::Before)
    );
}

#[test]
fn invalid_event_timestamp_interval_fails_closed() {
    let mut previous = event(8, Some(4), 100, 2);
    previous.timestamp.end_exclusive_ns = previous.timestamp.start_ns;
    let current = event(9, Some(5), 120, 2);

    assert_eq!(
        validate_predecessor(&previous, &current),
        Err(LineageError::InvalidTimestampInterval)
    );
}

#[test]
fn timestamp_interval_constructor_rejects_empty_and_reversed_bounds() {
    assert_eq!(
        TimestampBin::new(10, 10),
        Err(TimestampError::InvalidBounds)
    );
    assert_eq!(
        TimestampBin::new(11, 10),
        Err(TimestampError::InvalidBounds)
    );
    assert_eq!(
        TimestampBin::new(10, 11),
        Ok(TimestampBin {
            start_ns: 10,
            end_exclusive_ns: 11,
        })
    );
}

#[test]
fn virtual_eventization_keeps_absolute_anchor_and_crossing_intervals() {
    let thresholds = IdealThresholds::new(0.2, 0.3).unwrap();
    let trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 1,
            log_intensity: 0.1,
        },
        LogIntensitySample {
            timestamp_ns: 2,
            log_intensity: 0.2,
        },
        LogIntensitySample {
            timestamp_ns: 3,
            log_intensity: 0.1,
        },
        LogIntensitySample {
            timestamp_ns: 4,
            log_intensity: -0.1,
        },
    ];

    let result = virtual_eventize(&trace, thresholds).unwrap();
    assert_eq!(result.anchor.log_intensity, 0.0);
    assert_eq!(
        result.anchor.timestamp,
        TimestampBin {
            start_ns: 0,
            end_exclusive_ns: 1,
        }
    );
    assert_eq!(result.events.len(), 2);
    assert_eq!(result.events[0].polarity, Polarity::On);
    assert_eq!(
        result.events[0].timestamp,
        TimestampBin {
            start_ns: 2,
            end_exclusive_ns: 3,
        }
    );
    assert_eq!(result.events[1].polarity, Polarity::Off);
    assert_eq!(
        result.events[1].timestamp,
        TimestampBin {
            start_ns: 4,
            end_exclusive_ns: 5,
        }
    );
}

#[test]
fn virtual_eventization_rejects_an_empty_trace() {
    assert_eq!(
        virtual_eventize(&[], IdealThresholds::new(0.2, 0.3).unwrap()),
        Err(VirtualEventError::EmptyTrace)
    );
}

#[test]
fn virtual_eventization_rejects_non_finite_source_values() {
    let trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 1,
            log_intensity: f64::NAN,
        },
    ];
    assert_eq!(
        virtual_eventize(&trace, IdealThresholds::new(0.2, 0.3).unwrap()),
        Err(VirtualEventError::NonFiniteLogIntensity { sample_index: 1 })
    );
}

#[test]
fn virtual_eventization_rejects_non_monotonic_source_time() {
    let trace = [
        LogIntensitySample {
            timestamp_ns: 10,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 10,
            log_intensity: 0.2,
        },
    ];
    assert_eq!(
        virtual_eventize(&trace, IdealThresholds::new(0.2, 0.3).unwrap()),
        Err(VirtualEventError::TimestampNotStrictlyIncreasing { sample_index: 1 })
    );
}

#[test]
fn virtual_eventization_rejects_unresolved_multiple_crossings() {
    let trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 10,
            log_intensity: 0.5,
        },
    ];
    assert_eq!(
        virtual_eventize(&trace, IdealThresholds::new(0.2, 0.3).unwrap()),
        Err(VirtualEventError::UnresolvedMultipleCrossings { sample_index: 1 })
    );
}

fn benchmark_trace() -> [LogIntensitySample; 9] {
    [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 1,
            log_intensity: 0.1,
        },
        LogIntensitySample {
            timestamp_ns: 2,
            log_intensity: 0.2,
        },
        LogIntensitySample {
            timestamp_ns: 3,
            log_intensity: 0.15,
        },
        LogIntensitySample {
            timestamp_ns: 4,
            log_intensity: 0.1,
        },
        LogIntensitySample {
            timestamp_ns: 5,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 6,
            log_intensity: -0.05,
        },
        LogIntensitySample {
            timestamp_ns: 7,
            log_intensity: -0.1,
        },
        LogIntensitySample {
            timestamp_ns: 8,
            log_intensity: -0.1,
        },
    ]
}

#[test]
fn uniform_frame_sampler_includes_endpoints_without_duplicate_updates() {
    assert_eq!(uniform_frame_sample_indices(9, 3), Some(vec![0, 4, 8]));
    assert_eq!(uniform_frame_sample_indices(9, 1), Some(vec![0]));
    assert_eq!(uniform_frame_sample_indices(9, 0), None);
    assert_eq!(uniform_frame_sample_indices(2, 3), None);
    assert_eq!(uniform_frame_sample_indices(0, 1), None);
}

#[test]
fn rate_matched_comparison_equalizes_update_count_and_reports_bytes_separately() {
    let comparison = compare_rate_matched(
        &benchmark_trace(),
        IdealThresholds::new(0.2, 0.3).unwrap(),
        RateMatchConfig {
            event_anchor_record_bytes: 8,
            event_record_bytes: 6,
            frame_record_bytes: 4,
        },
    )
    .unwrap();

    assert_eq!(comparison.event_update_count, 3);
    assert_eq!(comparison.frame_update_count, 3);
    assert_eq!(comparison.frame_sample_indices, vec![0, 4, 8]);
    assert_eq!(comparison.eventization.events.len(), 2);
    assert_eq!(comparison.event_encoded_bytes, 20);
    assert_eq!(comparison.frame_encoded_bytes, 12);
    assert_eq!(comparison.source_duration_ns, Some(8));
    assert_eq!(comparison.event_activity_fraction, Some(0.25));
    assert!(comparison.event_rmse.is_finite());
    assert!(comparison.frame_rmse.is_finite());
    assert_eq!(comparison.event_rate_hz, Some(250_000_000.0));
    assert_eq!(comparison.frame_update_rate_hz, Some(250_000_000.0));
}

#[test]
fn rate_matched_comparison_rejects_zero_record_sizes() {
    let trace = benchmark_trace();
    let thresholds = IdealThresholds::new(0.2, 0.3).unwrap();

    assert_eq!(
        compare_rate_matched(
            &trace,
            thresholds,
            RateMatchConfig {
                event_anchor_record_bytes: 0,
                event_record_bytes: 6,
                frame_record_bytes: 4,
            }
        ),
        Err(RateMatchError::ZeroEventAnchorRecordBytes)
    );
    assert_eq!(
        compare_rate_matched(
            &trace,
            thresholds,
            RateMatchConfig {
                event_anchor_record_bytes: 8,
                event_record_bytes: 0,
                frame_record_bytes: 4,
            }
        ),
        Err(RateMatchError::ZeroEventRecordBytes)
    );
    assert_eq!(
        compare_rate_matched(
            &trace,
            thresholds,
            RateMatchConfig {
                event_anchor_record_bytes: 8,
                event_record_bytes: 6,
                frame_record_bytes: 0,
            }
        ),
        Err(RateMatchError::ZeroFrameRecordBytes)
    );
}

#[test]
fn rate_matched_comparison_preserves_undefined_rate_for_single_sample() {
    let trace = [LogIntensitySample {
        timestamp_ns: 42,
        log_intensity: 0.25,
    }];
    let comparison = compare_rate_matched(
        &trace,
        IdealThresholds::new(0.2, 0.3).unwrap(),
        RateMatchConfig {
            event_anchor_record_bytes: 8,
            event_record_bytes: 6,
            frame_record_bytes: 4,
        },
    )
    .unwrap();

    assert_eq!(comparison.event_update_count, 1);
    assert_eq!(comparison.frame_update_count, 1);
    assert_eq!(comparison.source_duration_ns, None);
    assert_eq!(comparison.event_rate_hz, None);
    assert_eq!(comparison.frame_update_rate_hz, None);
    assert_eq!(comparison.event_activity_fraction, None);
}

#[test]
fn rate_matched_comparison_rejects_unresolved_virtual_crossings() {
    let trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 10,
            log_intensity: 0.5,
        },
    ];
    assert_eq!(
        compare_rate_matched(
            &trace,
            IdealThresholds::new(0.2, 0.3).unwrap(),
            RateMatchConfig {
                event_anchor_record_bytes: 8,
                event_record_bytes: 6,
                frame_record_bytes: 4,
            },
        ),
        Err(RateMatchError::Eventization(
            VirtualEventError::UnresolvedMultipleCrossings { sample_index: 1 }
        ))
    );
}

fn qualified_calibration_profile() -> CalibrationProfileManifest {
    CalibrationProfileManifest {
        calibration_id: "cal-7".to_owned(),
        instrument_id: "event-camera-1".to_owned(),
        firmware_profile_id: "fw-12".to_owned(),
        optical_channel_id: "channel-a".to_owned(),
        environment_profile_id: "env-20c".to_owned(),
        calibration_manifest_digest: format!("sha256:{}", "a".repeat(64)),
        standard_capture_digest: format!("sha256:{}", "b".repeat(64)),
        valid_from_ns: 100,
        valid_until_ns: 200,
    }
}

fn acquisition_using_profile() -> AcquisitionContext {
    AcquisitionContext {
        calibration_id: "cal-7".to_owned(),
        instrument_id: "event-camera-1".to_owned(),
        firmware_profile_id: "fw-12".to_owned(),
        optical_channel_id: "channel-a".to_owned(),
        environment_profile_id: "env-20c".to_owned(),
        calibration_manifest_digest: format!("sha256:{}", "a".repeat(64)),
        standard_capture_digest: format!("sha256:{}", "b".repeat(64)),
        start_ns: 120,
        end_ns: 180,
    }
}

#[test]
fn calibration_profile_qualifies_matching_acquisition_interval() {
    assert_eq!(
        validate_calibration_coverage(
            &qualified_calibration_profile(),
            &acquisition_using_profile(),
        ),
        Ok(())
    );
}

#[test]
fn calibration_profile_rejects_instrument_mismatch() {
    let mut acquisition = acquisition_using_profile();
    acquisition.instrument_id = "event-camera-2".to_owned();
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::InstrumentMismatch)
    );
}

#[test]
fn calibration_profile_rejects_firmware_profile_mismatch() {
    let mut acquisition = acquisition_using_profile();
    acquisition.firmware_profile_id = "fw-13".to_owned();
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::FirmwareProfileMismatch)
    );
}

#[test]
fn calibration_profile_rejects_optical_channel_mismatch() {
    let mut acquisition = acquisition_using_profile();
    acquisition.optical_channel_id = "channel-b".to_owned();
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::OpticalChannelMismatch)
    );
}

#[test]
fn calibration_profile_rejects_environment_profile_mismatch() {
    let mut acquisition = acquisition_using_profile();
    acquisition.environment_profile_id = "env-35c".to_owned();
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::EnvironmentProfileMismatch)
    );
}

#[test]
fn calibration_profile_rejects_a_different_calibration_receipt() {
    let mut acquisition = acquisition_using_profile();
    acquisition.calibration_id = "cal-8".to_owned();
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::CalibrationIdentityMismatch)
    );
}

#[test]
fn calibration_profile_rejects_acquisition_before_validity() {
    let mut acquisition = acquisition_using_profile();
    acquisition.start_ns = 99;
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::AcquisitionBeforeCalibrationValidity)
    );
}

#[test]
fn calibration_profile_rejects_acquisition_after_expiry() {
    let mut acquisition = acquisition_using_profile();
    acquisition.end_ns = 201;
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::AcquisitionAfterCalibrationExpiry)
    );
}

#[test]
fn calibration_validity_and_acquisition_intervals_are_half_open() {
    let mut acquisition = acquisition_using_profile();
    acquisition.start_ns = 100;
    acquisition.end_ns = 200;
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Ok(())
    );
    acquisition.end_ns = acquisition.start_ns;
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::InvalidAcquisitionInterval)
    );
}

#[test]
fn calibration_profile_rejects_blank_identity_and_invalid_validity() {
    let mut profile = qualified_calibration_profile();
    profile.optical_channel_id = " ".to_owned();
    assert_eq!(
        validate_calibration_coverage(&profile, &acquisition_using_profile()),
        Err(CalibrationValidationError::EmptyIdentity)
    );

    profile = qualified_calibration_profile();
    profile.valid_until_ns = profile.valid_from_ns;
    assert_eq!(
        validate_calibration_coverage(&profile, &acquisition_using_profile()),
        Err(CalibrationValidationError::InvalidCalibrationValidityInterval)
    );
}

#[test]
fn time_uniform_sampler_uses_timestamps_not_irregular_sample_indices() {
    let trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 1,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 2,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 3,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 90,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 91,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 92,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 93,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 100,
            log_intensity: 0.0,
        },
    ];

    assert_eq!(
        uniform_frame_sample_indices_by_time(&trace, 4),
        Some(vec![0, 3, 4, 8])
    );
    assert_eq!(uniform_frame_sample_indices(9, 4), Some(vec![0, 2, 5, 8]));
}

#[test]
fn time_uniform_sampler_rejects_non_monotonic_timestamps() {
    let trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 5,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 4,
            log_intensity: 0.0,
        },
    ];
    assert_eq!(uniform_frame_sample_indices_by_time(&trace, 2), None);
}

#[test]
fn calibration_profile_rejects_manifest_digest_mismatch() {
    let mut acquisition = acquisition_using_profile();
    acquisition.calibration_manifest_digest = format!("sha256:{}", "c".repeat(64));
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::CalibrationManifestDigestMismatch)
    );
}

#[test]
fn calibration_profile_rejects_standard_capture_digest_mismatch() {
    let mut acquisition = acquisition_using_profile();
    acquisition.standard_capture_digest = format!("sha256:{}", "d".repeat(64));
    assert_eq!(
        validate_calibration_coverage(&qualified_calibration_profile(), &acquisition),
        Err(CalibrationValidationError::StandardCaptureDigestMismatch)
    );
}

#[test]
fn calibration_profile_rejects_malformed_evidence_digest() {
    let mut profile = qualified_calibration_profile();
    profile.standard_capture_digest = "sha256:not-a-digest".to_owned();
    assert_eq!(
        validate_calibration_coverage(&profile, &acquisition_using_profile()),
        Err(CalibrationValidationError::InvalidEvidenceDigest)
    );
}

fn sensor_trace() -> [LogIntensitySample; 6] {
    [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 1,
            log_intensity: 0.2,
        },
        LogIntensitySample {
            timestamp_ns: 2,
            log_intensity: 0.4,
        },
        LogIntensitySample {
            timestamp_ns: 3,
            log_intensity: 0.4,
        },
        LogIntensitySample {
            timestamp_ns: 5,
            log_intensity: 0.4,
        },
        LogIntensitySample {
            timestamp_ns: 6,
            log_intensity: 0.4,
        },
    ]
}

fn ideal_sensor_profile() -> FirstOrderSensorProfile {
    FirstOrderSensorProfile {
        low_pass_time_constant_ns: 0.0,
        refractory_ns: 0,
        refractory_reference_policy: RefractoryReferencePolicy::HoldUntilRefractoryEnds,
    }
}

#[test]
fn zero_dynamics_profile_matches_ideal_threshold_events() {
    let trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 1,
            log_intensity: 0.2,
        },
        LogIntensitySample {
            timestamp_ns: 2,
            log_intensity: 0.1,
        },
        LogIntensitySample {
            timestamp_ns: 3,
            log_intensity: 0.0,
        },
    ];
    let result = simulate_first_order_sensor(
        &trace,
        IdealThresholds::new(0.2, 0.2).unwrap(),
        ideal_sensor_profile(),
    )
    .unwrap();

    assert_eq!(result.events.len(), 2);
    assert_eq!(result.events[0].polarity, Polarity::On);
    assert_eq!(result.events[0].source_sample_index, 1);
    assert_eq!(result.events[1].polarity, Polarity::Off);
    assert_eq!(result.events[1].source_sample_index, 3);
    assert_eq!(result.refractory_blocked_crossings, 0);
}

#[test]
fn first_order_low_pass_delays_threshold_crossing() {
    let trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 1,
            log_intensity: 0.2,
        },
        LogIntensitySample {
            timestamp_ns: 2,
            log_intensity: 0.2,
        },
        LogIntensitySample {
            timestamp_ns: 3,
            log_intensity: 0.2,
        },
    ];
    let result = simulate_first_order_sensor(
        &trace,
        IdealThresholds::new(0.1, 0.1).unwrap(),
        FirstOrderSensorProfile {
            low_pass_time_constant_ns: 2.0,
            refractory_ns: 0,
            refractory_reference_policy: RefractoryReferencePolicy::HoldUntilRefractoryEnds,
        },
    )
    .unwrap();

    assert_eq!(result.events.len(), 1);
    assert_eq!(result.events[0].source_sample_index, 2);
    assert!(result.filtered_samples[1].log_intensity < 0.1);
    assert!(result.filtered_samples[2].log_intensity >= 0.1);
}

#[test]
fn hold_reference_policy_defers_a_refractory_crossing_until_release() {
    let result = simulate_first_order_sensor(
        &sensor_trace(),
        IdealThresholds::new(0.2, 0.2).unwrap(),
        FirstOrderSensorProfile {
            low_pass_time_constant_ns: 0.0,
            refractory_ns: 5,
            refractory_reference_policy: RefractoryReferencePolicy::HoldUntilRefractoryEnds,
        },
    )
    .unwrap();

    assert_eq!(result.events.len(), 2);
    assert_eq!(result.refractory_blocked_crossings, 1);
    assert_eq!(
        result.events[1].timestamp,
        TimestampBin {
            start_ns: 6,
            end_exclusive_ns: 7,
        }
    );
}

#[test]
fn tracking_reference_policy_discards_contrast_during_refractory() {
    let result = simulate_first_order_sensor(
        &sensor_trace(),
        IdealThresholds::new(0.2, 0.2).unwrap(),
        FirstOrderSensorProfile {
            low_pass_time_constant_ns: 0.0,
            refractory_ns: 5,
            refractory_reference_policy:
                RefractoryReferencePolicy::TrackFilteredSignalDuringRefractory,
        },
    )
    .unwrap();

    assert_eq!(result.events.len(), 1);
    assert_eq!(result.refractory_blocked_crossings, 1);
}

#[test]
fn first_order_sensor_rejects_invalid_time_constant_and_bad_trace_time() {
    let trace = sensor_trace();
    let mut profile = ideal_sensor_profile();
    profile.low_pass_time_constant_ns = f64::NAN;
    assert_eq!(
        simulate_first_order_sensor(&trace, IdealThresholds::new(0.2, 0.2).unwrap(), profile),
        Err(SensorDynamicsError::InvalidLowPassTimeConstant)
    );

    let bad_trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.2,
        },
    ];
    assert_eq!(
        simulate_first_order_sensor(
            &bad_trace,
            IdealThresholds::new(0.2, 0.2).unwrap(),
            ideal_sensor_profile()
        ),
        Err(SensorDynamicsError::TimestampNotStrictlyIncreasing { sample_index: 1 })
    );
}

#[test]
fn first_order_sensor_rejects_under_sampled_multiple_threshold_crossings() {
    let trace = [
        LogIntensitySample {
            timestamp_ns: 0,
            log_intensity: 0.0,
        },
        LogIntensitySample {
            timestamp_ns: 1,
            log_intensity: 0.5,
        },
    ];
    assert_eq!(
        simulate_first_order_sensor(
            &trace,
            IdealThresholds::new(0.2, 0.3).unwrap(),
            ideal_sensor_profile()
        ),
        Err(SensorDynamicsError::UnresolvedMultipleCrossings { sample_index: 1 })
    );
}

#[test]
fn single_pole_corner_frequency_conversion_is_explicit() {
    let tau_ns = time_constant_ns_from_corner_hz(1_000.0).unwrap();
    assert!((tau_ns - 159_154.943_091_895_35).abs() < 1e-6);
    assert_eq!(
        time_constant_ns_from_corner_hz(0.0),
        Err(SensorDynamicsError::InvalidCornerFrequency)
    );
    assert_eq!(
        time_constant_ns_from_corner_hz(f64::INFINITY),
        Err(SensorDynamicsError::InvalidCornerFrequency)
    );
}

fn polarity_quality(samples: u32, residual: f64, coverage: f64) -> PolarityCalibrationQuality {
    PolarityCalibrationQuality {
        sample_count: samples,
        max_abs_normalized_residual: residual,
        empirical_interval_coverage: coverage,
    }
}

fn pixel_quality(x: u16, y: u16) -> PixelCalibrationQuality {
    PixelCalibrationQuality {
        x,
        y,
        on: polarity_quality(100, 1.2, 0.95),
        off: polarity_quality(100, 1.1, 0.94),
    }
}

fn calibration_quality_policy() -> CalibrationQualityPolicy {
    CalibrationQualityPolicy {
        minimum_samples_per_polarity: 50,
        maximum_abs_normalized_residual: 2.0,
        minimum_empirical_interval_coverage: 0.90,
    }
}

#[test]
fn calibration_quality_accepts_complete_roi_with_independent_on_off_checks() {
    assert_eq!(
        validate_calibration_quality(
            &[(0, 0), (1, 0)],
            &[pixel_quality(0, 0), pixel_quality(1, 0)],
            calibration_quality_policy(),
        ),
        Ok(())
    );
}

#[test]
fn calibration_quality_rejects_one_missing_pixel() {
    assert_eq!(
        validate_calibration_quality(
            &[(0, 0), (1, 0)],
            &[pixel_quality(0, 0)],
            calibration_quality_policy(),
        ),
        Err(CalibrationQualityError::MissingPixel { x: 1, y: 0 })
    );
}

#[test]
fn calibration_quality_rejects_duplicate_pixel_records() {
    assert_eq!(
        validate_calibration_quality(
            &[(0, 0)],
            &[pixel_quality(0, 0), pixel_quality(0, 0)],
            calibration_quality_policy(),
        ),
        Err(CalibrationQualityError::DuplicatePixel { x: 0, y: 0 })
    );
}

#[test]
fn calibration_quality_rejects_unexpected_pixel_records() {
    assert_eq!(
        validate_calibration_quality(
            &[(0, 0)],
            &[pixel_quality(1, 0)],
            calibration_quality_policy(),
        ),
        Err(CalibrationQualityError::UnexpectedPixel { x: 1, y: 0 })
    );
}

#[test]
fn calibration_quality_rejects_duplicate_expected_pixels() {
    assert_eq!(
        validate_calibration_quality(
            &[(0, 0), (0, 0)],
            &[pixel_quality(0, 0)],
            calibration_quality_policy(),
        ),
        Err(CalibrationQualityError::DuplicateExpectedPixel { x: 0, y: 0 })
    );
}

#[test]
fn calibration_quality_rejects_insufficient_on_or_off_samples() {
    let mut metrics = pixel_quality(0, 0);
    metrics.on.sample_count = 49;
    assert_eq!(
        validate_calibration_quality(&[(0, 0)], &[metrics], calibration_quality_policy()),
        Err(CalibrationQualityError::InsufficientOnSamples { x: 0, y: 0 })
    );

    metrics = pixel_quality(0, 0);
    metrics.off.sample_count = 49;
    assert_eq!(
        validate_calibration_quality(&[(0, 0)], &[metrics], calibration_quality_policy()),
        Err(CalibrationQualityError::InsufficientOffSamples { x: 0, y: 0 })
    );
}

#[test]
fn calibration_quality_rejects_polarity_specific_residual_outliers() {
    let mut metrics = pixel_quality(0, 0);
    metrics.on.max_abs_normalized_residual = 2.01;
    assert_eq!(
        validate_calibration_quality(&[(0, 0)], &[metrics], calibration_quality_policy()),
        Err(CalibrationQualityError::OnResidualOutOfEnvelope { x: 0, y: 0 })
    );

    metrics = pixel_quality(0, 0);
    metrics.off.max_abs_normalized_residual = 2.01;
    assert_eq!(
        validate_calibration_quality(&[(0, 0)], &[metrics], calibration_quality_policy()),
        Err(CalibrationQualityError::OffResidualOutOfEnvelope { x: 0, y: 0 })
    );
}

#[test]
fn calibration_quality_rejects_undercoverage_for_each_polarity() {
    let mut metrics = pixel_quality(0, 0);
    metrics.on.empirical_interval_coverage = 0.89;
    assert_eq!(
        validate_calibration_quality(&[(0, 0)], &[metrics], calibration_quality_policy()),
        Err(CalibrationQualityError::OnCoverageBelowMinimum { x: 0, y: 0 })
    );

    metrics = pixel_quality(0, 0);
    metrics.off.empirical_interval_coverage = 0.89;
    assert_eq!(
        validate_calibration_quality(&[(0, 0)], &[metrics], calibration_quality_policy()),
        Err(CalibrationQualityError::OffCoverageBelowMinimum { x: 0, y: 0 })
    );
}

#[test]
fn calibration_quality_rejects_non_finite_residual_or_coverage() {
    let mut metrics = pixel_quality(0, 0);
    metrics.on.max_abs_normalized_residual = f64::NAN;
    assert_eq!(
        validate_calibration_quality(&[(0, 0)], &[metrics], calibration_quality_policy()),
        Err(CalibrationQualityError::InvalidOnResidual { x: 0, y: 0 })
    );

    metrics = pixel_quality(0, 0);
    metrics.off.empirical_interval_coverage = f64::NAN;
    assert_eq!(
        validate_calibration_quality(&[(0, 0)], &[metrics], calibration_quality_policy()),
        Err(CalibrationQualityError::InvalidOffCoverage { x: 0, y: 0 })
    );
}

#[test]
fn calibration_quality_rejects_empty_roi_and_invalid_policy() {
    assert_eq!(
        validate_calibration_quality(&[], &[], calibration_quality_policy()),
        Err(CalibrationQualityError::EmptyExpectedRegion)
    );

    let invalid_policy = CalibrationQualityPolicy {
        minimum_samples_per_polarity: 0,
        maximum_abs_normalized_residual: 2.0,
        minimum_empirical_interval_coverage: 0.90,
    };
    assert_eq!(
        validate_calibration_quality(&[(0, 0)], &[pixel_quality(0, 0)], invalid_policy),
        Err(CalibrationQualityError::InvalidPolicy)
    );
}
