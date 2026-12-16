// Copyright (C) 2026 Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Deterministic calibration-to-acquisition profile and validity checks.
//!
//! This module checks identity binding and temporal coverage of a calibration
//! manifest before an observation window is treated as calibrated. It does not
//! authenticate signatures, validate the calibration standard, assess residuals,
//! prove the physical validity of the calibration, or determine its freshness
//! policy. Callers must first verify the calibration receipt and profile through
//! the independent evidence-custody layer.

/// Calibration manifest whose authenticity has already been verified externally.
///
/// The validity interval is half-open: valid_from_ns is included and
/// valid_until_ns is excluded. The profile identity is intentionally explicit:
/// a calibration for one instrument, firmware, optical channel or environmental
/// regime must not be silently reused for another.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CalibrationProfileManifest {
    pub calibration_id: String,
    pub instrument_id: String,
    pub firmware_profile_id: String,
    pub optical_channel_id: String,
    pub environment_profile_id: String,
    /// SHA-256 of the canonical calibration profile/threshold payload.
    pub calibration_manifest_digest: String,
    /// SHA-256 of the raw independent-standard calibration capture.
    pub standard_capture_digest: String,
    pub valid_from_ns: u64,
    pub valid_until_ns: u64,
}

/// Identity and time interval for one physical acquisition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AcquisitionContext {
    pub calibration_id: String,
    pub instrument_id: String,
    pub firmware_profile_id: String,
    pub optical_channel_id: String,
    pub environment_profile_id: String,
    /// Digest of the calibration manifest bound to this acquisition.
    pub calibration_manifest_digest: String,
    /// Digest of the independent-standard capture supporting the calibration.
    pub standard_capture_digest: String,
    pub start_ns: u64,
    pub end_ns: u64,
}

/// Why a calibration profile cannot qualify an acquisition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationValidationError {
    EmptyIdentity,
    InvalidCalibrationValidityInterval,
    InvalidAcquisitionInterval,
    CalibrationIdentityMismatch,
    InstrumentMismatch,
    FirmwareProfileMismatch,
    OpticalChannelMismatch,
    EnvironmentProfileMismatch,
    InvalidEvidenceDigest,
    CalibrationManifestDigestMismatch,
    StandardCaptureDigestMismatch,
    AcquisitionBeforeCalibrationValidity,
    AcquisitionAfterCalibrationExpiry,
}

fn is_sha256_digest(value: &str) -> bool {
    let Some(hex) = value.strip_prefix("sha256:") else {
        return false;
    };
    hex.len() == 64 && hex.bytes().all(|byte| byte.is_ascii_hexdigit())
}

/// Validate that the supplied calibration manifest matches and covers a full
/// half-open acquisition interval.
///
/// This is a metadata/contract check only. A successful result means that the
/// supplied identifiers and validity bounds are internally consistent. It does
/// not prove that the calibration standard or sensor telemetry is genuine.
pub fn validate_calibration_coverage(
    profile: &CalibrationProfileManifest,
    acquisition: &AcquisitionContext,
) -> Result<(), CalibrationValidationError> {
    let identities = [
        profile.calibration_id.as_str(),
        profile.instrument_id.as_str(),
        profile.firmware_profile_id.as_str(),
        profile.optical_channel_id.as_str(),
        profile.environment_profile_id.as_str(),
        profile.calibration_manifest_digest.as_str(),
        profile.standard_capture_digest.as_str(),
        acquisition.calibration_id.as_str(),
        acquisition.instrument_id.as_str(),
        acquisition.firmware_profile_id.as_str(),
        acquisition.optical_channel_id.as_str(),
        acquisition.environment_profile_id.as_str(),
        acquisition.calibration_manifest_digest.as_str(),
        acquisition.standard_capture_digest.as_str(),
    ];
    if identities.iter().any(|identity| identity.trim().is_empty()) {
        return Err(CalibrationValidationError::EmptyIdentity);
    }

    if profile.valid_from_ns >= profile.valid_until_ns {
        return Err(CalibrationValidationError::InvalidCalibrationValidityInterval);
    }
    if acquisition.start_ns >= acquisition.end_ns {
        return Err(CalibrationValidationError::InvalidAcquisitionInterval);
    }

    if profile.calibration_id != acquisition.calibration_id {
        return Err(CalibrationValidationError::CalibrationIdentityMismatch);
    }
    if profile.instrument_id != acquisition.instrument_id {
        return Err(CalibrationValidationError::InstrumentMismatch);
    }
    if profile.firmware_profile_id != acquisition.firmware_profile_id {
        return Err(CalibrationValidationError::FirmwareProfileMismatch);
    }
    if profile.optical_channel_id != acquisition.optical_channel_id {
        return Err(CalibrationValidationError::OpticalChannelMismatch);
    }
    if profile.environment_profile_id != acquisition.environment_profile_id {
        return Err(CalibrationValidationError::EnvironmentProfileMismatch);
    }

    if !is_sha256_digest(&profile.calibration_manifest_digest)
        || !is_sha256_digest(&profile.standard_capture_digest)
        || !is_sha256_digest(&acquisition.calibration_manifest_digest)
        || !is_sha256_digest(&acquisition.standard_capture_digest)
    {
        return Err(CalibrationValidationError::InvalidEvidenceDigest);
    }

    if profile.calibration_manifest_digest != acquisition.calibration_manifest_digest {
        return Err(CalibrationValidationError::CalibrationManifestDigestMismatch);
    }
    if profile.standard_capture_digest != acquisition.standard_capture_digest {
        return Err(CalibrationValidationError::StandardCaptureDigestMismatch);
    }

    if acquisition.start_ns < profile.valid_from_ns {
        return Err(CalibrationValidationError::AcquisitionBeforeCalibrationValidity);
    }
    if acquisition.end_ns > profile.valid_until_ns {
        return Err(CalibrationValidationError::AcquisitionAfterCalibrationExpiry);
    }

    Ok(())
}


/// Held-out calibration quality for one event polarity at one pixel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PolarityCalibrationQuality {
    /// Number of independent held-out standard observations for this polarity.
    pub sample_count: u32,
    /// Maximum absolute residual normalized by the declared predictive uncertainty.
    pub max_abs_normalized_residual: f64,
    /// Empirical fraction of held-out observations inside their declared intervals.
    pub empirical_interval_coverage: f64,
}

/// Separate ON/OFF calibration quality for one pixel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PixelCalibrationQuality {
    pub x: u16,
    pub y: u16,
    pub on: PolarityCalibrationQuality,
    pub off: PolarityCalibrationQuality,
}

/// Non-compensatory per-pixel calibration acceptance limits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CalibrationQualityPolicy {
    pub minimum_samples_per_polarity: u32,
    pub maximum_abs_normalized_residual: f64,
    pub minimum_empirical_interval_coverage: f64,
}

/// Why held-out calibration quality is insufficient for a requested pixel region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationQualityError {
    EmptyExpectedRegion,
    InvalidPolicy,
    DuplicateExpectedPixel { x: u16, y: u16 },
    DuplicatePixel { x: u16, y: u16 },
    UnexpectedPixel { x: u16, y: u16 },
    MissingPixel { x: u16, y: u16 },
    InsufficientOnSamples { x: u16, y: u16 },
    InsufficientOffSamples { x: u16, y: u16 },
    InvalidOnResidual { x: u16, y: u16 },
    InvalidOffResidual { x: u16, y: u16 },
    OnResidualOutOfEnvelope { x: u16, y: u16 },
    OffResidualOutOfEnvelope { x: u16, y: u16 },
    InvalidOnCoverage { x: u16, y: u16 },
    InvalidOffCoverage { x: u16, y: u16 },
    OnCoverageBelowMinimum { x: u16, y: u16 },
    OffCoverageBelowMinimum { x: u16, y: u16 },
}

/// Validate held-out calibration quality for every requested pixel and polarity.
///
/// The expected pixel set must match the supplied quality records exactly:
/// missing, duplicate and unexpected pixels are rejected. ON and OFF sample
/// counts, residuals and empirical interval coverage are checked independently
/// for every pixel. No spatial mean or aggregate score can compensate for one
/// failing pixel or polarity.
///
/// This function validates caller-supplied metrics only. It does not compute
/// residuals, construct prediction intervals, authenticate the held-out capture
/// or verify the calibration receipt. Those operations belong to the
/// independent evidence and measurement pipeline.
pub fn validate_calibration_quality(
    expected_pixels: &[(u16, u16)],
    pixel_quality: &[PixelCalibrationQuality],
    policy: CalibrationQualityPolicy,
) -> Result<(), CalibrationQualityError> {
    use std::collections::{BTreeMap, BTreeSet};

    if expected_pixels.is_empty() {
        return Err(CalibrationQualityError::EmptyExpectedRegion);
    }
    if policy.minimum_samples_per_polarity == 0
        || !policy.maximum_abs_normalized_residual.is_finite()
        || policy.maximum_abs_normalized_residual <= 0.0
        || !policy.minimum_empirical_interval_coverage.is_finite()
        || policy.minimum_empirical_interval_coverage <= 0.0
        || policy.minimum_empirical_interval_coverage > 1.0
    {
        return Err(CalibrationQualityError::InvalidPolicy);
    }

    let mut expected = BTreeSet::new();
    for &(x, y) in expected_pixels {
        if !expected.insert((x, y)) {
            return Err(CalibrationQualityError::DuplicateExpectedPixel { x, y });
        }
    }

    let mut observed = BTreeMap::new();
    for quality in pixel_quality {
        let pixel = (quality.x, quality.y);
        if observed.insert(pixel, quality).is_some() {
            return Err(CalibrationQualityError::DuplicatePixel {
                x: quality.x,
                y: quality.y,
            });
        }
    }

    for &(x, y) in observed.keys() {
        if !expected.contains(&(x, y)) {
            return Err(CalibrationQualityError::UnexpectedPixel { x, y });
        }
    }
    for &(x, y) in &expected {
        if !observed.contains_key(&(x, y)) {
            return Err(CalibrationQualityError::MissingPixel { x, y });
        }
    }

    // Evaluate in coordinate order so the first failure is stable even if the
    // caller serializes the quality records in a different order.
    for &(x, y) in &expected {
        let Some(quality) = observed.get(&(x, y)) else {
            return Err(CalibrationQualityError::MissingPixel { x, y });
        };

        if quality.on.sample_count < policy.minimum_samples_per_polarity {
            return Err(CalibrationQualityError::InsufficientOnSamples { x, y });
        }
        if quality.off.sample_count < policy.minimum_samples_per_polarity {
            return Err(CalibrationQualityError::InsufficientOffSamples { x, y });
        }

        if !quality.on.max_abs_normalized_residual.is_finite()
            || quality.on.max_abs_normalized_residual < 0.0
        {
            return Err(CalibrationQualityError::InvalidOnResidual { x, y });
        }
        if !quality.off.max_abs_normalized_residual.is_finite()
            || quality.off.max_abs_normalized_residual < 0.0
        {
            return Err(CalibrationQualityError::InvalidOffResidual { x, y });
        }
        if quality.on.max_abs_normalized_residual > policy.maximum_abs_normalized_residual {
            return Err(CalibrationQualityError::OnResidualOutOfEnvelope { x, y });
        }
        if quality.off.max_abs_normalized_residual > policy.maximum_abs_normalized_residual {
            return Err(CalibrationQualityError::OffResidualOutOfEnvelope { x, y });
        }

        if !quality.on.empirical_interval_coverage.is_finite()
            || !(0.0..=1.0).contains(&quality.on.empirical_interval_coverage)
        {
            return Err(CalibrationQualityError::InvalidOnCoverage { x, y });
        }
        if !quality.off.empirical_interval_coverage.is_finite()
            || !(0.0..=1.0).contains(&quality.off.empirical_interval_coverage)
        {
            return Err(CalibrationQualityError::InvalidOffCoverage { x, y });
        }
        if quality.on.empirical_interval_coverage < policy.minimum_empirical_interval_coverage {
            return Err(CalibrationQualityError::OnCoverageBelowMinimum { x, y });
        }
        if quality.off.empirical_interval_coverage < policy.minimum_empirical_interval_coverage {
            return Err(CalibrationQualityError::OffCoverageBelowMinimum { x, y });
        }
    }

    Ok(())
}
