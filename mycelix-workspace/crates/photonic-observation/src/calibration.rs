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
