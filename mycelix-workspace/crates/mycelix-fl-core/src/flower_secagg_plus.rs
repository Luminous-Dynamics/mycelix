// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Canonical configuration for the pinned Flower SecAgg+ adapter boundary.
//!
//! This module does not implement secure aggregation. It defines the exact
//! protocol parameters which Mycelix authorizes and binds into a submission
//! manifest. The Python adapter must pass these values to Flower unchanged
//! after the documented fixed-point projections.
//!
//! Proportion-based num_shares and reconstruction_threshold are intentionally
//! excluded. Mycelix uses absolute counts so the selected cohort, share count,
//! and reconstruction threshold are explicit and independently reviewable.
//! A deployment must call validate_for_cohort before starting a round and must
//! still treat runtime dropout below the reconstruction threshold as an
//! aborted round.
//!
//! max_weight and clipping_range are stored as integer micro-units. Their
//! conversion to Flower's floating-point API is deterministic:
//! micro_units as f64 / 1_000_000.0. The exact integer inputs, not a JSON
//! float rendering, are committed by canonical_digest.

use serde::{Deserialize, Serialize};
use sha2::{Digest as ShaDigest, Sha256};
use thiserror::Error;

/// Canonical encoding schema for Flower SecAgg+ configuration.
pub const FLOWER_CONFIG_SCHEMA_VERSION: u16 = 1;

/// Fixed-point scale for Flower max_weight and clipping_range.
pub const FLOWER_DECIMAL_SCALE: u64 = 1_000_000;

/// Maximum integer exactly representable by an IEEE-754 binary64 value.
const MAX_EXACT_F64_INTEGER: u64 = 1_u64 << 53;

/// Domain separator for Flower SecAgg+ configuration commitments.
const FLOWER_CONFIG_DOMAIN_SEPARATOR: &[u8] = b"mycelix.fl.flower-secagg-plus-config.v1\0";

/// Exact, versioned configuration for Flower 1.46.0 SecAgg+.
///
/// The Rust representation is the source of truth for the numeric settings
/// passed to SecAggPlusWorkflow. The backend_config_digest in
/// GradientSubmissionManifest must equal canonical_digest() for this value.
///
/// This type intentionally stores absolute integer share counts and fixed-
/// point decimal values. It does not accept Python-style floating proportions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct FlowerSecAggPlusConfig {
    /// Number of shares into which each participant's private key is split.
    pub num_shares: u32,
    /// Minimum number of shares required for reconstruction.
    pub reconstruction_threshold: u32,
    /// Maximum example weight, represented in micro-units.
    pub max_weight_micros: u64,
    /// Model-update clipping range, represented in micro-units.
    pub clipping_range_micros: u64,
    /// Flower quantization range.
    pub quantization_range: u64,
    /// Flower modular arithmetic range.
    pub modulus_range: u64,
    /// Protocol timeout in milliseconds; None means no Flower timeout.
    pub timeout_ms: Option<u64>,
}

/// Validation failures for a Flower SecAgg+ configuration.
#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum FlowerConfigError {
    /// At least one key share must be configured.
    #[error("num_shares must be greater than zero")]
    ZeroNumShares,
    /// Flower 1.46.0 rejects reconstruction thresholds below two.
    #[error("reconstruction_threshold must be at least two for Flower 1.46.0")]
    ReconstructionThresholdBelowMinimum,
    /// The reconstruction threshold cannot exceed the number of shares.
    #[error("reconstruction_threshold must not exceed num_shares")]
    ThresholdExceedsShares,
    /// A required numeric parameter is zero.
    #[error("{field} must be greater than zero")]
    ZeroValue {
        /// Name of the invalid field.
        field: &'static str,
    },
    /// Fixed-point value cannot be projected exactly through binary64.
    #[error("{field} exceeds the exact binary64 integer range")]
    FloatProjectionOutOfRange {
        /// Name of the invalid field.
        field: &'static str,
    },
    /// A timeout was explicitly set to zero.
    #[error("timeout_ms must be greater than zero when present")]
    ZeroTimeout,
    /// The selected cohort is smaller than the configured share count.
    #[error("cohort size {cohort_size} is smaller than num_shares {num_shares}")]
    CohortTooSmall {
        /// Selected cohort size.
        cohort_size: u32,
        /// Required share count.
        num_shares: u32,
    },
    /// A round cannot start with an empty cohort.
    #[error("cohort_size must be greater than zero")]
    EmptyCohort,
}

impl FlowerSecAggPlusConfig {
    /// Validate the static configuration independent of the selected cohort.
    pub fn validate(&self) -> Result<(), FlowerConfigError> {
        if self.num_shares == 0 {
            return Err(FlowerConfigError::ZeroNumShares);
        }

        if self.reconstruction_threshold < 2 {
            return Err(FlowerConfigError::ReconstructionThresholdBelowMinimum);
        }

        if self.reconstruction_threshold > self.num_shares {
            return Err(FlowerConfigError::ThresholdExceedsShares);
        }

        for (field, value) in [
            ("max_weight_micros", self.max_weight_micros),
            ("clipping_range_micros", self.clipping_range_micros),
            ("quantization_range", self.quantization_range),
            ("modulus_range", self.modulus_range),
        ] {
            if value == 0 {
                return Err(FlowerConfigError::ZeroValue { field });
            }
        }

        for (field, value) in [
            ("max_weight_micros", self.max_weight_micros),
            ("clipping_range_micros", self.clipping_range_micros),
        ] {
            if value > MAX_EXACT_F64_INTEGER {
                return Err(FlowerConfigError::FloatProjectionOutOfRange { field });
            }
        }

        if let Some(timeout_ms) = self.timeout_ms {
            if timeout_ms == 0 {
                return Err(FlowerConfigError::ZeroTimeout);
            }

            if timeout_ms > MAX_EXACT_F64_INTEGER {
                return Err(FlowerConfigError::FloatProjectionOutOfRange {
                    field: "timeout_ms",
                });
            }
        }

        Ok(())
    }

    /// Validate the configuration against the cohort selected for this round.
    ///
    /// This check must run after admission and before starting Flower. Dropout
    /// can still reduce the active cohort during the protocol; Flower must
    /// abort if it cannot meet the configured reconstruction threshold.
    pub fn validate_for_cohort(&self, cohort_size: u32) -> Result<(), FlowerConfigError> {
        self.validate()?;

        if cohort_size == 0 {
            return Err(FlowerConfigError::EmptyCohort);
        }

        if cohort_size < self.num_shares {
            return Err(FlowerConfigError::CohortTooSmall {
                cohort_size,
                num_shares: self.num_shares,
            });
        }

        Ok(())
    }

    /// Project max_weight_micros into Flower's binary64 API argument.
    pub fn flower_max_weight(&self) -> f64 {
        self.max_weight_micros as f64 / FLOWER_DECIMAL_SCALE as f64
    }

    /// Project clipping_range_micros into Flower's binary64 API argument.
    pub fn flower_clipping_range(&self) -> f64 {
        self.clipping_range_micros as f64 / FLOWER_DECIMAL_SCALE as f64
    }

    /// Project an optional millisecond timeout into Flower's seconds argument.
    pub fn flower_timeout_seconds(&self) -> Option<f64> {
        self.timeout_ms
            .map(|timeout_ms| timeout_ms as f64 / 1_000.0)
    }

    /// Encode the exact protocol settings using canonical big-endian fields.
    ///
    /// Field order:
    ///
    /// 1. Domain separator.
    /// 2. Schema version (u16).
    /// 3. num_shares (u32).
    /// 4. reconstruction_threshold (u32).
    /// 5. max_weight_micros, clipping_range_micros, quantization_range, and
    ///    modulus_range (u64 each).
    /// 6. Timeout marker (u8), followed by timeout milliseconds (u64) only
    ///    when the marker is one.
    pub fn canonical_bytes(&self) -> Result<Vec<u8>, FlowerConfigError> {
        self.validate()?;

        let mut encoded = Vec::with_capacity(96);
        encoded.extend_from_slice(FLOWER_CONFIG_DOMAIN_SEPARATOR);
        encoded.extend_from_slice(&FLOWER_CONFIG_SCHEMA_VERSION.to_be_bytes());
        encoded.extend_from_slice(&self.num_shares.to_be_bytes());
        encoded.extend_from_slice(&self.reconstruction_threshold.to_be_bytes());
        encoded.extend_from_slice(&self.max_weight_micros.to_be_bytes());
        encoded.extend_from_slice(&self.clipping_range_micros.to_be_bytes());
        encoded.extend_from_slice(&self.quantization_range.to_be_bytes());
        encoded.extend_from_slice(&self.modulus_range.to_be_bytes());

        match self.timeout_ms {
            Some(timeout_ms) => {
                encoded.push(1);
                encoded.extend_from_slice(&timeout_ms.to_be_bytes());
            }
            None => encoded.push(0),
        }

        Ok(encoded)
    }

    /// SHA-256 digest of the canonical, domain-separated configuration.
    pub fn canonical_digest(&self) -> Result<[u8; 32], FlowerConfigError> {
        let encoded = self.canonical_bytes()?;
        let digest = Sha256::digest(encoded);
        Ok(digest.into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reference_config() -> FlowerSecAggPlusConfig {
        FlowerSecAggPlusConfig {
            num_shares: 3,
            reconstruction_threshold: 2,
            max_weight_micros: 9_000_000_000,
            clipping_range_micros: 8_000_000,
            quantization_range: 4_194_304,
            modulus_range: 4_294_967_296,
            timeout_ms: Some(120_000),
        }
    }

    #[test]
    fn reference_configuration_passes_validation() {
        assert!(reference_config().validate().is_ok());
        assert!(reference_config().validate_for_cohort(5).is_ok());
    }

    #[test]
    fn canonical_configuration_matches_golden_vector() {
        let digest = reference_config().canonical_digest().unwrap();
        let hex = digest
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect::<String>();

        assert_eq!(
            hex,
            "a401d3d5c1e62a743eb5e0daf6289b1f2a897d6dbc4428911d4c1888a4f055aa"
        );
    }

    #[test]
    fn every_protocol_parameter_changes_the_configuration_digest() {
        let original = reference_config();
        let original_digest = original.canonical_digest().unwrap();

        let mut changed = original;
        changed.num_shares += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original;
        changed.reconstruction_threshold += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original;
        changed.max_weight_micros += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original;
        changed.clipping_range_micros += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original;
        changed.quantization_range += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original;
        changed.modulus_range += 1;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);

        let mut changed = original;
        changed.timeout_ms = None;
        assert_ne!(changed.canonical_digest().unwrap(), original_digest);
    }

    #[test]
    fn rejects_unsafe_or_ambiguous_share_parameters() {
        let mut config = reference_config();
        config.num_shares = 0;
        assert_eq!(config.validate(), Err(FlowerConfigError::ZeroNumShares));

        let mut config = reference_config();
        config.reconstruction_threshold = 1;
        assert_eq!(
            config.validate(),
            Err(FlowerConfigError::ReconstructionThresholdBelowMinimum)
        );

        let mut config = reference_config();
        config.reconstruction_threshold = config.num_shares + 1;
        assert_eq!(
            config.validate(),
            Err(FlowerConfigError::ThresholdExceedsShares)
        );
    }

    #[test]
    fn rejects_zero_or_unrepresentable_numeric_parameters() {
        let mut config = reference_config();
        config.max_weight_micros = 0;
        assert_eq!(
            config.validate(),
            Err(FlowerConfigError::ZeroValue {
                field: "max_weight_micros"
            })
        );

        let mut config = reference_config();
        config.clipping_range_micros = MAX_EXACT_F64_INTEGER + 1;
        assert_eq!(
            config.validate(),
            Err(FlowerConfigError::FloatProjectionOutOfRange {
                field: "clipping_range_micros"
            })
        );

        let mut config = reference_config();
        config.timeout_ms = Some(0);
        assert_eq!(config.validate(), Err(FlowerConfigError::ZeroTimeout));
    }

    #[test]
    fn cohort_size_is_checked_before_start() {
        let config = reference_config();
        assert_eq!(
            config.validate_for_cohort(0),
            Err(FlowerConfigError::EmptyCohort)
        );
        assert_eq!(
            config.validate_for_cohort(2),
            Err(FlowerConfigError::CohortTooSmall {
                cohort_size: 2,
                num_shares: 3
            })
        );
        assert!(config.validate_for_cohort(3).is_ok());
    }

    #[test]
    fn fixed_point_values_project_to_pinned_flower_arguments() {
        let config = reference_config();
        assert_eq!(config.flower_max_weight(), 9_000.0);
        assert_eq!(config.flower_clipping_range(), 8.0);
        assert_eq!(config.flower_timeout_seconds(), Some(120.0));
    }
}
