// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Evidence-bearing, fail-closed manufacturing feasibility assessment.
//!
//! This is an additive semantic model. It deliberately does not change the
//! persisted meaning of the legacy MrpResult feasibility field. Callers should
//! derive that legacy Boolean from this assessment only after migration and
//! compatibility review.
//!
//! This module validates the shape and completeness of assessment evidence
//! references. It does not resolve or authenticate those references; callers
//! must verify issuer, authority, scope, digest, validity and revocation state
//! at the evidence boundary before recording a check as Passed.

use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// Version of this assessment document's serialized semantics.
pub const FEASIBILITY_ASSESSMENT_SCHEMA_VERSION: u16 = 1;

/// Required decision dimensions. The explicit list prevents a caller from
/// silently omitting a mandatory dimension by passing a partial map.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FeasibilityDimension {
    ProductSpecification,
    MaterialAvailability,
    RegulatoryCompliance,
    RoutingCompleteness,
    ProcessQualification,
    TemporalCapacity,
    SupplyEvidence,
}

impl FeasibilityDimension {
    pub const ALL: [Self; 7] = [
        Self::ProductSpecification,
        Self::MaterialAvailability,
        Self::RegulatoryCompliance,
        Self::RoutingCompleteness,
        Self::ProcessQualification,
        Self::TemporalCapacity,
        Self::SupplyEvidence,
    ];

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::ProductSpecification => "product_specification",
            Self::MaterialAvailability => "material_availability",
            Self::RegulatoryCompliance => "regulatory_compliance",
            Self::RoutingCompleteness => "routing_completeness",
            Self::ProcessQualification => "process_qualification",
            Self::TemporalCapacity => "temporal_capacity",
            Self::SupplyEvidence => "supply_evidence",
        }
    }
}

/// A rule that authorises a dimension to be treated as not applicable.
///
/// A human-readable reason alone is insufficient. The reference must resolve
/// to a versioned rule and an authority record outside this module.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ApplicabilityRuleReference {
    pub rule_id: String,
    pub revision: String,
    pub authority_ref: String,
}

/// Result state for one required feasibility dimension.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FeasibilityCheckStatus {
    /// The dimension was evaluated and passed with supporting evidence.
    Passed,
    /// The dimension was evaluated and a blocking failure was evidenced.
    Failed,
    /// The dimension could not be resolved from available evidence.
    Unknown,
    /// The dimension has not been evaluated.
    NotEvaluated,
    /// The dimension is excluded only by a versioned, authority-bound rule.
    NotApplicable,
}

/// Evidence and reasoning attached to one feasibility dimension.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FeasibilityCheck {
    pub status: FeasibilityCheckStatus,
    /// References to immutable, hash-addressed evidence records.
    pub evidence_refs: Vec<String>,
    /// Stable machine-readable reason codes, not free-form prose alone.
    pub reason_codes: Vec<String>,
    /// Required exactly when status is NotApplicable.
    pub applicability_rule: Option<ApplicabilityRuleReference>,
}

impl Default for FeasibilityCheck {
    fn default() -> Self {
        Self::not_evaluated()
    }
}

impl FeasibilityCheck {
    pub fn passed(evidence_refs: Vec<String>) -> Self {
        Self {
            status: FeasibilityCheckStatus::Passed,
            evidence_refs,
            reason_codes: Vec::new(),
            applicability_rule: None,
        }
    }

    pub fn failed(reason_codes: Vec<String>, evidence_refs: Vec<String>) -> Self {
        Self {
            status: FeasibilityCheckStatus::Failed,
            evidence_refs,
            reason_codes,
            applicability_rule: None,
        }
    }

    pub fn unknown(reason_codes: Vec<String>, evidence_refs: Vec<String>) -> Self {
        Self {
            status: FeasibilityCheckStatus::Unknown,
            evidence_refs,
            reason_codes,
            applicability_rule: None,
        }
    }

    pub fn not_evaluated() -> Self {
        Self {
            status: FeasibilityCheckStatus::NotEvaluated,
            evidence_refs: Vec::new(),
            reason_codes: Vec::new(),
            applicability_rule: None,
        }
    }

    pub fn not_applicable(
        rule: ApplicabilityRuleReference,
        evidence_refs: Vec<String>,
    ) -> Self {
        Self {
            status: FeasibilityCheckStatus::NotApplicable,
            evidence_refs,
            reason_codes: Vec::new(),
            applicability_rule: Some(rule),
        }
    }

    fn validate(&self, dimension: FeasibilityDimension) -> Result<(), FeasibilityValidationError> {
        let mut seen_evidence = BTreeSet::new();
        for evidence_ref in &self.evidence_refs {
            if evidence_ref.trim().is_empty() {
                return Err(FeasibilityValidationError::BlankEvidenceReference { dimension });
            }
            if !seen_evidence.insert(evidence_ref) {
                return Err(FeasibilityValidationError::DuplicateEvidenceReference {
                    dimension,
                    evidence_ref: evidence_ref.clone(),
                });
            }
        }

        for reason_code in &self.reason_codes {
            if reason_code.trim().is_empty() {
                return Err(FeasibilityValidationError::BlankReasonCode { dimension });
            }
        }

        match self.status {
            FeasibilityCheckStatus::Passed => {
                if self.evidence_refs.is_empty() {
                    return Err(FeasibilityValidationError::PassedWithoutEvidence { dimension });
                }
                if self.applicability_rule.is_some() {
                    return Err(FeasibilityValidationError::UnexpectedApplicabilityRule {
                        dimension,
                    });
                }
            }
            FeasibilityCheckStatus::Failed => {
                if self.evidence_refs.is_empty() {
                    return Err(FeasibilityValidationError::FailedWithoutEvidence { dimension });
                }
                if self.reason_codes.is_empty() {
                    return Err(FeasibilityValidationError::FailedWithoutReason { dimension });
                }
                if self.applicability_rule.is_some() {
                    return Err(FeasibilityValidationError::UnexpectedApplicabilityRule {
                        dimension,
                    });
                }
            }
            FeasibilityCheckStatus::Unknown => {
                if self.reason_codes.is_empty() {
                    return Err(FeasibilityValidationError::UnknownWithoutReason { dimension });
                }
                if self.applicability_rule.is_some() {
                    return Err(FeasibilityValidationError::UnexpectedApplicabilityRule {
                        dimension,
                    });
                }
            }
            FeasibilityCheckStatus::NotEvaluated => {
                if !self.evidence_refs.is_empty() || !self.reason_codes.is_empty() {
                    return Err(FeasibilityValidationError::NotEvaluatedHasClaims {
                        dimension,
                    });
                }
                if self.applicability_rule.is_some() {
                    return Err(FeasibilityValidationError::UnexpectedApplicabilityRule {
                        dimension,
                    });
                }
            }
            FeasibilityCheckStatus::NotApplicable => {
                let rule = self
                    .applicability_rule
                    .as_ref()
                    .ok_or(FeasibilityValidationError::NotApplicableWithoutRule { dimension })?;
                if rule.rule_id.trim().is_empty()
                    || rule.revision.trim().is_empty()
                    || rule.authority_ref.trim().is_empty()
                {
                    return Err(FeasibilityValidationError::IncompleteApplicabilityRule {
                        dimension,
                    });
                }
                if self.evidence_refs.is_empty() {
                    return Err(FeasibilityValidationError::NotApplicableWithoutEvidence {
                        dimension,
                    });
                }
            }
        }

        Ok(())
    }
}

/// Complete, versioned set of required manufacturing feasibility checks.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FeasibilityChecksV1 {
    pub product_specification: FeasibilityCheck,
    pub material_availability: FeasibilityCheck,
    pub regulatory_compliance: FeasibilityCheck,
    pub routing_completeness: FeasibilityCheck,
    pub process_qualification: FeasibilityCheck,
    pub temporal_capacity: FeasibilityCheck,
    pub supply_evidence: FeasibilityCheck,
}

impl Default for FeasibilityChecksV1 {
    fn default() -> Self {
        Self {
            product_specification: FeasibilityCheck::default(),
            material_availability: FeasibilityCheck::default(),
            regulatory_compliance: FeasibilityCheck::default(),
            routing_completeness: FeasibilityCheck::default(),
            process_qualification: FeasibilityCheck::default(),
            temporal_capacity: FeasibilityCheck::default(),
            supply_evidence: FeasibilityCheck::default(),
        }
    }
}

impl FeasibilityChecksV1 {
    fn ordered(&self) -> [(FeasibilityDimension, &FeasibilityCheck); 7] {
        [
            (FeasibilityDimension::ProductSpecification, &self.product_specification),
            (FeasibilityDimension::MaterialAvailability, &self.material_availability),
            (FeasibilityDimension::RegulatoryCompliance, &self.regulatory_compliance),
            (FeasibilityDimension::RoutingCompleteness, &self.routing_completeness),
            (FeasibilityDimension::ProcessQualification, &self.process_qualification),
            (FeasibilityDimension::TemporalCapacity, &self.temporal_capacity),
            (FeasibilityDimension::SupplyEvidence, &self.supply_evidence),
        ]
    }
}

/// Versioned assessment envelope. The decision is derived, not trusted as a
/// caller-supplied Boolean.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FeasibilityAssessmentV1 {
    pub schema_version: u16,
    pub checks: FeasibilityChecksV1,
}

impl Default for FeasibilityAssessmentV1 {
    fn default() -> Self {
        Self {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks: FeasibilityChecksV1::default(),
        }
    }
}

impl FeasibilityAssessmentV1 {
    pub fn evaluate(&self) -> Result<FeasibilityDecision, FeasibilityValidationError> {
        if self.schema_version != FEASIBILITY_ASSESSMENT_SCHEMA_VERSION {
            return Err(FeasibilityValidationError::UnsupportedSchemaVersion {
                received: self.schema_version,
                supported: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            });
        }

        let mut passed = Vec::new();
        let mut failed = Vec::new();
        let mut unknown = Vec::new();
        let mut not_evaluated = Vec::new();
        let mut not_applicable = Vec::new();

        for (dimension, check) in self.checks.ordered() {
            check.validate(dimension)?;
            match check.status {
                FeasibilityCheckStatus::Passed => passed.push(dimension),
                FeasibilityCheckStatus::Failed => failed.push(dimension),
                FeasibilityCheckStatus::Unknown => unknown.push(dimension),
                FeasibilityCheckStatus::NotEvaluated => not_evaluated.push(dimension),
                FeasibilityCheckStatus::NotApplicable => not_applicable.push(dimension),
            }
        }

        let disposition = if !failed.is_empty() {
            FeasibilityDisposition::Infeasible
        } else if !unknown.is_empty() || !not_evaluated.is_empty() {
            FeasibilityDisposition::Incomplete
        } else {
            FeasibilityDisposition::Feasible
        };

        Ok(FeasibilityDecision {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            disposition,
            passed,
            failed,
            unknown,
            not_evaluated,
            not_applicable,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FeasibilityDisposition {
    Feasible,
    Infeasible,
    Incomplete,
}

/// Deterministic, derived decision summary. There is intentionally no public
/// constructor accepting a raw Boolean.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FeasibilityDecision {
    pub schema_version: u16,
    pub disposition: FeasibilityDisposition,
    pub passed: Vec<FeasibilityDimension>,
    pub failed: Vec<FeasibilityDimension>,
    pub unknown: Vec<FeasibilityDimension>,
    pub not_evaluated: Vec<FeasibilityDimension>,
    pub not_applicable: Vec<FeasibilityDimension>,
}

impl FeasibilityDecision {
    pub fn is_feasible(&self) -> bool {
        self.disposition == FeasibilityDisposition::Feasible
    }
}

/// Structural validation errors. An error must never be coerced to Feasible.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FeasibilityValidationError {
    UnsupportedSchemaVersion {
        received: u16,
        supported: u16,
    },
    BlankEvidenceReference {
        dimension: FeasibilityDimension,
    },
    DuplicateEvidenceReference {
        dimension: FeasibilityDimension,
        evidence_ref: String,
    },
    BlankReasonCode {
        dimension: FeasibilityDimension,
    },
    PassedWithoutEvidence {
        dimension: FeasibilityDimension,
    },
    FailedWithoutEvidence {
        dimension: FeasibilityDimension,
    },
    FailedWithoutReason {
        dimension: FeasibilityDimension,
    },
    UnknownWithoutReason {
        dimension: FeasibilityDimension,
    },
    NotEvaluatedHasClaims {
        dimension: FeasibilityDimension,
    },
    NotApplicableWithoutRule {
        dimension: FeasibilityDimension,
    },
    IncompleteApplicabilityRule {
        dimension: FeasibilityDimension,
    },
    NotApplicableWithoutEvidence {
        dimension: FeasibilityDimension,
    },
    UnexpectedApplicabilityRule {
        dimension: FeasibilityDimension,
    },
}

#[cfg(test)]
mod tests {
    use super::*;

    fn evidence(name: &str) -> String {
        format!("sha256:{name}")
    }

    fn pass(name: &str) -> FeasibilityCheck {
        FeasibilityCheck::passed(vec![evidence(name)])
    }

    fn all_pass_checks() -> FeasibilityChecksV1 {
        FeasibilityChecksV1 {
            product_specification: pass("product-spec"),
            material_availability: pass("materials"),
            regulatory_compliance: pass("compliance"),
            routing_completeness: pass("routing"),
            process_qualification: pass("process-qualification"),
            temporal_capacity: pass("capacity-window"),
            supply_evidence: pass("supply-evidence"),
        }
    }

    #[test]
    fn default_assessment_is_incomplete_not_feasible() {
        let decision = FeasibilityAssessmentV1::default().evaluate().unwrap();
        assert_eq!(decision.disposition, FeasibilityDisposition::Incomplete);
        assert!(decision.passed.is_empty());
        assert_eq!(decision.not_evaluated.len(), FeasibilityDimension::ALL.len());
        assert!(!decision.is_feasible());
    }

    #[test]
    fn material_availability_alone_cannot_make_order_feasible() {
        let mut checks = FeasibilityChecksV1::default();
        checks.material_availability = pass("materials");

        let decision = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        }
        .evaluate()
        .unwrap();

        assert_eq!(decision.disposition, FeasibilityDisposition::Incomplete);
        assert!(!decision.is_feasible());
        assert!(decision.not_evaluated.contains(&FeasibilityDimension::RoutingCompleteness));
        assert!(decision.not_evaluated.contains(&FeasibilityDimension::TemporalCapacity));
    }

    #[test]
    fn all_required_dimensions_pass_before_feasible_is_returned() {
        let decision = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks: all_pass_checks(),
        }
        .evaluate()
        .unwrap();

        assert_eq!(decision.disposition, FeasibilityDisposition::Feasible);
        assert!(decision.is_feasible());
        assert_eq!(decision.passed.len(), FeasibilityDimension::ALL.len());
    }

    #[test]
    fn any_evidenced_failure_blocks_overall_feasibility() {
        let mut checks = all_pass_checks();
        checks.temporal_capacity = FeasibilityCheck::failed(
            vec!["capacity_overbooked".into()],
            vec![evidence("conflict-window")],
        );

        let decision = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        }
        .evaluate()
        .unwrap();

        assert_eq!(decision.disposition, FeasibilityDisposition::Infeasible);
        assert!(decision.failed.contains(&FeasibilityDimension::TemporalCapacity));
    }

    #[test]
    fn missing_bom_or_routing_cannot_be_marked_not_applicable_without_rule() {
        let mut checks = all_pass_checks();
        checks.routing_completeness.status = FeasibilityCheckStatus::NotApplicable;
        checks.routing_completeness.applicability_rule = None;
        checks.routing_completeness.evidence_refs = vec![evidence("product-profile")];

        let result = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        }
        .evaluate();

        assert_eq!(
            result,
            Err(FeasibilityValidationError::NotApplicableWithoutRule {
                dimension: FeasibilityDimension::RoutingCompleteness,
            })
        );
    }

    #[test]
    fn authorised_versioned_not_applicable_rule_can_satisfy_dimension() {
        let mut checks = all_pass_checks();
        checks.routing_completeness = FeasibilityCheck::not_applicable(
            ApplicabilityRuleReference {
                rule_id: "process-profile/no-routing-required".into(),
                revision: "3".into(),
                authority_ref: "authority-registry:process-owner".into(),
            },
            vec![evidence("approved-process-profile")],
        );

        let decision = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        }
        .evaluate()
        .unwrap();

        assert_eq!(decision.disposition, FeasibilityDisposition::Feasible);
        assert!(decision.not_applicable.contains(&FeasibilityDimension::RoutingCompleteness));
    }

    #[test]
    fn incomplete_not_applicable_rule_is_rejected() {
        let mut checks = all_pass_checks();
        checks.routing_completeness = FeasibilityCheck::not_applicable(
            ApplicabilityRuleReference {
                rule_id: "process-profile/no-routing-required".into(),
                revision: String::new(),
                authority_ref: "authority-registry:process-owner".into(),
            },
            vec![evidence("approved-process-profile")],
        );

        let result = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        }
        .evaluate();

        assert_eq!(
            result,
            Err(FeasibilityValidationError::IncompleteApplicabilityRule {
                dimension: FeasibilityDimension::RoutingCompleteness,
            })
        );
    }

    #[test]
    fn pass_without_evidence_is_rejected() {
        let mut checks = all_pass_checks();
        checks.process_qualification = FeasibilityCheck::passed(Vec::new());

        let result = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        }
        .evaluate();

        assert_eq!(
            result,
            Err(FeasibilityValidationError::PassedWithoutEvidence {
                dimension: FeasibilityDimension::ProcessQualification,
            })
        );
    }

    #[test]
    fn unknown_dimension_requires_reason_code() {
        let mut checks = all_pass_checks();
        checks.supply_evidence = FeasibilityCheck::unknown(Vec::new(), Vec::new());

        let result = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        }
        .evaluate();

        assert_eq!(
            result,
            Err(FeasibilityValidationError::UnknownWithoutReason {
                dimension: FeasibilityDimension::SupplyEvidence,
            })
        );
    }

    #[test]
    fn failed_and_unknown_dimensions_are_both_preserved() {
        let mut checks = all_pass_checks();
        checks.material_availability = FeasibilityCheck::failed(
            vec!["required_material_missing".into()],
            vec![evidence("inventory-report")],
        );
        checks.temporal_capacity =
            FeasibilityCheck::unknown(vec!["capacity_snapshot_stale".into()], vec![]);

        let decision = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        }
        .evaluate()
        .unwrap();

        assert_eq!(decision.disposition, FeasibilityDisposition::Infeasible);
        assert!(decision.failed.contains(&FeasibilityDimension::MaterialAvailability));
        assert!(decision.unknown.contains(&FeasibilityDimension::TemporalCapacity));
    }

    #[test]
    fn duplicate_evidence_references_are_rejected() {
        let mut checks = all_pass_checks();
        checks.product_specification =
            FeasibilityCheck::passed(vec![evidence("same"), evidence("same")]);

        let result = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        }
        .evaluate();

        assert_eq!(
            result,
            Err(FeasibilityValidationError::DuplicateEvidenceReference {
                dimension: FeasibilityDimension::ProductSpecification,
                evidence_ref: evidence("same"),
            })
        );
    }

    #[test]
    fn unsupported_schema_version_is_rejected() {
        let result = FeasibilityAssessmentV1 {
            schema_version: 2,
            checks: all_pass_checks(),
        }
        .evaluate();

        assert_eq!(
            result,
            Err(FeasibilityValidationError::UnsupportedSchemaVersion {
                received: 2,
                supported: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            })
        );
    }

    #[test]
    fn failed_dimension_requires_evidence() {
        let mut checks = all_pass_checks();
        checks.material_availability =
            FeasibilityCheck::failed(vec!["material_shortage".into()], Vec::new());

        assert_eq!(
            FeasibilityAssessmentV1 {
                schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
                checks,
            }
            .evaluate(),
            Err(FeasibilityValidationError::FailedWithoutEvidence {
                dimension: FeasibilityDimension::MaterialAvailability,
            })
        );
    }

    #[test]
    fn failed_dimension_requires_reason_code() {
        let mut checks = all_pass_checks();
        checks.material_availability =
            FeasibilityCheck::failed(Vec::new(), vec![evidence("inventory-report")]);

        assert_eq!(
            FeasibilityAssessmentV1 {
                schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
                checks,
            }
            .evaluate(),
            Err(FeasibilityValidationError::FailedWithoutReason {
                dimension: FeasibilityDimension::MaterialAvailability,
            })
        );
    }

    #[test]
    fn not_evaluated_dimension_cannot_carry_claims() {
        let mut checks = all_pass_checks();
        checks.temporal_capacity = FeasibilityCheck {
            status: FeasibilityCheckStatus::NotEvaluated,
            evidence_refs: vec![evidence("stale-snapshot")],
            reason_codes: Vec::new(),
            applicability_rule: None,
        };

        assert_eq!(
            FeasibilityAssessmentV1 {
                schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
                checks,
            }
            .evaluate(),
            Err(FeasibilityValidationError::NotEvaluatedHasClaims {
                dimension: FeasibilityDimension::TemporalCapacity,
            })
        );
    }

    #[test]
    fn blank_evidence_reference_is_rejected() {
        let mut checks = all_pass_checks();
        checks.product_specification = FeasibilityCheck::passed(vec![" ".into()]);

        assert_eq!(
            FeasibilityAssessmentV1 {
                schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
                checks,
            }
            .evaluate(),
            Err(FeasibilityValidationError::BlankEvidenceReference {
                dimension: FeasibilityDimension::ProductSpecification,
            })
        );
    }

    #[test]
    fn blank_reason_code_is_rejected() {
        let mut checks = all_pass_checks();
        checks.supply_evidence =
            FeasibilityCheck::unknown(vec![" ".into()], Vec::new());

        assert_eq!(
            FeasibilityAssessmentV1 {
                schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
                checks,
            }
            .evaluate(),
            Err(FeasibilityValidationError::BlankReasonCode {
                dimension: FeasibilityDimension::SupplyEvidence,
            })
        );
    }

    #[test]
    fn applicability_rule_cannot_be_attached_to_passed_check() {
        let mut checks = all_pass_checks();
        checks.product_specification.applicability_rule =
            Some(ApplicabilityRuleReference {
                rule_id: "unexpected".into(),
                revision: "1".into(),
                authority_ref: "authority".into(),
            });

        assert_eq!(
            FeasibilityAssessmentV1 {
                schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
                checks,
            }
            .evaluate(),
            Err(FeasibilityValidationError::UnexpectedApplicabilityRule {
                dimension: FeasibilityDimension::ProductSpecification,
            })
        );
    }

    #[test]
    fn not_applicable_requires_supporting_evidence() {
        let mut checks = all_pass_checks();
        checks.routing_completeness = FeasibilityCheck::not_applicable(
            ApplicabilityRuleReference {
                rule_id: "profile/no-routing".into(),
                revision: "1".into(),
                authority_ref: "authority:owner".into(),
            },
            Vec::new(),
        );

        assert_eq!(
            FeasibilityAssessmentV1 {
                schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
                checks,
            }
            .evaluate(),
            Err(FeasibilityValidationError::NotApplicableWithoutEvidence {
                dimension: FeasibilityDimension::RoutingCompleteness,
            })
        );
    }

    #[test]
    fn serde_roundtrip_preserves_dimension_states_and_rule_references() {
        let mut checks = all_pass_checks();
        checks.routing_completeness = FeasibilityCheck::not_applicable(
            ApplicabilityRuleReference {
                rule_id: "profile/no-routing".into(),
                revision: "1".into(),
                authority_ref: "authority:owner".into(),
            },
            vec![evidence("profile-approval")],
        );
        let assessment = FeasibilityAssessmentV1 {
            schema_version: FEASIBILITY_ASSESSMENT_SCHEMA_VERSION,
            checks,
        };

        let encoded = serde_json::to_string(&assessment).unwrap();
        let decoded: FeasibilityAssessmentV1 = serde_json::from_str(&encoded).unwrap();
        assert_eq!(decoded, assessment);
        assert_eq!(
            decoded.evaluate().unwrap().disposition,
            FeasibilityDisposition::Feasible
        );
    }
}
