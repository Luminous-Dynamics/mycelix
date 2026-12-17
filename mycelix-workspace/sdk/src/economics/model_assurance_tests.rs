use super::*;

fn query() -> ModelQueryContract {
    ModelQueryContract {
        query_id: "employment-mobility-v1".into(),
        estimand: "P(stable employment within 8 quarters)".into(),
        population_scope: "synthetic panel".into(),
        outcome: "stable-employment".into(),
        unit_of_analysis: "person".into(),
        horizon_steps: Some(8),
        outcome_dimensions: vec!["employment".into(), "income-security".into()],
    }
}

fn receipt(status: AssuranceStatus, claim_kind: ClaimKind) -> ModelAssuranceReceipt {
    ModelAssuranceReceipt {
        schema_version: 1,
        receipt_id: "receipt-001".into(),
        model_fingerprint: "sha256:model".into(),
        query: query(),
        context: EvidenceContext { context_id: "baseline".into(), updates: vec![] },
        claim_kind,
        status,
        verification: VerificationMethod::IndependentChecker,
        evidence_basis: EvidenceBasis::SyntheticKnownTruth,
        identification_design: None,
        validation_protocol_reference: None,
        provenance: vec![DataProvenance {
            source_id: "fixture".into(),
            source_version: "v1".into(),
            population_scope: "synthetic panel".into(),
            sampling_design: "independent simulated paths".into(),
            source_reference: "fixture://panel".into(),
            time_window: Some("t0..t8".into()),
            preprocessing_fingerprint: None,
        }],
        assumptions: vec!["declared synthetic DGP".into()],
        uncertainty: vec![UncertaintyComponent {
            source: UncertaintySource::Sampling,
            lower: -0.02,
            upper: 0.03,
            units: "probability".into(),
            scope: "synthetic panel, eight steps".into(),
        }],
        limitations: vec!["synthetic only; not empirical validation".into()],
        result_reference: None,
    }
}

#[test]
fn hard_conditions_and_zero_soft_likelihood_have_distinct_valid_semantics() {
    let value = EvidenceContext {
        context_id: "mixed".into(),
        updates: vec![
            EvidenceUpdate::HardCondition { variable_id: "employment".into(), value_id: "employed".into() },
            EvidenceUpdate::SoftLikelihood { variable_id: "wage-observation".into(), likelihood: 0.0 },
        ],
    };
    assert!(value.validate().is_ok());
    assert!(!value.requires_structural_recompile());
}

#[test]
fn contradictory_hard_conditions_are_rejected() {
    let value = EvidenceContext {
        context_id: "conflict".into(),
        updates: vec![
            EvidenceUpdate::HardCondition { variable_id: "x".into(), value_id: "0".into() },
            EvidenceUpdate::HardCondition { variable_id: "x".into(), value_id: "1".into() },
        ],
    };
    assert!(matches!(value.validate(), Err(ModelAssuranceError::ConflictingHardConditions(_))));
}

#[test]
fn repeated_identical_hard_conditions_are_allowed() {
    let value = EvidenceContext {
        context_id: "same-condition".into(),
        updates: vec![
            EvidenceUpdate::HardCondition { variable_id: "x".into(), value_id: "1".into() },
            EvidenceUpdate::HardCondition { variable_id: "x".into(), value_id: "1".into() },
        ],
    };
    assert!(value.validate().is_ok());
}

#[test]
fn invalid_soft_likelihoods_are_rejected() {
    for likelihood in [-0.1, f64::NAN, f64::INFINITY] {
        let value = EvidenceContext {
            context_id: "bad".into(),
            updates: vec![EvidenceUpdate::SoftLikelihood { variable_id: "x".into(), likelihood }],
        };
        assert_eq!(value.validate(), Err(ModelAssuranceError::InvalidLikelihood));
    }
}

#[test]
fn interventions_require_a_mechanism_design_and_assumptions() {
    let value = EvidenceContext {
        context_id: "intervention".into(),
        updates: vec![EvidenceUpdate::StructuralIntervention {
            mechanism_id: "hiring".into(),
            intervention_id: "encouragement".into(),
            design_reference: "design://randomized-encouragement".into(),
            assumptions: vec!["known assignment probabilities".into()],
        }],
    };
    assert!(value.validate().is_ok());
}

#[test]
fn structural_revisions_require_provenance_and_force_recompile() {
    let value = EvidenceContext {
        context_id: "network-v2".into(),
        updates: vec![EvidenceUpdate::StructuralRevision {
            structure_id: "supplier-network".into(),
            source_reference: "catalogue://network-v2".into(),
            reason: "verified supplier update".into(),
        }],
    };
    assert!(value.validate().is_ok());
    assert!(value.requires_structural_recompile());
}

#[test]
fn exact_claims_require_an_oracle_independent_checker_or_analytic_bound() {
    let mut value = receipt(AssuranceStatus::ExactWithinDeclaredModel, ClaimKind::Mechanistic);
    value.verification = VerificationMethod::SimulationOnly;
    assert_eq!(value.validate(), Err(ModelAssuranceError::InadequateExactVerification));
    value.verification = VerificationMethod::ExhaustiveOracle;
    assert!(value.validate().is_ok());
}

#[test]
fn synthetic_evidence_cannot_be_labelled_empirical_support() {
    let value = receipt(AssuranceStatus::EmpiricallySupported, ClaimKind::Predictive);
    assert_eq!(value.validate(), Err(ModelAssuranceError::SimulationCannotSupportEmpiricalClaim));
}

#[test]
fn causal_claim_cannot_use_exact_model_status_as_causal_identification() {
    let value = receipt(AssuranceStatus::ExactWithinDeclaredModel, ClaimKind::Causal);
    assert_eq!(value.validate(), Err(ModelAssuranceError::IncompatibleClaimAndStatus));
}

#[test]
fn causal_identification_requires_an_explicit_design_reference() {
    let mut value = receipt(AssuranceStatus::CausalIdentifiedWithinDeclaredDesign, ClaimKind::Causal);
    assert_eq!(value.validate(), Err(ModelAssuranceError::MissingCausalDesign));
    value.identification_design = Some("design://randomized-encouragement-v1".into());
    assert!(value.validate().is_ok());
}

#[test]
fn malformed_uncertainty_interval_is_rejected() {
    let mut value = receipt(AssuranceStatus::PartiallyIdentified, ClaimKind::Causal);
    value.uncertainty[0].lower = 0.5;
    value.uncertainty[0].upper = -0.5;
    assert_eq!(value.validate(), Err(ModelAssuranceError::InvalidUncertaintyBounds));
}

#[test]
fn empty_provenance_and_limitations_are_rejected() {
    let mut value = receipt(AssuranceStatus::PartiallyIdentified, ClaimKind::Causal);
    value.provenance.clear();
    assert_eq!(value.validate(), Err(ModelAssuranceError::MissingProvenance));
    value.provenance = receipt(AssuranceStatus::PartiallyIdentified, ClaimKind::Causal).provenance;
    value.limitations.clear();
    assert_eq!(value.validate(), Err(ModelAssuranceError::MissingLimitations));
}

#[test]
fn compiled_plan_descriptor_validates_identity_components() {
    let descriptor = CompiledPlanDescriptor {
        structure_fingerprint: "sha256:structure".into(),
        query_fingerprint: "sha256:query".into(),
        backend_id: "factor-elimination".into(),
        backend_version: "0.1.0".into(),
        numeric_semantics: "log-domain-f64".into(),
    };
    assert!(descriptor.validate().is_ok());
    let mut invalid = descriptor;
    invalid.backend_id.clear();
    assert_eq!(invalid.validate(), Err(ModelAssuranceError::EmptyField("backend_id")));
}

#[test]
fn receipt_serialization_round_trips_claim_basis_and_context() {
    let mut value = receipt(AssuranceStatus::PartiallyIdentified, ClaimKind::Causal);
    value.evidence_basis = EvidenceBasis::ObservationalData;
    value.context.updates.push(EvidenceUpdate::SoftLikelihood {
        variable_id: "income-observation".into(),
        likelihood: 0.75,
    });
    let encoded = serde_json::to_string(&value);
    assert!(encoded.is_ok());
    let Ok(encoded) = encoded else { return };
    assert!(encoded.contains("\"schema_version\":1"));
    assert!(encoded.contains("\"partially_identified\""));
    assert!(encoded.contains("\"kind\":\"soft_likelihood\""));
    let decoded = serde_json::from_str::<ModelAssuranceReceipt>(&encoded);
    assert!(decoded.is_ok());
    let Ok(decoded) = decoded else { return };
    assert_eq!(decoded, value);
}


#[test]
fn empirical_support_requires_a_validation_protocol_reference() {
    let mut value = receipt(AssuranceStatus::EmpiricallySupported, ClaimKind::Predictive);
    value.evidence_basis = EvidenceBasis::ObservationalData;
    assert_eq!(
        value.validate(),
        Err(ModelAssuranceError::MissingEmpiricalValidationProtocol)
    );
    value.validation_protocol_reference = Some("validation://rolling-origin-v1".into());
    assert!(value.validate().is_ok());
}

#[test]
fn empirical_support_cannot_use_synthetic_known_truth() {
    let mut value = receipt(AssuranceStatus::EmpiricallySupported, ClaimKind::Predictive);
    value.validation_protocol_reference = Some("validation://synthetic-only".into());
    assert_eq!(
        value.validate(),
        Err(ModelAssuranceError::SimulationCannotSupportEmpiricalClaim)
    );
}

#[test]
fn compiled_plan_reuse_requires_full_identity_match_and_no_structural_revision() {
    let descriptor = CompiledPlanDescriptor {
        structure_fingerprint: "sha256:structure".into(),
        query_fingerprint: "sha256:query".into(),
        backend_id: "factor-elimination".into(),
        backend_version: "0.1.0".into(),
        numeric_semantics: "log-domain-f64".into(),
    };
    let ordinary_context = EvidenceContext {
        context_id: "soft-update".into(),
        updates: vec![EvidenceUpdate::SoftLikelihood {
            variable_id: "income".into(),
            likelihood: 0.8,
        }],
    };
    assert!(descriptor.can_reuse_for(&descriptor, &ordinary_context));

    let mut different_query = descriptor.clone();
    different_query.query_fingerprint = "sha256:other-query".into();
    assert!(!descriptor.can_reuse_for(&different_query, &ordinary_context));

    let structural_context = EvidenceContext {
        context_id: "network-revision".into(),
        updates: vec![EvidenceUpdate::StructuralRevision {
            structure_id: "supplier-network".into(),
            source_reference: "catalogue://v2".into(),
            reason: "verified edge update".into(),
        }],
    };
    assert!(!descriptor.can_reuse_for(&descriptor, &structural_context));
}


#[test]
fn unsupported_receipt_schema_versions_are_rejected() {
    let mut value = receipt(AssuranceStatus::PartiallyIdentified, ClaimKind::Causal);
    value.schema_version = 2;
    assert_eq!(
        value.validate(),
        Err(ModelAssuranceError::UnsupportedSchemaVersion(2))
    );
}
