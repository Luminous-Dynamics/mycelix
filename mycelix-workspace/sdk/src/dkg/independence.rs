// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Evidence-independence assessment for DKG claims.
//!
//! This module is deliberately orthogonal to the legacy weighted confidence
//! score. Attestation volume, reputation, source-domain heuristics and a
//! consciousness/coherence multiplier are not substitutes for evidence
//! lineage, independent-origin verification or evidence-polarity assessment.
//!
//! A verifier adapter must bind each evidence assertion to the exact target
//! claim digest, authenticate origin and upper-bound proofs, resolve aliases
//! and reposts to canonical origins, and classify the relation to the exact proposition as supporting, refuting, mixed, contextual or unclear. Only supporting origins count toward the support lower bound; counterevidence remains separately visible. This module
//! does not itself perform cryptographic verification or establish that a
//! source's content is true.
//!
//! Unknown lineage is represented as an open interval. We never infer a
//! finite upper bound from the number of visible records. An explicit upper
//! bound must carry an evidence reference and be supplied by a trusted
//! lineage verifier.
//!
//! The independence threshold is a policy parameter, not a universal truth
//! criterion. Even a sufficient result means only that the requested number of distinct
//! supporting origins has been verified under the supplied verifier's
//! contract. Refuting, mixed and contextual origins remain separately visible;
//! the support count does not prove proposition truth or resolve conflict.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// How much of the source ancestry has been resolved.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LineageCoverage {
    /// Source inventory and ancestry closure have been reviewed.
    Complete,
    /// Some ancestry is known, but unresolved paths remain.
    Partial,
    /// The ancestry graph is unavailable or has not been inspected.
    Unknown,
}

/// A reference to an asserted source origin.
///
/// `evidence_ref` and `lineage_proof_ref` should be immutable content
/// references, hashes, or stable identifiers—not raw private payloads.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct OriginAssertion {
    /// Stable identifier for this assertion record.
    pub assertion_id: String,
    /// Origin claimed by the assertion (may be an alias or repost).
    pub asserted_origin_id: String,
    /// Reference to the evidence supporting this origin assertion.
    pub evidence_ref: String,
    /// Optional reference to a lineage proof or source-family record.
    pub lineage_proof_ref: Option<String>,
}

/// Verification state for a claim-bound evidence assertion.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AssertionVerificationStatus {
    Verified,
    Unverified,
    Invalid,
}

/// Metadata-only receipt for one evidence assertion. Raw source payloads are
/// never embedded; use stable opaque references instead.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct EvidenceAssertionReceipt {
    pub assertion_id: String,
    pub asserted_origin_id: String,
    pub evidence_ref: String,
    pub lineage_proof_ref: Option<String>,
    pub verification_status: AssertionVerificationStatus,
    pub canonical_origin_id: Option<String>,
    pub relation: Option<EvidenceRelation>,
}

/// How an authenticated source relates to the exact proposition under test.
/// Only `Supports` contributes to the independent-support lower bound.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum EvidenceRelation {
    Supports,
    Refutes,
    Mixed,
    Contextual,
    Unclear,
}

/// Result returned by the configured provenance verifier.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OriginVerification {
    /// The assertion is claim-bound and valid; the verifier has canonicalized
    /// aliases/reposts and assessed its evidential relation to the proposition.
    Verified {
        canonical_origin_id: String,
        relation: EvidenceRelation,
    },
    /// The assertion cannot currently be verified. It is not counted.
    Unverified,
    /// The assertion failed verification. It is not counted.
    Invalid,
}

/// Adapter boundary for provenance verification.
///
/// Implementations are responsible for checking the issuer, integrity,
/// claim binding, lineage proof, revocation state, and canonical-origin
/// mapping. In particular, distinct strings supplied by callers must not be
/// treated as independent merely because they differ.
pub trait OriginVerifier {
    /// Verify that the evidence is bound to the exact claim digest and return
    /// its canonical origin only if claim binding and lineage are valid.
    fn verify_origin(
        &self,
        assertion: &OriginAssertion,
        claim_digest: &str,
    ) -> OriginVerification;

    /// Authenticate an asserted upper bound against the same claim, coverage
    /// declaration, and exact bound value. A non-empty reference alone is not
    /// proof; only `Verified` bounds may constrain an `Insufficient` decision.
    fn verify_upper_bound(
        &self,
        claim_digest: &str,
        maximum_possible_supporting_origins: usize,
        evidence_ref: &str,
        lineage_coverage: LineageCoverage,
    ) -> UpperBoundVerification;
}

/// Input to an evidence-independence assessment.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct EvidenceIndependenceInput {
    /// Digest of the exact proposition being evaluated. The verifier must
    /// confirm that each evidence assertion is bound to this proposition.
    pub claim_digest: String,
    /// Origin assertions to verify.
    pub assertions: Vec<OriginAssertion>,
    /// Coverage of the source-lineage inventory.
    pub lineage_coverage: LineageCoverage,
    /// Defensible upper bound on possible supporting origins, if known.
    ///
    /// This must come from claim-bound polarity and lineage evidence, not
    /// from the number of visible records.
    pub maximum_possible_supporting_origins: Option<usize>,
    /// Evidence supporting the supplied upper bound.
    pub upper_bound_evidence_ref: Option<String>,
    /// Policy threshold for this claim/domain/risk class.
    pub minimum_supporting_origins: usize,
}

/// Whether a submitted upper-bound proof was independently authenticated.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum UpperBoundVerification {
    Verified,
    Unverified,
    Invalid,
}

/// Status of the optional upper-bound proof in an assessment.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum UpperBoundStatus {
    NotProvided,
    Verified,
    Unverified,
    Invalid,
}

/// Three-way result that preserves uncertainty.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum IndependenceDecision {
    /// The verified supporting-origin lower bound meets the policy threshold.
    Sufficient,
    /// An authenticated upper bound proves the support threshold cannot be met.
    Insufficient,
    /// Available evidence cannot establish either sufficiency or insufficiency.
    Indeterminate,
}

/// Assessment of source independence; this is not a truth score.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct IndependenceAssessment {
    pub decision: IndependenceDecision,
    pub minimum_supporting_origins: usize,
    /// Number of distinct canonical origins whose evidence supports the claim.
    pub verified_independent_origins_lower_bound: usize,
    /// None means no defensible finite upper bound is currently available.
    /// A caller-supplied bound is exposed here only after verifier approval.
    pub possible_supporting_origins_upper_bound: Option<usize>,
    pub upper_bound_status: UpperBoundStatus,
    pub lineage_coverage: LineageCoverage,
    /// Canonical origins with evidence assessed as supporting the proposition.
    pub canonical_supporting_origin_ids: Vec<String>,
    /// Counterevidence is preserved and does not inflate the support lower bound.
    pub canonical_refuting_origin_ids: Vec<String>,
    /// Sources with mixed support/refutation require separate review.
    pub canonical_mixed_origin_ids: Vec<String>,
    /// Contextual material is recorded but is not counted as support.
    pub canonical_contextual_origin_ids: Vec<String>,
    pub canonical_unclear_origin_ids: Vec<String>,
    /// One metadata-only receipt per unique assertion ID, including
    /// unresolved/invalid assertions, for audit and selective revalidation.
    pub evidence_assertions: Vec<EvidenceAssertionReceipt>,
    pub unverified_assertion_count: usize,
    pub invalid_assertion_count: usize,
    pub unclear_relation_assertion_count: usize,
    /// Repeated assertion IDs or distinct assertions resolving to an already
    /// counted canonical origin. These never increase the lower bound.
    pub duplicate_assertion_count: usize,
}

/// Invalid or internally inconsistent assessment input.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum IndependenceError {
    #[error("minimum_supporting_origins must be at least one")]
    ZeroRequiredOrigins,
    #[error("claim_digest must not be empty")]
    EmptyClaimDigest,
    #[error("origin assertion has an empty assertion_id")]
    EmptyAssertionId,
    #[error("origin assertion has an empty asserted_origin_id")]
    EmptyAssertedOriginId,
    #[error("origin assertion has an empty evidence_ref")]
    EmptyEvidenceRef,
    #[error("origin assertion has an empty lineage_proof_ref")]
    EmptyLineageProofRef,
    #[error("the same assertion_id is reused for conflicting assertion data")]
    ConflictingDuplicateAssertionId,
    #[error("verified origin has an empty canonical_origin_id")]
    EmptyCanonicalOriginId,
    #[error("complete lineage requires an explicit upper bound")]
    CompleteLineageMissingUpperBound,
    #[error("an upper bound requires a non-empty evidence reference")]
    UpperBoundMissingEvidence,
    #[error("upper-bound evidence reference supplied without an upper bound")]
    UpperBoundEvidenceWithoutBound,
    #[error("upper bound {upper_bound} is below verified lower bound {lower_bound}")]
    UpperBoundBelowLowerBound {
        lower_bound: usize,
        upper_bound: usize,
    },
}

/// Assess whether independently verified origins meet a policy threshold.
///
/// The decision rules are intentionally conservative:
///
/// - lower bound >= threshold => `Sufficient`;
/// - known upper bound < threshold => `Insufficient`;
/// - otherwise => `Indeterminate`.
///
/// A missing upper bound remains unbounded. It is never synthesized from the
/// number of visible assertions. Assertions are deduplicated both by their
/// stable assertion ID and by the canonical origin ID returned by the
/// verifier.
pub fn assess_independence<V: OriginVerifier>(
    input: &EvidenceIndependenceInput,
    verifier: &V,
) -> Result<IndependenceAssessment, IndependenceError> {
    if input.minimum_supporting_origins == 0 {
        return Err(IndependenceError::ZeroRequiredOrigins);
    }
    if input.claim_digest.trim().is_empty() {
        return Err(IndependenceError::EmptyClaimDigest);
    }

    if input.lineage_coverage == LineageCoverage::Complete
        && input.maximum_possible_supporting_origins.is_none()
    {
        return Err(IndependenceError::CompleteLineageMissingUpperBound);
    }

    match (
        input.maximum_possible_supporting_origins,
        input.upper_bound_evidence_ref.as_deref(),
    ) {
        (Some(_), Some(reference)) if !reference.trim().is_empty() => {}
        (Some(_), _) => return Err(IndependenceError::UpperBoundMissingEvidence),
        (None, Some(_)) => {
            // A reference without a bound is not a bound; reject the mismatch.
            return Err(IndependenceError::UpperBoundEvidenceWithoutBound);
        }
        (None, _) => {}
    }

    let (upper_bound, upper_bound_status) = match (
        input.maximum_possible_supporting_origins,
        input.upper_bound_evidence_ref.as_deref(),
    ) {
        (Some(candidate), Some(reference)) => match verifier.verify_upper_bound(
            &input.claim_digest,
            candidate,
            reference,
            input.lineage_coverage,
        ) {
            UpperBoundVerification::Verified => (Some(candidate), UpperBoundStatus::Verified),
            UpperBoundVerification::Unverified => (None, UpperBoundStatus::Unverified),
            UpperBoundVerification::Invalid => (None, UpperBoundStatus::Invalid),
        },
        (None, None) => (None, UpperBoundStatus::NotProvided),
        _ => unreachable!("upper-bound shape validated above"),
    };

    let mut seen_assertions: BTreeMap<&str, &OriginAssertion> = BTreeMap::new();
    let mut all_canonical_origins = BTreeSet::new();
    let mut supporting_origins = BTreeSet::new();
    let mut refuting_origins = BTreeSet::new();
    let mut mixed_origins = BTreeSet::new();
    let mut contextual_origins = BTreeSet::new();
    let mut unclear_origins = BTreeSet::new();
    let mut evidence_assertions = Vec::new();
    let mut unverified_assertion_count = 0usize;
    let mut invalid_assertion_count = 0usize;
    let mut unclear_relation_assertion_count = 0usize;
    let mut duplicate_assertion_count = 0usize;

    for assertion in &input.assertions {
        if assertion.assertion_id.trim().is_empty() {
            return Err(IndependenceError::EmptyAssertionId);
        }
        if assertion.asserted_origin_id.trim().is_empty() {
            return Err(IndependenceError::EmptyAssertedOriginId);
        }
        if assertion.evidence_ref.trim().is_empty() {
            return Err(IndependenceError::EmptyEvidenceRef);
        }
        if assertion
            .lineage_proof_ref
            .as_deref()
            .is_some_and(|reference| reference.trim().is_empty())
        {
            return Err(IndependenceError::EmptyLineageProofRef);
        }

        if let Some(previous) = seen_assertions.get(assertion.assertion_id.as_str()) {
            if *previous != assertion {
                return Err(IndependenceError::ConflictingDuplicateAssertionId);
            }
            duplicate_assertion_count += 1;
            continue;
        }
        seen_assertions.insert(assertion.assertion_id.as_str(), assertion);

        match verifier.verify_origin(assertion, &input.claim_digest) {
            OriginVerification::Verified {
                canonical_origin_id,
                relation,
            } => {
                if canonical_origin_id.trim().is_empty() {
                    return Err(IndependenceError::EmptyCanonicalOriginId);
                }
                if !all_canonical_origins.insert(canonical_origin_id.clone()) {
                    duplicate_assertion_count += 1;
                }
                evidence_assertions.push(EvidenceAssertionReceipt {
                    assertion_id: assertion.assertion_id.clone(),
                    asserted_origin_id: assertion.asserted_origin_id.clone(),
                    evidence_ref: assertion.evidence_ref.clone(),
                    lineage_proof_ref: assertion.lineage_proof_ref.clone(),
                    verification_status: AssertionVerificationStatus::Verified,
                    canonical_origin_id: Some(canonical_origin_id.clone()),
                    relation: Some(relation),
                });
                match relation {
                    EvidenceRelation::Supports => { supporting_origins.insert(canonical_origin_id); }
                    EvidenceRelation::Refutes => { refuting_origins.insert(canonical_origin_id); }
                    EvidenceRelation::Mixed => { mixed_origins.insert(canonical_origin_id); }
                    EvidenceRelation::Contextual => { contextual_origins.insert(canonical_origin_id); }
                    EvidenceRelation::Unclear => {
                        unclear_relation_assertion_count += 1;
                        unclear_origins.insert(canonical_origin_id);
                    }
                }
            }
            OriginVerification::Unverified => {
                unverified_assertion_count += 1;
                evidence_assertions.push(EvidenceAssertionReceipt {
                    assertion_id: assertion.assertion_id.clone(),
                    asserted_origin_id: assertion.asserted_origin_id.clone(),
                    evidence_ref: assertion.evidence_ref.clone(),
                    lineage_proof_ref: assertion.lineage_proof_ref.clone(),
                    verification_status: AssertionVerificationStatus::Unverified,
                    canonical_origin_id: None,
                    relation: None,
                });
            }
            OriginVerification::Invalid => {
                invalid_assertion_count += 1;
                evidence_assertions.push(EvidenceAssertionReceipt {
                    assertion_id: assertion.assertion_id.clone(),
                    asserted_origin_id: assertion.asserted_origin_id.clone(),
                    evidence_ref: assertion.evidence_ref.clone(),
                    lineage_proof_ref: assertion.lineage_proof_ref.clone(),
                    verification_status: AssertionVerificationStatus::Invalid,
                    canonical_origin_id: None,
                    relation: None,
                });
            }
        }
    }

    evidence_assertions.sort_by(|a, b| a.assertion_id.cmp(&b.assertion_id));
    let lower_bound = supporting_origins.len();

    if let Some(upper) = upper_bound {
        if upper < lower_bound {
            return Err(IndependenceError::UpperBoundBelowLowerBound {
                lower_bound,
                upper_bound: upper,
            });
        }
    }

    let decision = if lower_bound >= input.minimum_supporting_origins {
        IndependenceDecision::Sufficient
    } else if upper_bound.is_some_and(|upper| upper < input.minimum_supporting_origins) {
        IndependenceDecision::Insufficient
    } else {
        IndependenceDecision::Indeterminate
    };

    Ok(IndependenceAssessment {
        decision,
        minimum_supporting_origins: input.minimum_supporting_origins,
        verified_independent_origins_lower_bound: lower_bound,
        possible_supporting_origins_upper_bound: upper_bound,
        upper_bound_status,
        lineage_coverage: input.lineage_coverage,
        canonical_supporting_origin_ids: supporting_origins.into_iter().collect(),
        canonical_refuting_origin_ids: refuting_origins.into_iter().collect(),
        canonical_mixed_origin_ids: mixed_origins.into_iter().collect(),
        canonical_contextual_origin_ids: contextual_origins.into_iter().collect(),
        canonical_unclear_origin_ids: unclear_origins.into_iter().collect(),
        evidence_assertions,
        unverified_assertion_count,
        invalid_assertion_count,
        unclear_relation_assertion_count,
        duplicate_assertion_count,
    })
}


/// Wire-schema version shared with Symthaea's symthaea-epistemic-types crate.
pub const EVIDENCE_INDEPENDENCE_PROFILE_SCHEMA_VERSION: u16 = 1;

/// Stable JSON contract consumed by Symthaea.
///
/// Field names intentionally match Symthaea's EvidenceIndependenceProfile
/// exactly so the integration adapter does not need lossy renaming. The
/// profile is an assessment receipt, not a cryptographic signature or truth
/// proof. The receiver must authenticate its envelope and verifier identity.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct EvidenceIndependenceProfile {
    pub schema_version: u16,
    pub claim_digest: String,
    pub minimum_supporting_origins: u32,
    pub verified_independent_origins_lower_bound: u32,
    pub possible_supporting_origins_upper_bound: Option<u32>,
    pub upper_bound_status: UpperBoundStatus,
    pub decision: IndependenceDecision,
    pub lineage_coverage: LineageCoverage,
    pub canonical_supporting_origin_ids: Vec<String>,
    pub canonical_refuting_origin_ids: Vec<String>,
    pub canonical_mixed_origin_ids: Vec<String>,
    pub canonical_contextual_origin_ids: Vec<String>,
    pub canonical_unclear_origin_ids: Vec<String>,
    pub evidence_assertions: Vec<EvidenceAssertionReceipt>,
    pub verifier_profile_ref: Option<String>,
    pub policy_profile_ref: Option<String>,
    pub unverified_assertion_count: u32,
    pub invalid_assertion_count: u32,
    pub unclear_relation_assertion_count: u32,
    pub duplicate_assertion_count: u32,
}

/// Failure to export an assessment into the versioned cross-system contract.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum ProfileExportError {
    #[error("claim_digest must not be empty")]
    EmptyClaimDigest,
    #[error("assessment threshold {assessment} differs from input threshold {input}")]
    ThresholdMismatch { input: usize, assessment: usize },
    #[error("input and assessment lineage coverage differ")]
    LineageCoverageMismatch,
    #[error("assessment decision is inconsistent with the verified support bounds")]
    DecisionInconsistent,
    #[error("profile field {field} exceeds the v1 u32 wire range")]
    CountOverflow { field: &'static str },
    #[error("supporting-origin lower bound does not match canonical origin list")]
    LowerBoundMismatch,
    #[error("upper-bound status and numeric bound are inconsistent")]
    UpperBoundStatusMismatch,
}

/// Convert a verified DKG assessment into Symthaea's versioned wire profile.
///
/// The method copies only the verifier-approved assessment result. It does
/// not re-run cryptographic checks. The verifier and policy references
/// identify the issuer and policy versions and should be immutable references.
impl EvidenceIndependenceProfile {
    pub fn from_assessment(
        input: &EvidenceIndependenceInput,
        assessment: &IndependenceAssessment,
        verifier_profile_ref: Option<String>,
        policy_profile_ref: Option<String>,
    ) -> Result<Self, ProfileExportError> {
        if input.claim_digest.trim().is_empty() {
            return Err(ProfileExportError::EmptyClaimDigest);
        }
        if input.minimum_supporting_origins == 0 {
            return Err(ProfileExportError::DecisionInconsistent);
        }
        if input.lineage_coverage != assessment.lineage_coverage {
            return Err(ProfileExportError::LineageCoverageMismatch);
        }
        if input.minimum_supporting_origins != assessment.minimum_supporting_origins {
            return Err(ProfileExportError::ThresholdMismatch {
                input: input.minimum_supporting_origins,
                assessment: assessment.minimum_supporting_origins,
            });
        }

        let to_u32 = |field, value: usize| {
            u32::try_from(value).map_err(|_| ProfileExportError::CountOverflow { field })
        };
        let minimum_supporting_origins = to_u32(
            "minimum_supporting_origins",
            assessment.minimum_supporting_origins,
        )?;
        let verified_independent_origins_lower_bound = to_u32(
            "verified_independent_origins_lower_bound",
            assessment.verified_independent_origins_lower_bound,
        )?;
        let computed_lower = to_u32(
            "canonical_supporting_origin_ids",
            assessment.canonical_supporting_origin_ids.len(),
        )?;
        if verified_independent_origins_lower_bound != computed_lower {
            return Err(ProfileExportError::LowerBoundMismatch);
        }
        let possible_supporting_origins_upper_bound = assessment
            .possible_supporting_origins_upper_bound
            .map(|value| to_u32("possible_supporting_origins_upper_bound", value))
            .transpose()?;

        match (
            assessment.upper_bound_status,
            input.maximum_possible_supporting_origins,
            possible_supporting_origins_upper_bound,
        ) {
            (UpperBoundStatus::Verified, Some(input_upper), Some(profile_upper))
                if input_upper == profile_upper as usize => {}
            (UpperBoundStatus::NotProvided, None, None)
            | (UpperBoundStatus::Unverified, Some(_), None)
            | (UpperBoundStatus::Invalid, Some(_), None) => {}
            _ => return Err(ProfileExportError::UpperBoundStatusMismatch),
        }
        match (assessment.upper_bound_status, possible_supporting_origins_upper_bound) {
            (UpperBoundStatus::Verified, Some(upper)) => {
                if upper < verified_independent_origins_lower_bound {
                    return Err(ProfileExportError::UpperBoundStatusMismatch);
                }
            }
            (UpperBoundStatus::Verified, None) => {
                return Err(ProfileExportError::UpperBoundStatusMismatch);
            }
            (UpperBoundStatus::NotProvided, None)
            | (UpperBoundStatus::Unverified, None)
            | (UpperBoundStatus::Invalid, None) => {}
            (_, Some(_)) => return Err(ProfileExportError::UpperBoundStatusMismatch),
        }
        match assessment.decision {
            IndependenceDecision::Sufficient
                if verified_independent_origins_lower_bound < minimum_supporting_origins =>
            {
                return Err(ProfileExportError::DecisionInconsistent);
            }
            IndependenceDecision::Insufficient
                if assessment.upper_bound_status != UpperBoundStatus::Verified
                    || possible_supporting_origins_upper_bound
                        .is_none_or(|upper| upper >= minimum_supporting_origins) =>
            {
                return Err(ProfileExportError::DecisionInconsistent);
            }
            _ => {}
        }

        Ok(Self {
            schema_version: EVIDENCE_INDEPENDENCE_PROFILE_SCHEMA_VERSION,
            claim_digest: input.claim_digest.clone(),
            minimum_supporting_origins,
            verified_independent_origins_lower_bound,
            possible_supporting_origins_upper_bound,
            upper_bound_status: assessment.upper_bound_status,
            decision: assessment.decision,
            lineage_coverage: assessment.lineage_coverage,
            canonical_supporting_origin_ids: assessment.canonical_supporting_origin_ids.clone(),
            canonical_refuting_origin_ids: assessment.canonical_refuting_origin_ids.clone(),
            canonical_mixed_origin_ids: assessment.canonical_mixed_origin_ids.clone(),
            canonical_contextual_origin_ids: assessment.canonical_contextual_origin_ids.clone(),
            canonical_unclear_origin_ids: assessment.canonical_unclear_origin_ids.clone(),
            evidence_assertions: assessment.evidence_assertions.clone(),
            verifier_profile_ref,
            policy_profile_ref,
            unverified_assertion_count: to_u32(
                "unverified_assertion_count",
                assessment.unverified_assertion_count,
            )?,
            invalid_assertion_count: to_u32(
                "invalid_assertion_count",
                assessment.invalid_assertion_count,
            )?,
            unclear_relation_assertion_count: to_u32(
                "unclear_relation_assertion_count",
                assessment.unclear_relation_assertion_count,
            )?,
            duplicate_assertion_count: to_u32(
                "duplicate_assertion_count",
                assessment.duplicate_assertion_count,
            )?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    #[derive(Default)]
    struct MockVerifier {
        results: BTreeMap<String, OriginVerification>,
        upper_bounds: BTreeMap<String, UpperBoundVerification>,
    }

    impl MockVerifier {
        fn with(mut self, assertion_id: &str, result: OriginVerification) -> Self {
            self.results.insert(assertion_id.to_string(), result);
            self
        }

        fn with_upper_bound(mut self, evidence_ref: &str, result: UpperBoundVerification) -> Self {
            self.upper_bounds.insert(evidence_ref.to_string(), result);
            self
        }
    }

    impl OriginVerifier for MockVerifier {
        fn verify_origin(
            &self,
            assertion: &OriginAssertion,
            _claim_digest: &str,
        ) -> OriginVerification {
            self.results
                .get(&assertion.assertion_id)
                .cloned()
                .unwrap_or(OriginVerification::Unverified)
        }

        fn verify_upper_bound(
            &self,
            _claim_digest: &str,
            _maximum_possible_supporting_origins: usize,
            evidence_ref: &str,
            _lineage_coverage: LineageCoverage,
        ) -> UpperBoundVerification {
            self.upper_bounds
                .get(evidence_ref)
                .copied()
                .unwrap_or(UpperBoundVerification::Unverified)
        }
    }

    fn assertion(id: &str, origin: &str) -> OriginAssertion {
        OriginAssertion {
            assertion_id: id.to_string(),
            asserted_origin_id: origin.to_string(),
            evidence_ref: format!("sha256:{id}"),
            lineage_proof_ref: Some(format!("lineage:{id}")),
        }
    }

    fn input(assertions: Vec<OriginAssertion>, minimum: usize) -> EvidenceIndependenceInput {
        EvidenceIndependenceInput {
            claim_digest: "sha256:claim-under-test".to_string(),
            assertions,
            lineage_coverage: LineageCoverage::Partial,
            maximum_possible_supporting_origins: None,
            upper_bound_evidence_ref: None,
            minimum_supporting_origins: minimum,
        }
    }

    fn verified(id: &str) -> OriginVerification {
        OriginVerification::Verified {
            canonical_origin_id: id.to_string(),
            relation: EvidenceRelation::Supports,
        }
    }

    fn verified_relation(id: &str, relation: EvidenceRelation) -> OriginVerification {
        OriginVerification::Verified {
            canonical_origin_id: id.to_string(),
            relation,
        }
    }


    struct ClaimBoundVerifier {
        expected_claim_digest: String,
        canonical_origin_id: String,
    }

    impl OriginVerifier for ClaimBoundVerifier {
        fn verify_origin(
            &self,
            _assertion: &OriginAssertion,
            claim_digest: &str,
        ) -> OriginVerification {
            assert_eq!(claim_digest, self.expected_claim_digest.as_str());
            verified(&self.canonical_origin_id)
        }

        fn verify_upper_bound(
            &self,
            _claim_digest: &str,
            _maximum_possible_supporting_origins: usize,
            _evidence_ref: &str,
            _lineage_coverage: LineageCoverage,
        ) -> UpperBoundVerification {
            UpperBoundVerification::Unverified
        }
    }


    struct UpperBoundCheckingVerifier {
        expected_claim_digest: String,
        expected_upper: usize,
        expected_evidence_ref: String,
        expected_coverage: LineageCoverage,
    }

    impl OriginVerifier for UpperBoundCheckingVerifier {
        fn verify_origin(
            &self,
            _assertion: &OriginAssertion,
            claim_digest: &str,
        ) -> OriginVerification {
            assert_eq!(claim_digest, self.expected_claim_digest.as_str());
            verified("root-a")
        }

        fn verify_upper_bound(
            &self,
            claim_digest: &str,
            maximum_possible_supporting_origins: usize,
            evidence_ref: &str,
            lineage_coverage: LineageCoverage,
        ) -> UpperBoundVerification {
            assert_eq!(claim_digest, self.expected_claim_digest.as_str());
            assert_eq!(maximum_possible_supporting_origins, self.expected_upper);
            assert_eq!(evidence_ref, self.expected_evidence_ref);
            assert_eq!(lineage_coverage, self.expected_coverage);
            UpperBoundVerification::Verified
        }
    }




    #[test]
    fn evidence_assertion_receipts_preserve_refs_and_verification_status() {
        let data = input(
            vec![
                assertion("support", "origin-a"),
                assertion("counter", "origin-b"),
                assertion("unknown", "origin-c"),
                assertion("invalid", "origin-d"),
            ],
            1,
        );
        let verifier = MockVerifier::default()
            .with("support", verified("canonical-a"))
            .with("counter", verified_relation("canonical-b", EvidenceRelation::Refutes))
            .with("unknown", OriginVerification::Unverified)
            .with("invalid", OriginVerification::Invalid);
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.evidence_assertions.len(), 4);
        let receipts: BTreeMap<_, _> = result.evidence_assertions.iter()
            .map(|receipt| (receipt.assertion_id.as_str(), receipt))
            .collect();
        assert_eq!(receipts["support"].evidence_ref, "sha256:support");
        assert_eq!(receipts["support"].canonical_origin_id.as_deref(), Some("canonical-a"));
        assert_eq!(receipts["support"].relation, Some(EvidenceRelation::Supports));
        assert_eq!(receipts["counter"].relation, Some(EvidenceRelation::Refutes));
        assert_eq!(receipts["unknown"].verification_status, AssertionVerificationStatus::Unverified);
        assert_eq!(receipts["invalid"].verification_status, AssertionVerificationStatus::Invalid);
    }

    #[test]
    fn assessment_exports_symthaea_v1_wire_field_names_and_counterevidence() {
        let data = input(
            vec![assertion("support-a", "a"), assertion("support-b", "b"), assertion("counter", "c")],
            2,
        );
        let verifier = MockVerifier::default()
            .with("support-a", verified("root-a"))
            .with("support-b", verified("root-b"))
            .with("counter", verified_relation("root-c", EvidenceRelation::Refutes));
        let assessment = assess_independence(&data, &verifier).unwrap();
        let profile = EvidenceIndependenceProfile::from_assessment(
            &data,
            &assessment,
            Some("mycelix-origin-verifier:v1".into()),
            Some("scientific-k2:v1".into()),
        ).unwrap();
        let wire = serde_json::to_value(&profile).unwrap();
        assert_eq!(wire["schema_version"], 1);
        assert_eq!(wire["minimum_supporting_origins"], 2);
        assert_eq!(wire["verified_independent_origins_lower_bound"], 2);
        assert_eq!(wire["canonical_supporting_origin_ids"].as_array().unwrap().len(), 2);
        assert_eq!(wire["canonical_refuting_origin_ids"][0], "root-c");
        assert_eq!(wire["evidence_assertions"].as_array().unwrap().len(), 3);
        assert!(wire.get("supporting_origin_ids").is_none());
        assert_eq!(wire["verifier_profile_ref"], "mycelix-origin-verifier:v1");
    }

    #[test]
    fn profile_export_rejects_threshold_mismatch() {
        let data = input(vec![assertion("a", "a")], 1);
        let verifier = MockVerifier::default().with("a", verified("root-a"));
        let assessment = assess_independence(&data, &verifier).unwrap();
        let mut mismatched = assessment.clone();
        mismatched.minimum_supporting_origins = 2;
        assert_eq!(
            EvidenceIndependenceProfile::from_assessment(&data, &mismatched, None, None),
            Err(ProfileExportError::ThresholdMismatch { input: 1, assessment: 2 })
        );
    }


    #[test]
    fn profile_export_keeps_unverified_upper_bound_non_operative() {
        let mut data = input(vec![assertion("a", "a")], 2);
        data.maximum_possible_supporting_origins = Some(1);
        data.upper_bound_evidence_ref = Some("untrusted-cap".into());
        let verifier = MockVerifier::default()
            .with("a", verified("root-a"))
            .with_upper_bound("untrusted-cap", UpperBoundVerification::Unverified);
        let assessment = assess_independence(&data, &verifier).unwrap();
        let profile = EvidenceIndependenceProfile::from_assessment(&data, &assessment, None, None).unwrap();
        assert_eq!(profile.decision, IndependenceDecision::Indeterminate);
        assert_eq!(profile.upper_bound_status, UpperBoundStatus::Unverified);
        assert_eq!(profile.possible_supporting_origins_upper_bound, None);
    }

    #[test]
    fn profile_export_preserves_verified_supporting_upper_bound() {
        let mut data = input(vec![assertion("a", "a")], 2);
        data.maximum_possible_supporting_origins = Some(1);
        data.upper_bound_evidence_ref = Some("cap-proof".into());
        let verifier = MockVerifier::default()
            .with("a", verified("root-a"))
            .with_upper_bound("cap-proof", UpperBoundVerification::Verified);
        let assessment = assess_independence(&data, &verifier).unwrap();
        let profile = EvidenceIndependenceProfile::from_assessment(&data, &assessment, None, None).unwrap();
        assert_eq!(profile.decision, IndependenceDecision::Insufficient);
        assert_eq!(profile.possible_supporting_origins_upper_bound, Some(1));
        assert_eq!(profile.upper_bound_status, UpperBoundStatus::Verified);
    }

    #[test]
    fn refuting_evidence_is_preserved_but_not_counted_as_support() {
        let data = input(vec![assertion("refutes", "source-r")], 1);
        let verifier = MockVerifier::default()
            .with("refutes", verified_relation("root-r", EvidenceRelation::Refutes));
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Indeterminate);
        assert_eq!(result.verified_independent_origins_lower_bound, 0);
        assert_eq!(result.canonical_refuting_origin_ids, vec!["root-r".to_string()]);
        assert!(result.canonical_supporting_origin_ids.is_empty());
    }

    #[test]
    fn contextual_and_unclear_evidence_do_not_count_as_support() {
        let data = input(
            vec![assertion("context", "context"), assertion("unclear", "unclear")],
            1,
        );
        let verifier = MockVerifier::default()
            .with("context", verified_relation("root-context", EvidenceRelation::Contextual))
            .with("unclear", verified_relation("root-unclear", EvidenceRelation::Unclear));
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.verified_independent_origins_lower_bound, 0);
        assert_eq!(result.canonical_contextual_origin_ids, vec!["root-context".to_string()]);
        assert_eq!(result.canonical_unclear_origin_ids, vec!["root-unclear".to_string()]);
        assert_eq!(result.unclear_relation_assertion_count, 1);
        assert_eq!(result.decision, IndependenceDecision::Indeterminate);
    }

    #[test]
    fn mixed_evidence_is_not_silently_treated_as_support() {
        let data = input(vec![assertion("mixed", "mixed")], 1);
        let verifier = MockVerifier::default()
            .with("mixed", verified_relation("root-mixed", EvidenceRelation::Mixed));
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.verified_independent_origins_lower_bound, 0);
        assert_eq!(result.canonical_mixed_origin_ids, vec!["root-mixed".to_string()]);
        assert_eq!(result.decision, IndependenceDecision::Indeterminate);
    }

    #[test]
    fn verifier_receives_exact_upper_bound_claim_cap_reference_and_coverage() {
        let mut data = input(vec![assertion("a", "a")], 2);
        data.lineage_coverage = LineageCoverage::Complete;
        data.maximum_possible_supporting_origins = Some(1);
        data.upper_bound_evidence_ref = Some("sha256:upper-bound-proof".to_string());
        let verifier = UpperBoundCheckingVerifier {
            expected_claim_digest: data.claim_digest.clone(),
            expected_upper: 1,
            expected_evidence_ref: "sha256:upper-bound-proof".to_string(),
            expected_coverage: LineageCoverage::Complete,
        };
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Insufficient);
        assert_eq!(result.upper_bound_status, UpperBoundStatus::Verified);
    }

    #[test]
    fn verifier_receives_exact_target_claim_digest() {
        let data = input(vec![assertion("a", "a")], 1);
        let verifier = ClaimBoundVerifier {
            expected_claim_digest: data.claim_digest.clone(),
            canonical_origin_id: "root-a".to_string(),
        };
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Sufficient);
    }

    #[test]
    fn empty_claim_digest_is_rejected() {
        let mut data = input(vec![], 1);
        data.claim_digest.clear();
        assert_eq!(
            assess_independence(&data, &MockVerifier::default()).unwrap_err(),
            IndependenceError::EmptyClaimDigest
        );
    }

    #[test]
    fn upper_bound_reference_without_bound_is_rejected() {
        let mut data = input(vec![], 1);
        data.upper_bound_evidence_ref = Some("orphaned-reference".to_string());
        assert_eq!(
            assess_independence(&data, &MockVerifier::default()).unwrap_err(),
            IndependenceError::UpperBoundEvidenceWithoutBound
        );
    }

    #[test]
    fn two_verified_origins_are_sufficient_even_without_upper_bound() {
        let data = input(vec![assertion("a", "a"), assertion("b", "b")], 2);
        let verifier = MockVerifier::default()
            .with("a", verified("root-a"))
            .with("b", verified("root-b"));
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Sufficient);
        assert_eq!(result.verified_independent_origins_lower_bound, 2);
        assert_eq!(result.possible_supporting_origins_upper_bound, None);
        assert_eq!(result.upper_bound_status, UpperBoundStatus::NotProvided);
    }

    #[test]
    fn aliases_and_reposts_resolve_to_one_canonical_origin() {
        let data = input(
            vec![
                assertion("original", "wire-story"),
                assertion("repost", "reposted-copy"),
                assertion("summary", "summary-of-repost"),
            ],
            2,
        );
        let verifier = MockVerifier::default()
            .with("original", verified("root-wire"))
            .with("repost", verified("root-wire"))
            .with("summary", verified("root-wire"));
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Indeterminate);
        assert_eq!(result.verified_independent_origins_lower_bound, 1);
        assert_eq!(result.duplicate_assertion_count, 2);
    }

    #[test]
    fn unknown_lineage_does_not_receive_an_invented_upper_bound() {
        let mut data = input(vec![assertion("a", "a")], 2);
        data.lineage_coverage = LineageCoverage::Unknown;
        let verifier = MockVerifier::default().with("a", verified("root-a"));
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Indeterminate);
        assert_eq!(result.possible_supporting_origins_upper_bound, None);
    }

    #[test]
    fn evidence_backed_upper_bound_can_prove_insufficiency() {
        let mut data = input(vec![assertion("a", "a")], 2);
        data.maximum_possible_supporting_origins = Some(1);
        data.upper_bound_evidence_ref = Some("inventory-proof:one-origin".into());
        let verifier = MockVerifier::default()
            .with("a", verified("root-a"))
            .with_upper_bound("inventory-proof:one-origin", UpperBoundVerification::Verified);
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Insufficient);
        assert_eq!(result.upper_bound_status, UpperBoundStatus::Verified);
        assert_eq!(result.possible_supporting_origins_upper_bound, Some(1));
    }

    #[test]
    fn unverified_and_invalid_assertions_never_increase_lower_bound() {
        let data = input(
            vec![
                assertion("valid", "valid"),
                assertion("unknown", "unknown"),
                assertion("forged", "forged"),
            ],
            2,
        );
        let verifier = MockVerifier::default()
            .with("valid", verified("root-a"))
            .with("unknown", OriginVerification::Unverified)
            .with("forged", OriginVerification::Invalid);
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.verified_independent_origins_lower_bound, 1);
        assert_eq!(result.unverified_assertion_count, 1);
        assert_eq!(result.invalid_assertion_count, 1);
        assert_eq!(result.decision, IndependenceDecision::Indeterminate);
    }

    #[test]
    fn complete_lineage_requires_an_upper_bound_with_evidence() {
        let mut data = input(vec![], 1);
        data.lineage_coverage = LineageCoverage::Complete;
        assert_eq!(
            assess_independence(&data, &MockVerifier::default()).unwrap_err(),
            IndependenceError::CompleteLineageMissingUpperBound
        );

        data.maximum_possible_supporting_origins = Some(0);
        assert_eq!(
            assess_independence(&data, &MockVerifier::default()).unwrap_err(),
            IndependenceError::UpperBoundMissingEvidence
        );
    }


    #[test]
    fn unverified_upper_bound_cannot_force_insufficiency() {
        let mut data = input(vec![assertion("a", "a")], 2);
        data.maximum_possible_supporting_origins = Some(1);
        data.upper_bound_evidence_ref = Some("untrusted-cap".into());
        let verifier = MockVerifier::default()
            .with("a", verified("root-a"))
            .with_upper_bound("untrusted-cap", UpperBoundVerification::Unverified);
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Indeterminate);
        assert_eq!(result.possible_supporting_origins_upper_bound, None);
        assert_eq!(result.upper_bound_status, UpperBoundStatus::Unverified);
    }

    #[test]
    fn invalid_upper_bound_cannot_force_insufficiency() {
        let mut data = input(vec![assertion("a", "a")], 2);
        data.maximum_possible_supporting_origins = Some(1);
        data.upper_bound_evidence_ref = Some("forged-cap".into());
        let verifier = MockVerifier::default()
            .with("a", verified("root-a"))
            .with_upper_bound("forged-cap", UpperBoundVerification::Invalid);
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Indeterminate);
        assert_eq!(result.upper_bound_status, UpperBoundStatus::Invalid);
    }

    #[test]
    fn inconsistent_upper_bound_is_rejected() {
        let mut data = input(vec![assertion("a", "a"), assertion("b", "b")], 2);
        data.maximum_possible_supporting_origins = Some(1);
        data.upper_bound_evidence_ref = Some("inventory-proof:one".into());
        let verifier = MockVerifier::default()
            .with("a", verified("root-a"))
            .with("b", verified("root-b"))
            .with_upper_bound("inventory-proof:one", UpperBoundVerification::Verified);
        assert_eq!(
            assess_independence(&data, &verifier).unwrap_err(),
            IndependenceError::UpperBoundBelowLowerBound {
                lower_bound: 2,
                upper_bound: 1
            }
        );
    }

    #[test]
    fn zero_threshold_is_rejected() {
        let data = input(vec![], 0);
        assert_eq!(
            assess_independence(&data, &MockVerifier::default()).unwrap_err(),
            IndependenceError::ZeroRequiredOrigins
        );
    }

    #[test]
    fn duplicate_assertion_id_with_conflicting_data_is_rejected() {
        let data = input(
            vec![assertion("same-id", "root-a"), assertion("same-id", "root-b")],
            1,
        );
        assert_eq!(
            assess_independence(&data, &MockVerifier::default()).unwrap_err(),
            IndependenceError::ConflictingDuplicateAssertionId
        );
    }

    #[test]
    fn complete_verified_inventory_produces_bounded_result() {
        let mut data = input(vec![assertion("a", "a"), assertion("b", "b")], 2);
        data.lineage_coverage = LineageCoverage::Complete;
        data.maximum_possible_supporting_origins = Some(2);
        data.upper_bound_evidence_ref = Some("lineage-closure:complete".into());
        let verifier = MockVerifier::default()
            .with("a", verified("root-a"))
            .with("b", verified("root-b"))
            .with_upper_bound("lineage-closure:complete", UpperBoundVerification::Verified);
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.decision, IndependenceDecision::Sufficient);
        assert_eq!(result.verified_independent_origins_lower_bound, 2);
        assert_eq!(result.possible_supporting_origins_upper_bound, Some(2));
        assert_eq!(result.upper_bound_status, UpperBoundStatus::Verified);
    }

    #[test]
    fn attestation_volume_is_not_an_input_to_independence() {
        // There is deliberately no attestation_count or reputation score in
        // EvidenceIndependenceInput: popularity cannot create origin evidence.
        let data = input(
            (0..100)
                .map(|index| assertion(&format!("echo-{index}"), "same-origin"))
                .collect(),
            2,
        );
        let mut verifier = MockVerifier::default();
        for index in 0..100 {
            verifier = verifier.with(&format!("echo-{index}"), verified("root-original"));
        }
        let result = assess_independence(&data, &verifier).unwrap();
        assert_eq!(result.verified_independent_origins_lower_bound, 1);
        assert_eq!(result.decision, IndependenceDecision::Indeterminate);
    }
}
