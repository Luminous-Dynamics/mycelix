#![deny(unsafe_code)]

//! Deterministic, host-independent reference semantics for employer WIL offers,
//! capacity commitments and one-learner placement agreements.
//!
//! This crate intentionally does not authenticate an issuer, mutate Holochain
//! state, allocate shared resources, settle payment or issue qualifications.
//! It validates the structure and conservative interpretation of source-owned
//! claims. External authority checks remain the responsibility of their owners.

use serde::Deserialize;
use std::collections::BTreeSet;

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SourceKind {
    WilOffer,
    GenericJobPosting,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum AuthorityStatus {
    Confirmed,
    Unknown,
    Revoked,
    NotAuthorized,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ScopeStatus {
    Confirmed,
    Unknown,
    Mismatch,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum EvidenceStatus {
    Current,
    Stale,
    Conflicting,
    Unknown,
    Revoked,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum OfferState {
    Draft,
    Submitted,
    Qualified,
    Suspended,
    Withdrawn,
    Expired,
    Suspended,
    Withdrawn,
    Revoked,
    Superseded,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum CommitmentState {
    Active,
    Suspended,
    Withdrawn,
    Expired,
    Revoked,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum FundingStatus {
    Confirmed,
    Pending,
    Unfunded,
    Unknown,
    NotRequired,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PaymentStatus {
    Paid,
    Pending,
    Unpaid,
    Unknown,
    NotApplicable,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum UnpaidReview {
    Approved,
    Pending,
    Rejected,
    NotApplicable,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SafetyStatus {
    Passed,
    Pending,
    Failed,
    Unknown,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SharedAllocationStatus {
    Allocated,
    Unallocated,
    Conflict,
    Unknown,
}

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Fixture {
    pub schema_version: String,
    pub fixture_id: String,
    pub evidence_class: String,
    pub cases: Vec<ContractCase>,
}

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ContractCase {
    pub case_id: String,
    pub source_kind: SourceKind,
    pub offer: Option<EmployerWILOfferV1>,
    pub related_offers: Vec<EmployerWILOfferV1>,
    pub commitments: Vec<WILCapacityCommitmentV1>,
    pub agreement: Option<WILPlacementAgreementV1>,
    pub as_of: String,
    pub expected: ExpectedEvaluation,
}

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct EmployerWILOfferV1 {
    pub offer_id: String,
    pub revision: String,
    pub lineage_id: String,
    pub issuer: IssuerReference,
    pub organization_id: String,
    pub state: OfferState,
    pub validity: OfferValidity,
    pub scope: OfferScope,
    pub capacity: OfferCapacity,
    pub support: OfferSupport,
    pub safety: OfferSafety,
    pub evidence: Vec<EvidenceReference>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct IssuerReference {
    pub issuer_id: String,
    pub organization_id: String,
    pub authority_status: AuthorityStatus,
    pub scope_status: ScopeStatus,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct OfferValidity {
    pub valid_from: String,
    pub valid_until: String,
    pub start_from: String,
    pub start_until: String,
    pub duration_weeks: u32,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct OfferScope {
    pub task_scope_id: String,
    pub qualification_route_id: String,
    pub taxonomy: TaxonomyReference,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct TaxonomyReference {
    pub system: String,
    pub version: String,
    pub code: String,
    pub mapping_status: String,
}

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct OfferCapacity {
    pub advertised_slots: u32,
    pub supervisor_hours_per_week: u32,
    pub required_supervisor_hours_per_learner_week: f64,
    pub equipment_slots: u32,
    pub learner_hours_per_week: f64,
    pub shared_resources: Vec<SharedResourceClaim>,
}

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SharedResourceClaim {
    pub resource_id: String,
    pub period: String,
    pub capacity: f64,
    pub unit: String,
    pub allocation_status: SharedAllocationStatus,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct OfferSupport {
    pub required: bool,
    pub funding_status: FundingStatus,
    pub support_model: String,
    pub payment_status: PaymentStatus,
    pub unpaid_review: UnpaidReview,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct OfferSafety {
    pub risk_review: SafetyStatus,
    pub induction: SafetyStatus,
    pub ppe: SafetyStatus,
    pub insurance: SafetyStatus,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct EvidenceReference {
    #[serde(rename = "ref")]
    pub reference: String,
    pub status: EvidenceStatus,
    pub revision: String,
}

// An offer can be qualified without any employer commitment. This object is
// the only source of committed quantity and is bound to one exact offer revision.
#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct WILCapacityCommitmentV1 {
    pub commitment_id: String,
    pub offer_id: String,
    pub offer_revision: String,
    pub issuer_id: String,
    pub authority_status: AuthorityStatus,
    pub committed_slots: u32,
    pub state: CommitmentState,
    pub period: CommitmentPeriod,
    pub source_revision: String,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct CommitmentPeriod {
    pub start_date: String,
    pub end_date: String,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum AgreementConsent {
    AllPartiesConfirmed,
    Pending,
    Declined,
    Withdrawn,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum AgreementStatus {
    Proposed,
    Accepted,
    Started,
    Interrupted,
    Completed,
    Terminated,
    Disputed,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PlacementEventState {
    Reserved,
    Accepted,
    Started,
    Interrupted,
    Completed,
    Assessed,
    Qualified,
    PaidWorkStarted,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct WILPlacementAgreementV1 {
    pub agreement_id: String,
    pub offer_id: String,
    pub offer_revision: String,
    pub employer_id: String,
    pub learner_ref: String,
    pub mentor_ref: String,
    pub consent: AgreementConsent,
    pub status: AgreementStatus,
    pub event_states: Vec<PlacementEventState>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Disposition {
    Qualified,
    QualifiedPartial,
    QualifiedUncommitted,
    NotWilOffer,
    HoldAuthority,
    HoldSafety,
    HoldSupport,
    RequiresPortfolioAllocation,
    Deduplicated,
    Expired,
    Revoked,
    LifecycleSeparation,
    ExpressionOnly,
    Indeterminate,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ExpectedEvaluation {
    pub disposition: Disposition,
    pub qualified_slots: Option<u32>,
    pub committed_slots: Option<u32>,
    pub started_slots: u32,
    pub completed_slots: u32,
    pub qualified_outcomes: u32,
    pub paid_work_starts: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Evaluation {
    pub disposition: Disposition,
    pub qualified_slots: Option<u32>,
    pub committed_slots: Option<u32>,
    pub started_slots: u32,
    pub completed_slots: u32,
    pub qualified_outcomes: u32,
    pub paid_work_starts: u32,
}

impl Evaluation {
    fn blocked(disposition: Disposition) -> Self {
        let (qualified_slots, committed_slots) = match &disposition {
            Disposition::Indeterminate | Disposition::RequiresPortfolioAllocation => (None, None),
            _ => (Some(0), Some(0)),
        };
        Self {
            disposition,
            qualified_slots,
            committed_slots,
            started_slots: 0,
            completed_slots: 0,
            qualified_outcomes: 0,
            paid_work_starts: 0,
        }
    }

    fn numeric(
        disposition: Disposition,
        qualified_slots: u32,
        committed_slots: u32,
    ) -> Self {
        Self {
            disposition,
            qualified_slots: Some(qualified_slots),
            committed_slots: Some(committed_slots),
            started_slots: 0,
            completed_slots: 0,
            qualified_outcomes: 0,
            paid_work_starts: 0,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ContractError {
    EmptyIdentifier(&'static str),
    OfferRevisionMismatch,
    CommitmentUnavailable,
    OfferNotStartReady,
    EmployerOrganizationMismatch,
    MissingConsent,
    StartWithoutAcceptance,
    CompletionWithoutStart,
    AssessmentWithoutCompletion,
    QualificationWithoutAuthorityEvidence,
    PaidWorkWithoutFinanceEvidence,
    EventOrderInvalid,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OutcomeIssuerRole {
    CompetentQualificationAuthority,
    FinanceSettlementOwner,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OutcomeProof {
    pub issuer_role: OutcomeIssuerRole,
    pub evidence_status: EvidenceStatus,
    pub authority_status: AuthorityStatus,
}

/// Evaluate a complete aggregate offer/commitment case.
///
/// Unknown, stale, conflicting and revoked evidence never becomes a numeric
/// estimate. Shared-resource conflicts are returned to the one portfolio
/// allocator; this function never allocates them.
pub fn evaluate_case(case: &ContractCase) -> Evaluation {
    if case.source_kind != SourceKind::WilOffer {
        return Evaluation::numeric(Disposition::NotWilOffer, 0, 0);
    }

    let Some(primary_offer) = case.offer.as_ref() else {
        return Evaluation::numeric(Disposition::NotWilOffer, 0, 0);
    };

    if !commitment_ids_are_consistent(&case.commitments) {
        return Evaluation::blocked(Disposition::Indeterminate);
    }

    let mut offers: Vec<&EmployerWILOfferV1> = vec![primary_offer];
    offers.extend(case.related_offers.iter());

    // Canonical ordering makes duplicate-lineage handling independent of the
    // order in which broker projections arrive.
    offers.sort_by(|left, right| {
        left.lineage_id
            .cmp(&right.lineage_id)
            .then_with(|| left.offer_id.cmp(&right.offer_id))
    });

    let mut seen_lineages = BTreeSet::new();
    let mut seen_duplicate = false;
    let mut advertised_total = 0_u32;
    let mut qualified_total = 0_u32;
    let mut committed_total = 0_u32;
    let mut found_offer = false;

    for offer in offers {
        if !seen_lineages.insert(offer.lineage_id.clone()) {
            seen_duplicate = true;
            continue;
        }
        found_offer = true;

        match evaluate_offer(offer, &case.commitments, &case.as_of) {
            OfferEvaluation::Eligible {
                advertised_slots,
                qualified_slots,
                committed_slots,
            } => {
                let Some(next_advertised) = advertised_total.checked_add(advertised_slots) else {
                    return Evaluation::blocked(Disposition::Indeterminate);
                };
                advertised_total = next_advertised;
                let Some(next_qualified) = qualified_total.checked_add(qualified_slots) else {
                    return Evaluation::blocked(Disposition::Indeterminate);
                };
                let Some(next_committed) = committed_total.checked_add(committed_slots) else {
                    return Evaluation::blocked(Disposition::Indeterminate);
                };
                qualified_total = next_qualified;
                committed_total = next_committed;
            }
            OfferEvaluation::Blocked(Disposition::ExpressionOnly) => {
                return Evaluation::numeric(Disposition::ExpressionOnly, 0, 0);
            }
            OfferEvaluation::Blocked(disposition) => {
                return Evaluation::blocked(disposition);
            }
        }
    }

    if !found_offer {
        return Evaluation::numeric(Disposition::NotWilOffer, 0, 0);
    }

    let mut disposition = if seen_duplicate && committed_total > 0 {
        Disposition::Deduplicated
    } else if committed_total == 0 && qualified_total > 0 {
        if case.offer.as_ref().is_some_and(|offer| {
            offer.state == OfferState::Submitted || offer.state == OfferState::Draft
        }) {
            Disposition::ExpressionOnly
        } else {
            Disposition::QualifiedUncommitted
        }
    } else if qualified_total < advertised_total || committed_total < qualified_total {
        Disposition::QualifiedPartial
    } else {
        Disposition::Qualified
    };

    let mut evaluation = Evaluation::numeric(disposition.clone(), qualified_total, committed_total);

    if let Some(agreement) = case.agreement.as_ref() {
        if validate_agreement(
            agreement,
            primary_offer,
            &case.commitments,
            &case.as_of,
        )
        .is_err()
        {
            return Evaluation::blocked(Disposition::Indeterminate);
        }

        let has_started = agreement.event_states.contains(&PlacementEventState::Started);
        let has_completed = agreement.event_states.contains(&PlacementEventState::Completed);
        if has_started {
            evaluation.started_slots = 1;
            disposition = Disposition::LifecycleSeparation;
        }
        if has_completed {
            evaluation.completed_slots = 1;
            disposition = Disposition::LifecycleSeparation;
        }
    }

    evaluation.disposition = disposition;
    evaluation
}

enum OfferEvaluation {
    Eligible {
        advertised_slots: u32,
        qualified_slots: u32,
        committed_slots: u32,
    },
    Blocked(Disposition),
}

fn evaluate_offer(
    offer: &EmployerWILOfferV1,
    commitments: &[WILCapacityCommitmentV1],
    as_of: &str,
) -> OfferEvaluation {
    match &offer.state {
        OfferState::Draft | OfferState::Submitted => {
            return OfferEvaluation::Blocked(Disposition::ExpressionOnly);
        }
        OfferState::Revoked => {
            return OfferEvaluation::Blocked(Disposition::Revoked);
        }
        OfferState::Expired | OfferState::Superseded => {
            return OfferEvaluation::Blocked(Disposition::Expired);
        }
        OfferState::Suspended => {
            return OfferEvaluation::Blocked(Disposition::Suspended);
        }
        OfferState::Withdrawn => {
            return OfferEvaluation::Blocked(Disposition::Withdrawn);
        }
        OfferState::Qualified => {}
    }

    if offer.issuer.authority_status == AuthorityStatus::Revoked
        || offer.evidence.iter().any(|e| e.status == EvidenceStatus::Revoked)
    {
        return OfferEvaluation::Blocked(Disposition::Revoked);
    }
    if offer.issuer.authority_status == AuthorityStatus::Unknown
        || offer.issuer.scope_status == ScopeStatus::Unknown
        || offer.evidence.iter().any(|e| {
            matches!(
                e.status,
                EvidenceStatus::Unknown | EvidenceStatus::Stale | EvidenceStatus::Conflicting
            )
        })
    {
        return OfferEvaluation::Blocked(Disposition::Indeterminate);
    }
    if offer.issuer.authority_status != AuthorityStatus::Confirmed
        || offer.issuer.scope_status != ScopeStatus::Confirmed
        || offer.issuer.organization_id != offer.organization_id
    {
        return OfferEvaluation::Blocked(Disposition::HoldAuthority);
    }

    if as_of < offer.validity.valid_from.as_str()
        || as_of > offer.validity.valid_until.as_str()
    {
        return OfferEvaluation::Blocked(Disposition::Expired);
    }

    if !all_safety_passed(&offer.safety) {
        return OfferEvaluation::Blocked(Disposition::HoldSafety);
    }
    if offer.support.required
        && (offer.support.funding_status != FundingStatus::Confirmed
            || offer.support.payment_status != PaymentStatus::Paid)
    {
        return OfferEvaluation::Blocked(Disposition::HoldSupport);
    }
    if offer.support.support_model == "unpaid_authorized"
        && offer.support.unpaid_review != UnpaidReview::Approved
    {
        return OfferEvaluation::Blocked(Disposition::HoldSupport);
    }

    if offer.capacity.shared_resources.iter().any(|resource| {
        resource.allocation_status != SharedAllocationStatus::Allocated
    }) {
        return OfferEvaluation::Blocked(Disposition::RequiresPortfolioAllocation);
    }

    let ratio = offer
        .capacity
        .required_supervisor_hours_per_learner_week;
    if !ratio.is_finite() || ratio <= 0.0 {
        return OfferEvaluation::Blocked(Disposition::Indeterminate);
    }

    let supervisor_limit =
        (offer.capacity.supervisor_hours_per_week as f64 / ratio).floor() as u32;
    let qualified_slots = offer
        .capacity
        .advertised_slots
        .min(supervisor_limit)
        .min(offer.capacity.equipment_slots);

    let mut matching_commitments: Vec<&WILCapacityCommitmentV1> = commitments
        .iter()
        .filter(|commitment| {
            commitment.offer_id == offer.offer_id
                && commitment.offer_revision == offer.revision
        })
        .collect();
    matching_commitments.sort_by(|left, right| left.commitment_id.cmp(&right.commitment_id));

    let mut seen_commitment_ids = BTreeSet::new();
    let mut active_quantity = 0_u32;

    for commitment in matching_commitments {
        if !seen_commitment_ids.insert(commitment.commitment_id.clone()) {
            continue;
        }
        if commitment.issuer_id != offer.issuer.issuer_id {
            return OfferEvaluation::Blocked(Disposition::HoldAuthority);
        }
        match &commitment.authority_status {
            AuthorityStatus::Revoked => {
                return OfferEvaluation::Blocked(Disposition::Revoked);
            }
            AuthorityStatus::Unknown => {
                return OfferEvaluation::Blocked(Disposition::Indeterminate);
            }
            AuthorityStatus::NotAuthorized => {
                return OfferEvaluation::Blocked(Disposition::HoldAuthority);
            }
            AuthorityStatus::Confirmed => {}
        }
        match &commitment.state {
            CommitmentState::Revoked => {
                return OfferEvaluation::Blocked(Disposition::Revoked);
            }
            CommitmentState::Expired => {
                return OfferEvaluation::Blocked(Disposition::Expired);
            }
            CommitmentState::Suspended => {
                return OfferEvaluation::Blocked(Disposition::Suspended);
            }
            CommitmentState::Withdrawn => {}
            CommitmentState::Active => {
                if as_of < commitment.period.start_date.as_str()
                    || as_of > commitment.period.end_date.as_str()
                {
                    continue;
                }
                let Some(next) = active_quantity.checked_add(commitment.committed_slots) else {
                    return OfferEvaluation::Blocked(Disposition::Indeterminate);
                };
                active_quantity = next;
            }
        }
    }

    let committed_slots = qualified_slots.min(active_quantity);
    OfferEvaluation::Eligible {
        advertised_slots: offer.capacity.advertised_slots,
        qualified_slots,
        committed_slots,
    }
}

fn commitment_ids_are_consistent(commitments: &[WILCapacityCommitmentV1]) -> bool {
    let mut seen: std::collections::BTreeMap<&str, &WILCapacityCommitmentV1> =
        std::collections::BTreeMap::new();

    for commitment in commitments {
        if let Some(previous) = seen.get(commitment.commitment_id.as_str()) {
            if *previous != commitment {
                return false;
            }
        } else {
            seen.insert(commitment.commitment_id.as_str(), commitment);
        }
    }
    true
}

fn all_safety_passed(safety: &OfferSafety) -> bool {
    safety.risk_review == SafetyStatus::Passed
        && safety.induction == SafetyStatus::Passed
        && safety.ppe == SafetyStatus::Passed
        && safety.insurance == SafetyStatus::Passed
}

/// Validate the one-learner agreement against an exact employer offer and
/// active capacity commitment. Identity and signature verification remain
/// external; this checks the cross-record binding and state ordering.
pub fn validate_agreement(
    agreement: &WILPlacementAgreementV1,
    offer: &EmployerWILOfferV1,
    commitments: &[WILCapacityCommitmentV1],
    as_of: &str,
) -> Result<(), ContractError> {
    if agreement.agreement_id.is_empty() {
        return Err(ContractError::EmptyIdentifier("agreement_id"));
    }
    if agreement.learner_ref.is_empty() {
        return Err(ContractError::EmptyIdentifier("learner_ref"));
    }
    if agreement.mentor_ref.is_empty() {
        return Err(ContractError::EmptyIdentifier("mentor_ref"));
    }
    if agreement.offer_id != offer.offer_id || agreement.offer_revision != offer.revision {
        return Err(ContractError::OfferRevisionMismatch);
    }
    if agreement.employer_id != offer.organization_id {
        return Err(ContractError::EmployerOrganizationMismatch);
    }
    if agreement.consent != AgreementConsent::AllPartiesConfirmed {
        return Err(ContractError::MissingConsent);
    }

    let unpaid_review_ok = offer.support.support_model != "unpaid_authorized"
        || offer.support.unpaid_review == UnpaidReview::Approved;
    let offer_is_start_ready = offer.state == OfferState::Qualified
        && offer.issuer.authority_status == AuthorityStatus::Confirmed
        && offer.issuer.scope_status == ScopeStatus::Confirmed
        && offer.issuer.organization_id == offer.organization_id
        && offer.validity.valid_from.as_str() <= as_of
        && offer.validity.valid_until.as_str() >= as_of
        && all_safety_passed(&offer.safety)
        && unpaid_review_ok
        && (!offer.support.required
            || (offer.support.funding_status == FundingStatus::Confirmed
                && offer.support.payment_status == PaymentStatus::Paid))
        && offer
            .evidence
            .iter()
            .all(|evidence| evidence.status == EvidenceStatus::Current);

    if !offer_is_start_ready {
        return Err(ContractError::OfferNotStartReady);
    }

    if !commitment_ids_are_consistent(commitments) {
        return Err(ContractError::CommitmentUnavailable);
    }

    let has_matching_commitment = commitments.iter().any(|commitment| {
        commitment.offer_id == agreement.offer_id
            && commitment.offer_revision == agreement.offer_revision
            && commitment.issuer_id == offer.issuer.issuer_id
            && commitment.authority_status == AuthorityStatus::Confirmed
            && commitment.state == CommitmentState::Active
            && commitment.committed_slots > 0
            && commitment.period.start_date.as_str() <= as_of
            && commitment.period.end_date.as_str() >= as_of
    });
    if !has_matching_commitment {
        return Err(ContractError::CommitmentUnavailable);
    }

    validate_event_order(&agreement.event_states)?;

    let has_accepted = agreement.event_states.contains(&PlacementEventState::Accepted);
    let has_started = agreement.event_states.contains(&PlacementEventState::Started);
    let has_interrupted = agreement.event_states.contains(&PlacementEventState::Interrupted);
    let has_completed = agreement.event_states.contains(&PlacementEventState::Completed);
    let latest_lifecycle_event = agreement.event_states.iter().rev().find(|event| {
        let event = *event;
        event == &PlacementEventState::Reserved
            || event == &PlacementEventState::Accepted
            || event == &PlacementEventState::Started
            || event == &PlacementEventState::Interrupted
            || event == &PlacementEventState::Completed
    });
    let latest_is_reserved = latest_lifecycle_event == Some(&PlacementEventState::Reserved);
    let latest_is_accepted = latest_lifecycle_event == Some(&PlacementEventState::Accepted);
    let latest_is_started = latest_lifecycle_event == Some(&PlacementEventState::Started);
    let latest_is_interrupted = latest_lifecycle_event == Some(&PlacementEventState::Interrupted);
    let latest_is_completed = latest_lifecycle_event == Some(&PlacementEventState::Completed);

    match &agreement.status {
        AgreementStatus::Proposed
            if !has_accepted
                && !has_started
                && !has_interrupted
                && !has_completed
                && (latest_lifecycle_event.is_none() || latest_is_reserved) => {}
        AgreementStatus::Accepted
            if has_accepted && !has_started && latest_is_accepted => {}
        AgreementStatus::Started
            if has_accepted && has_started && latest_is_started => {}
        AgreementStatus::Interrupted
            if has_started && has_interrupted && latest_is_interrupted => {}
        AgreementStatus::Completed if has_completed && latest_is_completed => {}
        AgreementStatus::Terminated | AgreementStatus::Disputed => {}
        _ => return Err(ContractError::EventOrderInvalid),
    }

    Ok(())
}

fn validate_event_order(events: &[PlacementEventState]) -> Result<(), ContractError> {
    let mut reserved = false;
    let mut accepted = false;
    let mut active = false;
    let mut completed = false;
    let mut assessed = false;
    let mut qualified = false;
    let mut paid_work_started = false;

    for event in events {
        match event {
            PlacementEventState::Reserved => {
                if reserved || accepted || active || completed {
                    return Err(ContractError::EventOrderInvalid);
                }
                reserved = true;
            }
            PlacementEventState::Accepted => {
                if accepted || active || completed {
                    return Err(ContractError::EventOrderInvalid);
                }
                accepted = true;
            }
            PlacementEventState::Started => {
                if !accepted {
                    return Err(ContractError::StartWithoutAcceptance);
                }
                if active || completed {
                    return Err(ContractError::EventOrderInvalid);
                }
                active = true;
            }
            PlacementEventState::Interrupted => {
                if !active {
                    return Err(ContractError::EventOrderInvalid);
                }
                active = false;
            }
            PlacementEventState::Completed => {
                if !active {
                    return Err(ContractError::CompletionWithoutStart);
                }
                active = false;
                completed = true;
            }
            PlacementEventState::Assessed => {
                if !completed {
                    return Err(ContractError::AssessmentWithoutCompletion);
                }
                if assessed {
                    return Err(ContractError::EventOrderInvalid);
                }
                assessed = true;
            }
            PlacementEventState::Qualified => {
                if !assessed {
                    return Err(ContractError::QualificationWithoutAuthorityEvidence);
                }
                if qualified {
                    return Err(ContractError::EventOrderInvalid);
                }
                qualified = true;
            }
            PlacementEventState::PaidWorkStarted => {
                if !completed || paid_work_started {
                    return Err(ContractError::EventOrderInvalid);
                }
                paid_work_started = true;
            }
        }
    }

    Ok(())
}


/// A qualification or payment event is a claim by a separate owner. The WIL
/// lifecycle alone cannot promote it into a qualification or paid-work outcome.
pub fn validate_outcome_proofs(
    events: &[PlacementEventState],
    qualification_proof: Option<&OutcomeProof>,
    payment_proof: Option<&OutcomeProof>,
) -> Result<(), ContractError> {
    validate_event_order(events)?;

    if events.contains(&PlacementEventState::Qualified) {
        let Some(proof) = qualification_proof else {
            return Err(ContractError::QualificationWithoutAuthorityEvidence);
        };
        if proof.issuer_role != OutcomeIssuerRole::CompetentQualificationAuthority
            || proof.evidence_status != EvidenceStatus::Current
            || proof.authority_status != AuthorityStatus::Confirmed
        {
            return Err(ContractError::QualificationWithoutAuthorityEvidence);
        }
    }

    if events.contains(&PlacementEventState::PaidWorkStarted) {
        let Some(proof) = payment_proof else {
            return Err(ContractError::PaidWorkWithoutFinanceEvidence);
        };
        if proof.issuer_role != OutcomeIssuerRole::FinanceSettlementOwner
            || proof.evidence_status != EvidenceStatus::Current
            || proof.authority_status != AuthorityStatus::Confirmed
        {
            return Err(ContractError::PaidWorkWithoutFinanceEvidence);
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture() -> Fixture {
        serde_json::from_str(include_str!(
            "../../../contracts/craft_wil_offer_contract_v1.json"
        ))
        .expect("the checked-in WIL fixture must deserialize")
    }

    fn find_case(fixture: &Fixture, case_id: &str) -> &ContractCase {
        fixture
            .cases
            .iter()
            .find(|case| case.case_id == case_id)
            .expect("case must exist")
    }

    #[test]
    fn all_frozen_cases_match_the_reference_evaluator() {
        let fixture = fixture();
        assert_eq!(fixture.schema_version, "1.0.0");
        assert_eq!(fixture.evidence_class, "SYNTHETIC_TEST_ONLY");
        assert_eq!(fixture.cases.len(), 20);

        for case in &fixture.cases {
            let actual = evaluate_case(case);
            assert_eq!(actual.disposition, case.expected.disposition, "{}", case.case_id);
            assert_eq!(actual.qualified_slots, case.expected.qualified_slots, "{}", case.case_id);
            assert_eq!(actual.committed_slots, case.expected.committed_slots, "{}", case.case_id);
            assert_eq!(actual.started_slots, case.expected.started_slots, "{}", case.case_id);
            assert_eq!(actual.completed_slots, case.expected.completed_slots, "{}", case.case_id);
            assert_eq!(
                actual.qualified_outcomes,
                case.expected.qualified_outcomes,
                "{}",
                case.case_id
            );
            assert_eq!(actual.paid_work_starts, case.expected.paid_work_starts, "{}", case.case_id);
        }
    }

    #[test]
    fn supervisor_hours_cap_advertised_slots() {
        let fixture = fixture();
        let actual = evaluate_case(find_case(&fixture, "CW-04"));
        assert_eq!(actual.qualified_slots, Some(2));
        assert_eq!(actual.committed_slots, Some(2));
    }

    #[test]
    fn duplicate_lineage_is_counted_once_and_is_order_invariant() {
        let mut case = find_case(&fixture(), "CW-07").clone();
        let baseline = evaluate_case(&case);
        case.related_offers.reverse();
        case.commitments.reverse();
        let reversed = evaluate_case(&case);
        assert_eq!(baseline, reversed);
        assert_eq!(baseline.disposition, Disposition::Deduplicated);
        assert_eq!(baseline.committed_slots, Some(6));
    }

    #[test]
    fn qualified_offer_without_commitment_is_not_supply() {
        let actual = evaluate_case(find_case(&fixture(), "CW-14"));
        assert_eq!(actual.disposition, Disposition::QualifiedUncommitted);
        assert_eq!(actual.qualified_slots, Some(6));
        assert_eq!(actual.committed_slots, Some(0));
    }

    #[test]
    fn unknown_source_evidence_stays_indeterminate() {
        let actual = evaluate_case(find_case(&fixture(), "CW-13"));
        assert_eq!(actual.disposition, Disposition::Indeterminate);
        assert_eq!(actual.qualified_slots, None);
        assert_eq!(actual.committed_slots, None);
    }

    #[test]
    fn shared_resource_conflict_defers_to_portfolio_allocator() {
        let actual = evaluate_case(find_case(&fixture(), "CW-08"));
        assert_eq!(actual.disposition, Disposition::RequiresPortfolioAllocation);
        assert_eq!(actual.committed_slots, None);
    }

    #[test]
    fn expression_of_interest_is_never_committed_capacity() {
        let actual = evaluate_case(find_case(&fixture(), "CW-12"));
        assert_eq!(actual.disposition, Disposition::ExpressionOnly);
        assert_eq!(actual.committed_slots, Some(0));
    }

    #[test]
    fn pending_required_support_payment_blocks_capacity() {
        let actual = evaluate_case(find_case(&fixture(), "CW-17"));
        assert_eq!(actual.disposition, Disposition::HoldSupport);
        assert_eq!(actual.committed_slots, Some(0));
    }

    #[test]
    fn stale_commitment_revision_does_not_authorize_capacity() {
        let actual = evaluate_case(find_case(&fixture(), "CW-18"));
        assert_eq!(actual.disposition, Disposition::QualifiedUncommitted);
        assert_eq!(actual.qualified_slots, Some(6));
        assert_eq!(actual.committed_slots, Some(0));
    }

    #[test]
    fn identical_commitment_replay_is_idempotent() {
        let actual = evaluate_case(find_case(&fixture(), "CW-19"));
        assert_eq!(actual.disposition, Disposition::Qualified);
        assert_eq!(actual.committed_slots, Some(6));
    }

    #[test]
    fn conflicting_reuse_of_commitment_id_is_indeterminate() {
        let actual = evaluate_case(find_case(&fixture(), "CW-20"));
        assert_eq!(actual.disposition, Disposition::Indeterminate);
        assert_eq!(actual.committed_slots, None);
    }

    #[test]
    fn one_learner_agreement_is_bound_to_exact_employer_and_offer_revision() {
        let fixture = fixture();
        let case = find_case(&fixture, "CW-10");
        let offer = case.offer.as_ref().expect("offer exists");
        let agreement = case.agreement.as_ref().expect("agreement exists");
        validate_agreement(agreement, offer, &case.commitments, &case.as_of)
            .expect("agreement is valid");

        let mut forged = agreement.clone();
        forged.employer_id = "different-organization".to_string();
        assert_eq!(
            validate_agreement(&forged, offer, &case.commitments, &case.as_of),
            Err(ContractError::EmployerOrganizationMismatch)
        );

        let mut stale_revision = agreement.clone();
        stale_revision.offer_revision = "old-revision".to_string();
        assert_eq!(
            validate_agreement(&stale_revision, offer, &case.commitments, &case.as_of),
            Err(ContractError::OfferRevisionMismatch)
        );
    }

    #[test]
    fn agreement_start_requires_current_offer_and_commitment() {
        let fixture = fixture();
        let case = find_case(&fixture, "CW-10");
        let offer = case.offer.as_ref().expect("offer exists");
        let agreement = case.agreement.as_ref().expect("agreement exists");

        let mut no_payment = offer.clone();
        no_payment.support.payment_status = PaymentStatus::Pending;
        assert_eq!(
            validate_agreement(
                agreement,
                &no_payment,
                &case.commitments,
                &case.as_of
            ),
            Err(ContractError::OfferNotStartReady)
        );

        let mut expired_commitments = case.commitments.clone();
        expired_commitments[0].period.end_date = "2026-12-31".to_string();
        assert_eq!(
            validate_agreement(
                agreement,
                offer,
                &expired_commitments,
                &case.as_of
            ),
            Err(ContractError::CommitmentUnavailable)
        );
    }

    #[test]
    fn interruption_can_be_restarted_without_creating_a_second_learner() {
        let events = [
            PlacementEventState::Reserved,
            PlacementEventState::Accepted,
            PlacementEventState::Started,
            PlacementEventState::Interrupted,
            PlacementEventState::Started,
            PlacementEventState::Completed,
        ];
        assert_eq!(validate_event_order(&events), Ok(()));
    }

    #[test]
    fn started_placement_requires_prior_acceptance() {
        let events = [PlacementEventState::Started];
        assert_eq!(
            validate_event_order(&events),
            Err(ContractError::StartWithoutAcceptance)
        );
    }

    #[test]
    fn completed_placement_requires_a_start() {
        let events = [
            PlacementEventState::Reserved,
            PlacementEventState::Accepted,
            PlacementEventState::Completed,
        ];
        assert_eq!(
            validate_event_order(&events),
            Err(ContractError::CompletionWithoutStart)
        );
    }

    #[test]
    fn qualification_cannot_be_inferred_from_wil_completion() {
        let events = [
            PlacementEventState::Accepted,
            PlacementEventState::Started,
            PlacementEventState::Completed,
            PlacementEventState::Assessed,
            PlacementEventState::Qualified,
        ];
        assert_eq!(
            validate_outcome_proofs(&events, None, None),
            Err(ContractError::QualificationWithoutAuthorityEvidence)
        );

        let proof = OutcomeProof {
            issuer_role: OutcomeIssuerRole::CompetentQualificationAuthority,
            evidence_status: EvidenceStatus::Current,
            authority_status: AuthorityStatus::Confirmed,
        };
        assert_eq!(validate_outcome_proofs(&events, Some(&proof), None), Ok(()));
    }

    #[test]
    fn paid_work_requires_finance_owned_evidence() {
        let events = [
            PlacementEventState::Accepted,
            PlacementEventState::Started,
            PlacementEventState::PaidWorkStarted,
        ];
        assert_eq!(
            validate_outcome_proofs(&events, None, None),
            Err(ContractError::PaidWorkWithoutFinanceEvidence)
        );

        let proof = OutcomeProof {
            issuer_role: OutcomeIssuerRole::FinanceSettlementOwner,
            evidence_status: EvidenceStatus::Current,
            authority_status: AuthorityStatus::Confirmed,
        };
        assert_eq!(validate_outcome_proofs(&events, None, Some(&proof)), Ok(()));
    }
}
