#![deny(unsafe_code)]

//! Host-independent policy reference evaluator for organization-scoped
//! membership and delegated action grants.
//!
//! This crate does not authenticate signatures, query Holochain, establish
//! legal-entity status, or mutate Identity state. It evaluates the structured
//! results returned by those trusted source owners. Unknown proof state stays
//! indeterminate rather than being treated as active.

use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SourceStatus {
    Available,
    Unavailable,
    Conflicting,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ControlStatus {
    Confirmed,
    Unknown,
    Revoked,
    Unestablished,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ProofStatus {
    Verified,
    Unknown,
    Invalid,
    Expired,
    Revoked,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum MemberStatus {
    Active,
    Suspended,
    Revoked,
    Unknown,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum EvidenceStatus {
    Current,
    Stale,
    Conflicting,
    Unknown,
    Revoked,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum GrantStatus {
    Active,
    Suspended,
    Revoked,
    Superseded,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum KeyStatus {
    Active,
    Expired,
    Revoked,
    Unknown,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SignatureStatus {
    Verified,
    Invalid,
    Unknown,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ScopeMode {
    Enumerated,
    AllInOrganization,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ResourceScope {
    pub scope_mode: ScopeMode,
    pub programme_ids: Vec<String>,
    pub task_scope_ids: Vec<String>,
    pub qualification_route_ids: Vec<String>,
    pub site_ids: Vec<String>,
    pub regions: Vec<String>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct OrganizationPrincipalV1 {
    pub organization_id: String,
    pub control_status: ControlStatus,
    pub control_policy_id: String,
    pub control_policy_revision: String,
    pub authority_epoch: u64,
    pub control_key_id: String,
    pub control_key_status: KeyStatus,
    pub control_proof_ref: String,
    pub control_valid_from: String,
    pub control_valid_until: String,
    pub control_proof_status: ProofStatus,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct OrganizationMembershipV1 {
    pub membership_id: String,
    pub organization_id: String,
    pub actor_did: String,
    pub actor_key_id: String,
    pub actor_key_status: KeyStatus,
    pub role_id: String,
    pub status: MemberStatus,
    pub valid_from: String,
    pub valid_until: String,
    pub evidence_status: EvidenceStatus,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct IssuerControlProof {
    pub organization_id: String,
    pub issuer_key_id: String,
    pub control_policy_id: String,
    pub control_policy_revision: String,
    pub authority_epoch: u64,
    pub proof_ref: String,
    pub status: ProofStatus,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct OrganizationAuthorityGrantV1 {
    pub grant_id: String,
    pub revision: String,
    pub organization_id: String,
    pub actor_did: String,
    pub actor_key_id: String,
    pub membership_id: String,
    pub role_id: String,
    pub actions: Vec<String>,
    pub scope: ResourceScope,
    pub valid_from: String,
    pub valid_until: String,
    pub status: GrantStatus,
    pub issuer_control_proof: IssuerControlProof,
    /// Signer key ID recovered by the trusted Identity verifier over the canonical grant bytes.
    pub signature_signer_key_id: String,
    pub issuer_key_status: KeyStatus,
    /// Verification result from Identity; this crate does not verify cryptographic signatures.
    pub signature_status: SignatureStatus,
    pub sequence: u64,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum DelegationStatus {
    Active,
    Suspended,
    Revoked,
    Unknown,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct DelegatedAuthorityGrantV1 {
    pub delegation_id: String,
    pub parent_grant_id: String,
    pub organization_id: String,
    pub delegator_did: String,
    pub delegator_key_id: String,
    pub delegatee_did: String,
    pub delegatee_membership_id: String,
    pub delegatee_role_id: String,
    pub actions: Vec<String>,
    pub scope: ResourceScope,
    pub valid_from: String,
    pub valid_until: String,
    pub status: DelegationStatus,
    /// Signer key ID recovered by the trusted Identity verifier over the canonical delegation bytes.
    pub signature_signer_key_id: String,
    /// Verification result from Identity; this crate does not verify cryptographic signatures.
    pub signature_status: SignatureStatus,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct RequestedScope {
    pub programme_id: String,
    pub task_scope_id: String,
    pub qualification_route_id: String,
    pub site_id: String,
    pub region: String,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct AuthorizationRequest {
    pub organization_id: String,
    pub actor_did: String,
    pub actor_key_id: String,
    pub action: String,
    pub scope: RequestedScope,
    pub payload_digest: String,
    pub sequence: u64,
    pub idempotency_key: String,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct PriorReceipt {
    pub idempotency_key: String,
    pub payload_digest: String,
    pub organization_id: String,
    pub actor_did: String,
    pub actor_key_id: String,
    pub action: String,
    pub scope: RequestedScope,
    pub sequence: u64,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ReplayState {
    pub idempotency_key: String,
    pub payload_digest: String,
    pub last_accepted_sequence: u64,
    pub prior_receipts: Vec<PriorReceipt>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct AuthorityCase {
    pub case_id: String,
    pub as_of: String,
    pub source_status: SourceStatus,
    pub organization: OrganizationPrincipalV1,
    pub membership: OrganizationMembershipV1,
    pub grant: OrganizationAuthorityGrantV1,
    pub duplicate_grants: Vec<OrganizationAuthorityGrantV1>,
    pub delegation: Option<DelegatedAuthorityGrantV1>,
    pub delegated_membership: Option<OrganizationMembershipV1>,
    pub request: AuthorizationRequest,
    pub replay: ReplayState,
    pub expected: ExpectedDecision,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Disposition {
    Authorized,
    Denied,
    Expired,
    Revoked,
    Suspended,
    ScopeMismatch,
    InvalidDelegation,
    IdempotentReplay,
    ReplayConflict,
    SequenceConflict,
    Indeterminate,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ExpectedDecision {
    pub disposition: Disposition,
    pub reason: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AuthorizationDecision {
    pub disposition: Disposition,
}

fn decision(disposition: Disposition) -> AuthorizationDecision {
    AuthorizationDecision { disposition }
}

/// Evaluate one request at a declared receipt time.
///
/// This is a policy reference, not the signature/control proof verifier.
/// Callers must populate proof statuses only from the respective trusted
/// Identity verification functions, not from user-controlled request fields.
pub fn evaluate_case(case: &AuthorityCase) -> AuthorizationDecision {
    let request = &case.request;

    // A receipt replay is checked before current grants: revocation prevents
    // new mutations but does not make a prior accepted receipt non-idempotent.
    let matching_receipts: Vec<_> = case
        .replay
        .prior_receipts
        .iter()
        .filter(|receipt| receipt.idempotency_key == request.idempotency_key)
        .collect();
    if matching_receipts.len() > 1 {
        return decision(Disposition::ReplayConflict);
    }
    if let Some(receipt) = matching_receipts.first() {
        if receipt.sequence <= case.replay.last_accepted_sequence
            && receipt.payload_digest == request.payload_digest
            && receipt.organization_id == request.organization_id
            && receipt.actor_did == request.actor_did
            && receipt.actor_key_id == request.actor_key_id
            && receipt.action == request.action
            && receipt.scope == request.scope
        {
            return decision(Disposition::IdempotentReplay);
        }
        return decision(Disposition::ReplayConflict);
    }

    if case.replay.last_accepted_sequence.checked_add(1) != Some(request.sequence) {
        return decision(Disposition::SequenceConflict);
    }
    if case.source_status != SourceStatus::Available {
        return decision(Disposition::Indeterminate);
    }

    // Reusing a grant ID with different signed contents is ambiguous; exact
    // duplicate delivery is harmless and is collapsed by the map.
    let mut grant_records = vec![&case.grant];
    grant_records.extend(case.duplicate_grants.iter());
    let mut seen: BTreeMap<&str, &OrganizationAuthorityGrantV1> = BTreeMap::new();
    for grant in grant_records {
        if let Some(previous) = seen.get(grant.grant_id.as_str()) {
            if *previous != grant {
                return decision(Disposition::Indeterminate);
            }
        } else {
            seen.insert(grant.grant_id.as_str(), grant);
        }
    }

    match case.organization.control_status {
        ControlStatus::Revoked => return decision(Disposition::Revoked),
        ControlStatus::Unknown | ControlStatus::Unestablished => {
            return decision(Disposition::Indeterminate);
        }
        ControlStatus::Confirmed => {}
    }
    match case.organization.control_proof_status {
        ProofStatus::Revoked => return decision(Disposition::Revoked),
        ProofStatus::Unknown => return decision(Disposition::Indeterminate),
        ProofStatus::Expired => return decision(Disposition::Expired),
        ProofStatus::Invalid => return decision(Disposition::Denied),
        ProofStatus::Verified => {}
    }
    match case.organization.control_key_status {
        KeyStatus::Revoked => return decision(Disposition::Revoked),
        KeyStatus::Expired => return decision(Disposition::Expired),
        KeyStatus::Unknown => return decision(Disposition::Indeterminate),
        KeyStatus::Active => {}
    }
    if is_expired(
        &case.organization.control_valid_from,
        &case.organization.control_valid_until,
        &case.as_of,
    ) {
        return decision(Disposition::Expired);
    }
    if case.organization.organization_id != request.organization_id {
        return decision(Disposition::Denied);
    }

    if case.replay.idempotency_key != request.idempotency_key
        || case.replay.payload_digest != request.payload_digest
    {
        return decision(Disposition::ReplayConflict);
    }

    match case.membership.status {
        MemberStatus::Revoked => return decision(Disposition::Revoked),
        MemberStatus::Suspended => return decision(Disposition::Suspended),
        MemberStatus::Unknown => return decision(Disposition::Indeterminate),
        MemberStatus::Active => {}
    }
    match case.membership.evidence_status {
        EvidenceStatus::Revoked => return decision(Disposition::Revoked),
        EvidenceStatus::Unknown | EvidenceStatus::Stale | EvidenceStatus::Conflicting => {
            return decision(Disposition::Indeterminate);
        }
        EvidenceStatus::Current => {}
    }
    match case.membership.actor_key_status {
        KeyStatus::Revoked => return decision(Disposition::Revoked),
        KeyStatus::Expired => return decision(Disposition::Expired),
        KeyStatus::Unknown => return decision(Disposition::Indeterminate),
        KeyStatus::Active => {}
    }
    if is_expired(
        &case.membership.valid_from,
        &case.membership.valid_until,
        &case.as_of,
    ) {
        return decision(Disposition::Expired);
    }
    if case.membership.organization_id != request.organization_id {
        return decision(Disposition::Denied);
    }

    let grant = &case.grant;
    match grant.status {
        GrantStatus::Revoked => return decision(Disposition::Revoked),
        GrantStatus::Suspended => return decision(Disposition::Suspended),
        GrantStatus::Superseded => return decision(Disposition::Expired),
        GrantStatus::Active => {}
    }
    if is_expired(&grant.valid_from, &grant.valid_until, &case.as_of) {
        return decision(Disposition::Expired);
    }
    match grant.issuer_key_status {
        KeyStatus::Revoked => return decision(Disposition::Revoked),
        KeyStatus::Expired => return decision(Disposition::Expired),
        KeyStatus::Unknown => return decision(Disposition::Indeterminate),
        KeyStatus::Active => {}
    }
    match grant.signature_status {
        SignatureStatus::Invalid => return decision(Disposition::Denied),
        SignatureStatus::Unknown => return decision(Disposition::Indeterminate),
        SignatureStatus::Verified => {}
    }
    match grant.issuer_control_proof.status {
        ProofStatus::Revoked => return decision(Disposition::Revoked),
        ProofStatus::Expired => return decision(Disposition::Expired),
        ProofStatus::Invalid => return decision(Disposition::Denied),
        ProofStatus::Unknown => return decision(Disposition::Indeterminate),
        ProofStatus::Verified => {}
    }

    if grant.organization_id != request.organization_id
        || grant.issuer_control_proof.organization_id != request.organization_id
        || grant.issuer_control_proof.issuer_key_id != case.organization.control_key_id
        || grant.signature_signer_key_id != grant.issuer_control_proof.issuer_key_id
        || grant.issuer_control_proof.control_policy_id != case.organization.control_policy_id
        || grant.issuer_control_proof.control_policy_revision
            != case.organization.control_policy_revision
        || grant.issuer_control_proof.authority_epoch != case.organization.authority_epoch
        || grant.membership_id != case.membership.membership_id
        || grant.actor_did != case.membership.actor_did
        || grant.actor_key_id != case.membership.actor_key_id
        || grant.role_id != case.membership.role_id
    {
        return decision(Disposition::Denied);
    }
    if !scope_is_valid(&grant.scope) {
        return decision(Disposition::Denied);
    }

    let direct_actor =
        request.actor_did == grant.actor_did && request.actor_key_id == grant.actor_key_id;
    if direct_actor {
        if !grant.actions.contains(&request.action) {
            return decision(Disposition::Denied);
        }
        return if scope_allows(&grant.scope, &request.scope) {
            decision(Disposition::Authorized)
        } else {
            decision(Disposition::ScopeMismatch)
        };
    }

    let Some(delegation) = case.delegation.as_ref() else {
        return decision(Disposition::Denied);
    };
    match delegation.status {
        DelegationStatus::Revoked => return decision(Disposition::Revoked),
        DelegationStatus::Suspended => return decision(Disposition::Suspended),
        DelegationStatus::Unknown => return decision(Disposition::Indeterminate),
        DelegationStatus::Active => {}
    }
    match delegation.signature_status {
        SignatureStatus::Invalid => return decision(Disposition::InvalidDelegation),
        SignatureStatus::Unknown => return decision(Disposition::Indeterminate),
        SignatureStatus::Verified => {}
    }
    if delegation.signature_signer_key_id != delegation.delegator_key_id {
        return decision(Disposition::InvalidDelegation);
    }

    let delegate_membership_id = case
        .delegated_membership
        .as_ref()
        .map(|membership| membership.membership_id.as_str())
        .unwrap_or("");
    let delegation_within_parent = delegation.parent_grant_id == grant.grant_id
        && delegation.organization_id == grant.organization_id
        && delegation.delegator_did == grant.actor_did
        && delegation.delegator_key_id == grant.actor_key_id
        && delegation.delegatee_did == request.actor_did
        && delegation.delegatee_membership_id == delegate_membership_id
        && delegation.valid_from >= grant.valid_from
        && delegation.valid_until <= grant.valid_until
        && is_active_at(&delegation.valid_from, &delegation.valid_until, &case.as_of)
        && delegation
            .actions
            .iter()
            .all(|action| grant.actions.contains(action))
        && scope_is_subset(&delegation.scope, &grant.scope);
    if !delegation_within_parent {
        return decision(Disposition::InvalidDelegation);
    }

    let Some(delegatee_membership) = case.delegated_membership.as_ref() else {
        return decision(Disposition::InvalidDelegation);
    };
    match delegatee_membership.status {
        MemberStatus::Revoked => return decision(Disposition::Revoked),
        MemberStatus::Suspended => return decision(Disposition::Suspended),
        MemberStatus::Unknown => return decision(Disposition::Indeterminate),
        MemberStatus::Active => {}
    }
    match delegatee_membership.evidence_status {
        EvidenceStatus::Revoked => return decision(Disposition::Revoked),
        EvidenceStatus::Unknown | EvidenceStatus::Stale | EvidenceStatus::Conflicting => {
            return decision(Disposition::Indeterminate);
        }
        EvidenceStatus::Current => {}
    }
    match delegatee_membership.actor_key_status {
        KeyStatus::Revoked => return decision(Disposition::Revoked),
        KeyStatus::Expired => return decision(Disposition::Expired),
        KeyStatus::Unknown => return decision(Disposition::Indeterminate),
        KeyStatus::Active => {}
    }
    if is_expired(
        &delegatee_membership.valid_from,
        &delegatee_membership.valid_until,
        &case.as_of,
    ) {
        return decision(Disposition::Expired);
    }
    if delegatee_membership.organization_id != request.organization_id
        || delegatee_membership.actor_did != request.actor_did
        || delegatee_membership.actor_key_id != request.actor_key_id
        || delegatee_membership.role_id != delegation.delegatee_role_id
        || delegatee_membership.membership_id != delegation.delegatee_membership_id
    {
        return decision(Disposition::Denied);
    }
    if !delegation.actions.contains(&request.action) {
        return decision(Disposition::Denied);
    }
    if !scope_allows(&delegation.scope, &request.scope) {
        return decision(Disposition::ScopeMismatch);
    }

    decision(Disposition::Authorized)
}

fn is_expired(from: &str, until: &str, at: &str) -> bool {
    at < from || at > until
}

fn is_active_at(from: &str, until: &str, at: &str) -> bool {
    !is_expired(from, until, at)
}

fn scope_is_valid(scope: &ResourceScope) -> bool {
    let values = [
        &scope.programme_ids,
        &scope.task_scope_ids,
        &scope.qualification_route_ids,
        &scope.site_ids,
        &scope.regions,
    ];
    match scope.scope_mode {
        ScopeMode::Enumerated => values.iter().all(|items| !items.is_empty()),
        ScopeMode::AllInOrganization => values.iter().all(|items| items.is_empty()),
    }
}

fn scope_allows(scope: &ResourceScope, request: &RequestedScope) -> bool {
    if !scope_is_valid(scope) {
        return false;
    }
    match scope.scope_mode {
        ScopeMode::AllInOrganization => true,
        ScopeMode::Enumerated => {
            scope.programme_ids.contains(&request.programme_id)
                && scope.task_scope_ids.contains(&request.task_scope_id)
                && scope
                    .qualification_route_ids
                    .contains(&request.qualification_route_id)
                && scope.site_ids.contains(&request.site_id)
                && scope.regions.contains(&request.region)
        }
    }
}

fn scope_is_subset(child: &ResourceScope, parent: &ResourceScope) -> bool {
    if !scope_is_valid(child) || !scope_is_valid(parent) {
        return false;
    }
    match (child.scope_mode, parent.scope_mode) {
        (_, ScopeMode::AllInOrganization) => true,
        (ScopeMode::AllInOrganization, ScopeMode::Enumerated) => false,
        (ScopeMode::Enumerated, ScopeMode::Enumerated) => {
            child
                .programme_ids
                .iter()
                .all(|item| parent.programme_ids.contains(item))
                && child
                    .task_scope_ids
                    .iter()
                    .all(|item| parent.task_scope_ids.contains(item))
                && child
                    .qualification_route_ids
                    .iter()
                    .all(|item| parent.qualification_route_ids.contains(item))
                && child
                    .site_ids
                    .iter()
                    .all(|item| parent.site_ids.contains(item))
                && child
                    .regions
                    .iter()
                    .all(|item| parent.regions.contains(item))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Debug, Deserialize)]
    struct AuthorityFixture {
        schema_version: String,
        fixture_id: String,
        evidence_class: String,
        cases: Vec<AuthorityCase>,
    }

    fn fixture() -> AuthorityFixture {
        serde_json::from_str(include_str!(
            "../../../contracts/organization_authority_grants_v1.json"
        ))
        .expect("organization authority fixture must deserialize")
    }

    fn find_case<'a>(fixture: &'a AuthorityFixture, id: &str) -> &'a AuthorityCase {
        fixture
            .cases
            .iter()
            .find(|item| item.case_id == id)
            .expect("case must exist")
    }

    #[test]
    fn all_frozen_cases_match_reference_decisions() {
        let fixture = fixture();
        assert_eq!(fixture.schema_version, "1.0.0");
        assert_eq!(fixture.fixture_id, "organization-authority-grants-v1");
        assert_eq!(fixture.evidence_class, "SYNTHETIC_TEST_ONLY");
        assert_eq!(fixture.cases.len(), 30);
        for item in &fixture.cases {
            assert_eq!(
                evaluate_case(item).disposition,
                item.expected.disposition,
                "{}",
                item.case_id
            );
        }
    }

    #[test]
    fn cross_organization_membership_is_not_authority() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-02")).disposition,
            Disposition::Denied
        );
    }

    #[test]
    fn action_grants_are_not_interchangeable() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-03")).disposition,
            Disposition::Denied
        );
    }

    #[test]
    fn delegation_cannot_broaden_parent() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-09")).disposition,
            Disposition::InvalidDelegation
        );
    }

    #[test]
    fn narrower_delegation_with_delegate_membership_is_authorized() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-17")).disposition,
            Disposition::Authorized
        );
    }

    #[test]
    fn revoked_delegatee_key_denies_delegated_authority() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-18")).disposition,
            Disposition::Revoked
        );
    }

    #[test]
    fn unknown_delegatee_key_is_indeterminate() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-19")).disposition,
            Disposition::Indeterminate
        );
    }

    #[test]
    fn delegation_signature_is_bound_to_parent_actor_key() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-20")).disposition,
            Disposition::InvalidDelegation
        );
    }

    #[test]
    fn unknown_direct_member_key_is_indeterminate() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-21")).disposition,
            Disposition::Indeterminate
        );
    }

    #[test]
    fn organization_issuer_key_must_match_current_control_key() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-22")).disposition,
            Disposition::Denied
        );
    }

    #[test]
    fn organization_issuer_policy_revision_must_match() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-23")).disposition,
            Disposition::Denied
        );
    }

    #[test]
    fn organization_authority_epoch_must_match_current_control_snapshot() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-30")).disposition,
            Disposition::Denied
        );
    }

    #[test]
    fn unknown_organization_issuer_key_status_is_indeterminate() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-24")).disposition,
            Disposition::Indeterminate
        );
    }

    #[test]
    fn idempotent_replay_requires_same_actor_key() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-25")).disposition,
            Disposition::ReplayConflict
        );
    }

    #[test]
    fn idempotent_replay_requires_same_resource_scope() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-26")).disposition,
            Disposition::ReplayConflict
        );
    }

    #[test]
    fn grant_signature_signer_must_match_authorized_issuer_key() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-27")).disposition,
            Disposition::Denied
        );
    }

    #[test]
    fn delegation_signature_signer_must_match_delegator_key() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-28")).disposition,
            Disposition::InvalidDelegation
        );
    }

    #[test]
    fn duplicate_idempotency_receipts_are_a_replay_conflict() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-29")).disposition,
            Disposition::ReplayConflict
        );
    }

    #[test]
    fn idempotency_and_payload_binding_are_separate() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-10")).disposition,
            Disposition::IdempotentReplay
        );
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-11")).disposition,
            Disposition::ReplayConflict
        );
    }

    #[test]
    fn conflicting_grant_id_reuse_is_indeterminate() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-16")).disposition,
            Disposition::Indeterminate
        );
    }

    #[test]
    fn unknown_control_and_unavailable_source_do_not_authorize() {
        let fixture = fixture();
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-13")).disposition,
            Disposition::Indeterminate
        );
        assert_eq!(
            evaluate_case(find_case(&fixture, "OA-14")).disposition,
            Disposition::Indeterminate
        );
    }
}
