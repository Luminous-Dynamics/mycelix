//! In-process resource-owner reference model for one-shot effect admission.
//!
//! This is a bounded reference model for LISE #6189, not a production authorizer.
//! It assumes an owner-native adapter has already authenticated and qualified a
//! grant. It does not verify signatures, call providers, or establish distributed
//! linearizability or exactly-once external effects.

use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CapabilityConstructionError {
    EmptyRequiredField,
    InvalidValidityWindow,
}

/// Immutable operation identity, including the owner-produced operation digest.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct OperationScopeV1 {
    pub owner_id: String,
    pub principal_id: String,
    pub actor_id: String,
    pub workload_id: String,
    pub action: String,
    pub resource: String,
    pub purpose: String,
    pub operation_id: String,
    pub operation_digest: String,
    pub recipient: String,
    pub unit: String,
    pub authority_epoch: u64,
}

/// Test-only stand-in for facts produced by a future owner-native verifier.
/// No production capability-minting adapter is included in this reference slice.
#[cfg(test)]
#[derive(Debug, Clone, PartialEq, Eq)]
struct VerifiedOwnerGrantV1 {
    scope: OperationScopeV1,
    maximum_effect_units: u64,
    valid_from_unix: i64,
    expires_at_unix: i64,
    nonce: String,
}

#[cfg(test)]
impl VerifiedOwnerGrantV1 {
    fn from_owner_verified_facts(
        scope: OperationScopeV1,
        maximum_effect_units: u64,
        valid_from_unix: i64,
        expires_at_unix: i64,
        nonce: String,
    ) -> Result<Self, CapabilityConstructionError> {
        let required = [
            scope.owner_id.as_str(),
            scope.principal_id.as_str(),
            scope.actor_id.as_str(),
            scope.workload_id.as_str(),
            scope.action.as_str(),
            scope.resource.as_str(),
            scope.purpose.as_str(),
            scope.operation_id.as_str(),
            scope.operation_digest.as_str(),
            scope.recipient.as_str(),
            scope.unit.as_str(),
            nonce.as_str(),
        ];
        if required.iter().any(|value| value.trim().is_empty()) {
            return Err(CapabilityConstructionError::EmptyRequiredField);
        }
        if valid_from_unix > expires_at_unix {
            return Err(CapabilityConstructionError::InvalidValidityWindow);
        }
        Ok(Self {
            scope,
            maximum_effect_units,
            valid_from_unix,
            expires_at_unix,
            nonce,
        })
    }
}

/// Opaque, non-serializable and non-cloneable one-shot capability.
///
/// This reference slice deliberately has no production minting adapter. The
/// only constructor below is compiled into unit tests; production construction
/// must be added by the owner-native authority verifier.
#[derive(Debug)]
pub struct EffectCapabilityV1 {
    scope: OperationScopeV1,
    maximum_effect_units: u64,
    valid_from_unix: i64,
    expires_at_unix: i64,
    nonce: String,
}

impl EffectCapabilityV1 {
    #[cfg(test)]
    fn from_verified_owner_grant(grant: VerifiedOwnerGrantV1) -> Self {
        Self {
            scope: grant.scope,
            maximum_effect_units: grant.maximum_effect_units,
            valid_from_unix: grant.valid_from_unix,
            expires_at_unix: grant.expires_at_unix,
            nonce: grant.nonce,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct EffectRequestV1 {
    pub scope: OperationScopeV1,
    pub effect_units: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct EffectReceiptV1 {
    pub scope: OperationScopeV1,
    pub capability_nonce: String,
    pub owner_sequence: u64,
    pub effect_units: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AdmissionDenial {
    ScopeMismatch,
    BudgetExceeded,
    StaleAuthorityEpoch,
    NotYetValid,
    Expired,
    NonceAlreadyConsumed,
    OperationIdConflict,
    SequenceExhausted,
    AuthorityEpochExhausted,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PreflightOutcome {
    Ready { operation_digest: String },
    AlreadyCommitted(Box<EffectReceiptV1>),
    Denied(AdmissionDenial),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CommitOutcome {
    Committed(EffectReceiptV1),
    AlreadyCommitted(EffectReceiptV1),
    Denied(AdmissionDenial),
}

/// Single-owner state machine. Serialize access to one instance. This models
/// atomic admission for one owner, not coordination across independent replicas.
pub struct ResourceOwnerV1 {
    owner_id: String,
    authority_epoch: u64,
    next_sequence: u64,
    consumed_nonces: BTreeSet<String>,
    operations: BTreeMap<String, (EffectRequestV1, EffectReceiptV1)>,
}

impl ResourceOwnerV1 {
    pub fn new(owner_id: impl Into<String>, authority_epoch: u64) -> Self {
        Self {
            owner_id: owner_id.into(),
            authority_epoch,
            next_sequence: 1,
            consumed_nonces: BTreeSet::new(),
            operations: BTreeMap::new(),
        }
    }

    pub fn committed_effect_count(&self) -> usize {
        self.operations.len()
    }

    pub fn advance_authority_epoch(&mut self) -> Result<u64, AdmissionDenial> {
        self.authority_epoch = self
            .authority_epoch
            .checked_add(1)
            .ok_or(AdmissionDenial::AuthorityEpochExhausted)?;
        Ok(self.authority_epoch)
    }

    /// Non-mutating preflight. Ready does not reserve, consume or commit.
    pub fn preflight(
        &self,
        capability: &EffectCapabilityV1,
        request: &EffectRequestV1,
        now_unix: i64,
    ) -> PreflightOutcome {
        if request.scope != capability.scope || request.scope.owner_id != self.owner_id {
            return PreflightOutcome::Denied(AdmissionDenial::ScopeMismatch);
        }
        if let Some(existing) = self.operations.get(&request.scope.operation_id) {
            return if existing.0 == *request {
                PreflightOutcome::AlreadyCommitted(Box::new(existing.1.clone()))
            } else {
                PreflightOutcome::Denied(AdmissionDenial::OperationIdConflict)
            };
        }
        match self.validate(capability, request, now_unix) {
            Ok(()) => PreflightOutcome::Ready {
                operation_digest: request.scope.operation_digest.clone(),
            },
            Err(reason) => PreflightOutcome::Denied(reason),
        }
    }

    /// Final admission repeats all checks against current owner state. Nonce
    /// consumption, owner sequence advance and modeled commit receipt happen in
    /// one in-process transition. Production needs an owner-native durable txn.
    pub fn commit(
        &mut self,
        capability: &EffectCapabilityV1,
        request: &EffectRequestV1,
        now_unix: i64,
    ) -> CommitOutcome {
        if request.scope != capability.scope || request.scope.owner_id != self.owner_id {
            return CommitOutcome::Denied(AdmissionDenial::ScopeMismatch);
        }
        if let Some(existing) = self.operations.get(&request.scope.operation_id) {
            return if existing.0 == *request {
                CommitOutcome::AlreadyCommitted(existing.1.clone())
            } else {
                CommitOutcome::Denied(AdmissionDenial::OperationIdConflict)
            };
        }
        if let Err(reason) = self.validate(capability, request, now_unix) {
            return CommitOutcome::Denied(reason);
        }
        let Some(next_sequence) = self.next_sequence.checked_add(1) else {
            return CommitOutcome::Denied(AdmissionDenial::SequenceExhausted);
        };
        let receipt = EffectReceiptV1 {
            scope: request.scope.clone(),
            capability_nonce: capability.nonce.clone(),
            owner_sequence: self.next_sequence,
            effect_units: request.effect_units,
        };
        self.consumed_nonces.insert(capability.nonce.clone());
        self.operations.insert(
            request.scope.operation_id.clone(),
            (request.clone(), receipt.clone()),
        );
        self.next_sequence = next_sequence;
        CommitOutcome::Committed(receipt)
    }

    fn validate(
        &self,
        capability: &EffectCapabilityV1,
        request: &EffectRequestV1,
        now_unix: i64,
    ) -> Result<(), AdmissionDenial> {
        if request.scope != capability.scope || request.scope.owner_id != self.owner_id {
            return Err(AdmissionDenial::ScopeMismatch);
        }
        if request.effect_units > capability.maximum_effect_units {
            return Err(AdmissionDenial::BudgetExceeded);
        }
        if self.authority_epoch != capability.scope.authority_epoch {
            return Err(AdmissionDenial::StaleAuthorityEpoch);
        }
        if now_unix < capability.valid_from_unix {
            return Err(AdmissionDenial::NotYetValid);
        }
        if now_unix >= capability.expires_at_unix {
            return Err(AdmissionDenial::Expired);
        }
        if self.consumed_nonces.contains(&capability.nonce) {
            return Err(AdmissionDenial::NonceAlreadyConsumed);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Barrier, Mutex};
    use std::thread;

    fn scope(operation_id: &str, digest: &str) -> OperationScopeV1 {
        OperationScopeV1 {
            owner_id: "owner-1".into(),
            principal_id: "principal-1".into(),
            actor_id: "agent-1".into(),
            workload_id: "workload-1".into(),
            action: "write".into(),
            resource: "repo-1".into(),
            purpose: "approved-change".into(),
            operation_id: operation_id.into(),
            operation_digest: digest.into(),
            recipient: "repo-1".into(),
            unit: "mutation".into(),
            authority_epoch: 7,
        }
    }

    fn capability(nonce: &str, operation_id: &str, digest: &str) -> EffectCapabilityV1 {
        let grant = VerifiedOwnerGrantV1::from_owner_verified_facts(
            scope(operation_id, digest),
            5,
            100,
            200,
            nonce.into(),
        )
        .expect("test grant must be structurally valid");
        EffectCapabilityV1::from_verified_owner_grant(grant)
    }

    fn request(operation_id: &str, digest: &str) -> EffectRequestV1 {
        EffectRequestV1 {
            scope: scope(operation_id, digest),
            effect_units: 3,
        }
    }

    #[test]
    fn preflight_is_non_mutating_and_commit_is_the_effect_boundary() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let request = request("op-1", "digest-1");
        assert!(matches!(
            owner.preflight(&capability, &request, 120),
            PreflightOutcome::Ready { .. }
        ));
        assert_eq!(owner.committed_effect_count(), 0);
        assert!(matches!(
            owner.commit(&capability, &request, 120),
            CommitOutcome::Committed(_)
        ));
        assert_eq!(owner.committed_effect_count(), 1);
    }

    #[test]
    fn operation_substitution_after_preflight_is_rejected() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let request = request("op-1", "digest-1");
        assert!(matches!(
            owner.preflight(&capability, &request, 120),
            PreflightOutcome::Ready { .. }
        ));
        let mut changed = request;
        changed.scope.operation_digest = "substituted".into();
        assert_eq!(
            owner.commit(&capability, &changed, 120),
            CommitOutcome::Denied(AdmissionDenial::ScopeMismatch)
        );
        assert_eq!(owner.committed_effect_count(), 0);
    }

    #[test]
    fn authority_epoch_change_after_preflight_fences_commit() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let request = request("op-1", "digest-1");
        assert!(matches!(
            owner.preflight(&capability, &request, 120),
            PreflightOutcome::Ready { .. }
        ));
        assert_eq!(owner.advance_authority_epoch(), Ok(8));
        assert_eq!(
            owner.commit(&capability, &request, 120),
            CommitOutcome::Denied(AdmissionDenial::StaleAuthorityEpoch)
        );
        assert_eq!(owner.committed_effect_count(), 0);
    }

    #[test]
    fn expiry_is_rechecked_at_commit() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let request = request("op-1", "digest-1");
        assert!(matches!(
            owner.preflight(&capability, &request, 199),
            PreflightOutcome::Ready { .. }
        ));
        assert_eq!(
            owner.commit(&capability, &request, 201),
            CommitOutcome::Denied(AdmissionDenial::Expired)
        );
    }

    #[test]
    fn expiry_is_exclusive_at_the_exact_boundary() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let request = request("op-1", "digest-1");
        assert_eq!(
            owner.commit(&capability, &request, 200),
            CommitOutcome::Denied(AdmissionDenial::Expired)
        );
    }

    #[test]
    fn not_before_is_checked_at_commit() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let request = request("op-1", "digest-1");
        assert_eq!(
            owner.commit(&capability, &request, 99),
            CommitOutcome::Denied(AdmissionDenial::NotYetValid)
        );
    }

    #[test]
    fn exact_retry_returns_existing_receipt_without_second_effect() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let request = request("op-1", "digest-1");
        let first = match owner.commit(&capability, &request, 120) {
            CommitOutcome::Committed(receipt) => receipt,
            other => panic!("unexpected result: {other:?}"),
        };
        assert_eq!(
            owner.commit(&capability, &request, 120),
            CommitOutcome::AlreadyCommitted(first)
        );
        assert_eq!(owner.committed_effect_count(), 1);
    }

    #[test]
    fn operation_id_reuse_with_changed_request_is_conflict() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let request = request("op-1", "digest-1");
        assert!(matches!(
            owner.commit(&capability, &request, 120),
            CommitOutcome::Committed(_)
        ));
        let mut changed = request;
        changed.effect_units = 4;
        assert_eq!(
            owner.commit(&capability, &changed, 120),
            CommitOutcome::Denied(AdmissionDenial::OperationIdConflict)
        );
        assert_eq!(owner.committed_effect_count(), 1);
    }

    #[test]
    fn nonce_cannot_authorize_a_different_operation() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let first = capability("shared-nonce", "op-1", "digest-1");
        assert!(matches!(
            owner.commit(&first, &request("op-1", "digest-1"), 120),
            CommitOutcome::Committed(_)
        ));
        let second = capability("shared-nonce", "op-2", "digest-2");
        assert_eq!(
            owner.commit(&second, &request("op-2", "digest-2"), 120),
            CommitOutcome::Denied(AdmissionDenial::NonceAlreadyConsumed)
        );
    }

    #[test]
    fn amount_and_recipient_substitution_are_rejected() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let mut changed = request("op-1", "digest-1");
        changed.effect_units = 6;
        assert_eq!(
            owner.commit(&capability, &changed, 120),
            CommitOutcome::Denied(AdmissionDenial::BudgetExceeded)
        );
        changed = request("op-1", "digest-1");
        changed.scope.recipient = "other-recipient".into();
        assert_eq!(
            owner.commit(&capability, &changed, 120),
            CommitOutcome::Denied(AdmissionDenial::ScopeMismatch)
        );
        assert_eq!(owner.committed_effect_count(), 0);
    }

    #[test]
    fn rejected_attempt_does_not_consume_nonce() {
        let mut owner = ResourceOwnerV1::new("owner-1", 7);
        let capability = capability("nonce-1", "op-1", "digest-1");
        let mut invalid = request("op-1", "digest-1");
        invalid.scope.operation_digest = "wrong".into();
        assert!(matches!(
            owner.commit(&capability, &invalid, 120),
            CommitOutcome::Denied(_)
        ));
        assert!(matches!(
            owner.commit(&capability, &request("op-1", "digest-1"), 120),
            CommitOutcome::Committed(_)
        ));
    }

    #[test]
    fn concurrent_exact_retries_commit_once_under_one_owner_lock() {
        let owner = Arc::new(Mutex::new(ResourceOwnerV1::new("owner-1", 7)));
        let barrier = Arc::new(Barrier::new(16));
        let mut workers = Vec::new();
        for _ in 0..16 {
            let owner = Arc::clone(&owner);
            let barrier = Arc::clone(&barrier);
            workers.push(thread::spawn(move || {
                let capability = capability("shared-nonce", "op-1", "digest-1");
                let request = request("op-1", "digest-1");
                barrier.wait();
                let mut guard = owner.lock().expect("owner mutex not poisoned");
                guard.commit(&capability, &request, 120)
            }));
        }
        let outcomes: Vec<_> = workers
            .into_iter()
            .map(|worker| worker.join().expect("worker joined"))
            .collect();
        assert_eq!(
            outcomes
                .iter()
                .filter(|value| matches!(value, CommitOutcome::Committed(_)))
                .count(),
            1
        );
        assert_eq!(
            outcomes
                .iter()
                .filter(|value| matches!(value, CommitOutcome::AlreadyCommitted(_)))
                .count(),
            15
        );
        assert_eq!(owner.lock().unwrap().committed_effect_count(), 1);
    }

    #[test]
    fn competing_operations_cannot_consume_the_same_nonce_under_one_owner_lock() {
        let owner = Arc::new(Mutex::new(ResourceOwnerV1::new("owner-1", 7)));
        let barrier = Arc::new(Barrier::new(8));
        let mut workers = Vec::new();
        for index in 0..8 {
            let owner = Arc::clone(&owner);
            let barrier = Arc::clone(&barrier);
            workers.push(thread::spawn(move || {
                let operation_id = format!("op-{index}");
                let digest = format!("digest-{index}");
                let capability = capability("shared-nonce", &operation_id, &digest);
                let request = request(&operation_id, &digest);
                barrier.wait();
                let mut guard = owner.lock().expect("owner mutex not poisoned");
                guard.commit(&capability, &request, 120)
            }));
        }
        let outcomes: Vec<_> = workers
            .into_iter()
            .map(|worker| worker.join().expect("worker joined"))
            .collect();
        assert_eq!(
            outcomes
                .iter()
                .filter(|value| matches!(value, CommitOutcome::Committed(_)))
                .count(),
            1
        );
        assert_eq!(
            outcomes
                .iter()
                .filter(|value| matches!(
                    value,
                    CommitOutcome::Denied(AdmissionDenial::NonceAlreadyConsumed)
                ))
                .count(),
            7
        );
        assert_eq!(owner.lock().unwrap().committed_effect_count(), 1);
    }
}


#[cfg(test)]
#[path = "effect_boundary/durable_sandbox.rs"]
mod durable_sandbox;
