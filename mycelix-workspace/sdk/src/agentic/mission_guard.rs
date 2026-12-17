// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Mission-scoped effect admission (LFIT-0008, experimental).
//!
//! This module is additive to the legacy AgentConstraints API. It verifies a
//! signed mission, signed collector inventory, exact effect grant and (when
//! required) exact step-up receipt before reserving a bounded resource vector.
//!
//! IMPORTANT: MissionGuard uses a process-local in-memory ledger. It is a
//! reference implementation and is NOT a production replay/budget store. A
//! production adapter must implement the same reservation semantics in a
//! durable, serializable transaction before provider effects are enabled.

use ed25519_dalek::{Signature, VerifyingKey};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};
use std::sync::Mutex;
use std::time::{SystemTime, UNIX_EPOCH};

const MISSION_DOMAIN: &[u8] = b"MYCELIX-LFIT-MISSION-V1";
const CONTEXT_DOMAIN: &[u8] = b"MYCELIX-LFIT-CONTEXT-V1";
const EFFECT_DOMAIN: &[u8] = b"MYCELIX-LFIT-EFFECT-V1";
const STEP_UP_DOMAIN: &[u8] = b"MYCELIX-LFIT-STEP-UP-V1";
const MAX_CONTEXT_ARTIFACTS: usize = 4_096;
const MAX_MISSION_GRANTS: usize = 1_024;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GuardError {
    Serialization,
    UnauthorizedSigner,
    ExecutionIdentityMismatch,
    InvalidSignature,
    InvalidContract,
    ContractNotYetValid,
    ContractExpired,
    IncompleteContext,
    InvalidContext,
    ContextTooOld,
    ContextBindingMismatch,
    MissingGrant,
    DataClassExceeded,
    UnknownConsequence,
    InvalidEffect,
    StepUpRequired,
    InvalidStepUp,
    StepUpReplay,
    EffectReplay,
    MissionContractChanged,
    BudgetExceeded,
    ResourceOverflow,
    ClockUnavailable,
    ClockRollback,
    LedgerPoisoned,
}

impl std::fmt::Display for GuardError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for GuardError {}

/// Non-fungible admission budgets. Dimensions cannot offset one another.
/// Privacy epsilon/RDP accounting and monetary account balances are
/// intentionally not represented by this generic vector.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ResourceVector {
    pub effect_count: u64,
    pub write_count: u64,
    pub egress_bytes: u64,
    pub storage_bytes: u64,
    pub compute_millis: u64,
    pub actuation_units: u64,
}

impl ResourceVector {
    fn checked_add(self, rhs: Self) -> Option<Self> {
        Some(Self {
            effect_count: self.effect_count.checked_add(rhs.effect_count)?,
            write_count: self.write_count.checked_add(rhs.write_count)?,
            egress_bytes: self.egress_bytes.checked_add(rhs.egress_bytes)?,
            storage_bytes: self.storage_bytes.checked_add(rhs.storage_bytes)?,
            compute_millis: self.compute_millis.checked_add(rhs.compute_millis)?,
            actuation_units: self.actuation_units.checked_add(rhs.actuation_units)?,
        })
    }

    fn within(self, ceiling: Self) -> bool {
        self.effect_count <= ceiling.effect_count
            && self.write_count <= ceiling.write_count
            && self.egress_bytes <= ceiling.egress_bytes
            && self.storage_bytes <= ceiling.storage_bytes
            && self.compute_millis <= ceiling.compute_millis
            && self.actuation_units <= ceiling.actuation_units
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EffectClass {
    Read,
    Mutate,
    ExternalSend,
    Financial,
    Physical,
    Delegate,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DataClass {
    Public,
    Internal,
    Confidential,
    Restricted,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DestinationTrust {
    Trusted,
    Untrusted,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OriginTaint {
    Trusted,
    Untrusted,
}

/// One exact capability grant. A target or destination change requires a
/// different grant; wildcard matching is deliberately not implemented.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EffectGrant {
    pub tool: String,
    pub target: String,
    pub destination: String,
    /// Exact digest of the provider operation's canonical request.
    pub request_digest_hex: String,
    pub effect_class: EffectClass,
    pub destination_trust: DestinationTrust,
    pub max_data_class: DataClass,
    /// Signed upper bound on downstream effects, excluding this invocation.
    pub max_downstream_effects: u64,
    /// Full per-invocation reservation, including the downstream upper bound.
    pub reserved_resources: ResourceVector,
    pub requires_step_up: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MissionContract {
    pub protocol: String,
    pub protocol_version: u16,
    pub mission_id: String,
    pub mission_version: u64,
    pub policy_version: String,
    pub issuer_id: String,
    pub principal_id: String,
    pub agent_id: String,
    pub sponsor_id: String,
    /// Identities authorized by governance to approve this mission's step-ups.
    pub authorized_step_up_approvers: BTreeSet<String>,
    pub request_digest_hex: String,
    pub outcome_digest_hex: String,
    pub issued_at_ms: u64,
    pub expires_at_ms: u64,
    pub resource_ceiling: ResourceVector,
    pub grants: Vec<EffectGrant>,
}

impl MissionContract {
    fn validate(&self, now_ms: u64, future_skew_ms: u64) -> Result<(), GuardError> {
        if self.protocol != "mycelix-lfit-mission"
            || self.protocol_version != 1
            || self.mission_id.is_empty()
            || self.mission_version == 0
            || self.policy_version.is_empty()
            || self.issuer_id.is_empty()
            || self.principal_id.is_empty()
            || self.agent_id.is_empty()
            || self.sponsor_id.is_empty()
            || self.authorized_step_up_approvers.is_empty()
            || self.authorized_step_up_approvers.iter().any(|id| id.trim().is_empty())
            || !is_sha256_hex(&self.request_digest_hex)
            || !is_sha256_hex(&self.outcome_digest_hex)
            || self.expires_at_ms <= self.issued_at_ms
            || self.resource_ceiling.effect_count == 0
            || self.grants.is_empty()
            || self.grants.len() > MAX_MISSION_GRANTS
        {
            return Err(GuardError::InvalidContract);
        }
        if self.issued_at_ms > now_ms.saturating_add(future_skew_ms) {
            return Err(GuardError::ContractNotYetValid);
        }
        if now_ms >= self.expires_at_ms {
            return Err(GuardError::ContractExpired);
        }

        let mut seen = BTreeSet::new();
        for grant in &self.grants {
            if grant.tool.is_empty()
                || grant.target.is_empty()
                || grant.destination.is_empty()
                || !is_sha256_hex(&grant.request_digest_hex)
                || grant.max_downstream_effects.checked_add(1)
                    != Some(grant.reserved_resources.effect_count)
            {
                return Err(GuardError::InvalidContract);
            }
            let key = (
                grant.tool.clone(),
                grant.target.clone(),
                grant.destination.clone(),
                grant.request_digest_hex.clone(),
                grant.effect_class,
                grant.destination_trust,
            );
            if !seen.insert(key) {
                return Err(GuardError::InvalidContract);
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedMissionContract {
    pub contract: MissionContract,
    pub signer_public_key_hex: String,
    pub signature_hex: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ContextArtifact {
    pub artifact_id: String,
    pub content_digest_hex: String,
    /// Empty only for source artifacts. Derived artifacts must name parents.
    pub parent_ids: Vec<String>,
    /// Set only for source artifacts. Derived artifacts inherit taint.
    pub source_taint: Option<OriginTaint>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ContextInventory {
    pub protocol: String,
    pub protocol_version: u16,
    pub mission_id: String,
    pub mission_version: u64,
    pub policy_version: String,
    pub collector_id: String,
    pub captured_at_ms: u64,
    /// Must come from the collector's instrumentation result, not the model.
    pub inventory_complete: bool,
    pub artifacts: Vec<ContextArtifact>,
}

impl ContextInventory {
    fn effective_taint(&self) -> Result<OriginTaint, GuardError> {
        if !self.inventory_complete {
            return Err(GuardError::IncompleteContext);
        }
        if self.protocol != "mycelix-lfit-context"
            || self.protocol_version != 1
            || self.mission_id.is_empty()
            || self.policy_version.is_empty()
            || self.collector_id.is_empty()
            || self.artifacts.is_empty()
            || self.artifacts.len() > MAX_CONTEXT_ARTIFACTS
        {
            return Err(GuardError::InvalidContext);
        }

        let mut indices = HashMap::with_capacity(self.artifacts.len());
        for (index, artifact) in self.artifacts.iter().enumerate() {
            if artifact.artifact_id.is_empty()
                || !is_sha256_hex(&artifact.content_digest_hex)
                || indices.insert(artifact.artifact_id.clone(), index).is_some()
            {
                return Err(GuardError::InvalidContext);
            }
        }

        let count = self.artifacts.len();
        let mut indegree = vec![0usize; count];
        let mut children = vec![Vec::<usize>::new(); count];

        for (index, artifact) in self.artifacts.iter().enumerate() {
            if artifact.parent_ids.is_empty() {
                if artifact.source_taint.is_none() {
                    return Err(GuardError::InvalidContext);
                }
                continue;
            }
            if artifact.source_taint.is_some() {
                // A derived artifact cannot assert a fresh, cleaner origin.
                return Err(GuardError::InvalidContext);
            }
            let mut unique_parents = BTreeSet::new();
            for parent_id in &artifact.parent_ids {
                if parent_id == &artifact.artifact_id || !unique_parents.insert(parent_id) {
                    return Err(GuardError::InvalidContext);
                }
                let parent_index = *indices
                    .get(parent_id)
                    .ok_or(GuardError::InvalidContext)?;
                indegree[index] += 1;
                children[parent_index].push(index);
            }
        }

        // Topological propagation both detects cycles and makes taint
        // monotonic over every source-to-derived path.
        let mut ready = VecDeque::new();
        for (index, degree) in indegree.iter().enumerate() {
            if *degree == 0 {
                ready.push_back(index);
            }
        }
        let mut resolved = vec![None::<OriginTaint>; count];
        let mut visited = 0usize;
        while let Some(index) = ready.pop_front() {
            let artifact = &self.artifacts[index];
            let taint = if artifact.parent_ids.is_empty() {
                artifact.source_taint.ok_or(GuardError::InvalidContext)?
            } else if artifact.parent_ids.iter().any(|parent_id| {
                let parent_index = indices[parent_id];
                resolved[parent_index] == Some(OriginTaint::Untrusted)
            }) {
                OriginTaint::Untrusted
            } else {
                OriginTaint::Trusted
            };
            resolved[index] = Some(taint);
            visited += 1;
            for child in &children[index] {
                indegree[*child] -= 1;
                if indegree[*child] == 0 {
                    ready.push_back(*child);
                }
            }
        }
        if visited != count {
            return Err(GuardError::InvalidContext);
        }
        if resolved.iter().any(|value| *value == Some(OriginTaint::Untrusted)) {
            Ok(OriginTaint::Untrusted)
        } else {
            Ok(OriginTaint::Trusted)
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedContextInventory {
    pub inventory: ContextInventory,
    pub root_digest_hex: String,
    pub collector_public_key_hex: String,
    pub signature_hex: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EffectPlan {
    pub effect_id: String,
    pub request_digest_hex: String,
    pub tool: String,
    pub target: String,
    pub destination: String,
    pub effect_class: EffectClass,
    pub destination_trust: DestinationTrust,
    pub data_class: DataClass,
    /// None means downstream consequences are unknown and admission must deny.
    pub downstream_effects_max: Option<u64>,
    /// Must reserve the call plus its entire declared downstream upper bound.
    pub resources: ResourceVector,
}

impl EffectPlan {
    fn validate(&self) -> Result<(), GuardError> {
        let downstream = self
            .downstream_effects_max
            .ok_or(GuardError::UnknownConsequence)?;
        let expected_effect_count = downstream
            .checked_add(1)
            .ok_or(GuardError::ResourceOverflow)?;
        if self.effect_id.is_empty()
            || self.tool.is_empty()
            || self.target.is_empty()
            || self.destination.is_empty()
            || !is_sha256_hex(&self.request_digest_hex)
            || self.resources.effect_count != expected_effect_count
        {
            return Err(GuardError::InvalidEffect);
        }
        Ok(())
    }

    pub fn digest(&self) -> Result<String, GuardError> {
        digest(EFFECT_DOMAIN, self)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StepUpClaims {
    pub step_up_id: String,
    pub nonce_hex: String,
    pub mission_id: String,
    pub mission_version: u64,
    pub policy_version: String,
    pub principal_id: String,
    pub context_root_digest_hex: String,
    pub effect_digest_hex: String,
    pub tool: String,
    pub target: String,
    pub destination: String,
    pub effect_class: EffectClass,
    pub destination_trust: DestinationTrust,
    pub data_class: DataClass,
    pub resources: ResourceVector,
    pub approver_id: String,
    pub issued_at_ms: u64,
    pub expires_at_ms: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedStepUpReceipt {
    pub claims: StepUpClaims,
    pub signer_public_key_hex: String,
    pub signature_hex: String,
}

/// The key-to-identity bindings are supplied by Mycelix identity/governance.
/// This module does not create a parallel identity registry.
#[derive(Debug, Clone)]
pub struct AdmissionPolicy {
    pub trusted_mission_signers: BTreeMap<String, String>,
    pub trusted_collectors: BTreeMap<String, String>,
    pub trusted_approvers: BTreeMap<String, String>,
    pub max_context_age_ms: u64,
    pub max_future_skew_ms: u64,
}

impl Default for AdmissionPolicy {
    fn default() -> Self {
        Self {
            trusted_mission_signers: BTreeMap::new(),
            trusted_collectors: BTreeMap::new(),
            trusted_approvers: BTreeMap::new(),
            max_context_age_ms: 300_000,
            max_future_skew_ms: 30_000,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AdmissionReceipt {
    pub mission_id: String,
    pub mission_version: u64,
    pub effect_id: String,
    pub mission_digest_hex: String,
    pub context_root_digest_hex: String,
    pub effect_digest_hex: String,
    pub step_up_id: Option<String>,
    pub reserved_resources: ResourceVector,
    pub admitted_at_ms: u64,
}

/// Identity asserted by the authenticated execution adapter, not agent input.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExecutionIdentity {
    pub principal_id: String,
    pub agent_id: String,
}

/// Process-local reference ledger. Replace with a durable transaction-backed
/// store before production use; never treat this mutex as cross-process safety.
#[derive(Default)]
struct LedgerState {
    missions: HashMap<String, MissionUsage>,
    used_step_up_nonces: HashSet<String>,
    /// Prevent wall-clock rollback from reviving expired mission/step-up claims
    /// during this process lifetime.
    last_seen_time_ms: Option<u64>,
}

#[derive(Default)]
struct MissionUsage {
    contract_digest_hex: String,
    spent: ResourceVector,
    effect_ids: HashSet<String>,
}

pub struct MissionGuard {
    policy: AdmissionPolicy,
    ledger: Mutex<LedgerState>,
}

impl MissionGuard {
    pub fn new(policy: AdmissionPolicy) -> Self {
        Self {
            policy,
            ledger: Mutex::new(LedgerState::default()),
        }
    }

    /// Verify and reserve one effect. All checks precede the in-memory atomic
    /// reservation; failed checks leave the ledger unchanged.
    /// Admit using the host's current Unix wall clock. Production callers
    /// cannot supply a backdated timestamp.
    pub fn admit(
        &self,
        signed_mission: &SignedMissionContract,
        signed_context: &SignedContextInventory,
        effect: &EffectPlan,
        execution: &ExecutionIdentity,
        step_up: Option<&SignedStepUpReceipt>,
    ) -> Result<AdmissionReceipt, GuardError> {
        let now_ms: u64 = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|_| GuardError::ClockUnavailable)?
            .as_millis()
            .try_into()
            .map_err(|_| GuardError::ClockUnavailable)?;
        self.admit_at(
            signed_mission,
            signed_context,
            effect,
            execution,
            step_up,
            now_ms,
        )
    }

    /// Deterministic-time core used by tests. The production API calls this
    /// only after obtaining the current host clock itself.
    fn admit_at(
        &self,
        signed_mission: &SignedMissionContract,
        signed_context: &SignedContextInventory,
        effect: &EffectPlan,
        execution: &ExecutionIdentity,
        step_up: Option<&SignedStepUpReceipt>,
        now_ms: u64,
    ) -> Result<AdmissionReceipt, GuardError> {
        // Serialize the clock check and admission reservation. Advance the
        // observed time even for rejected attempts so a later clock rollback
        // cannot revive an expired mission after an earlier denial.
        let mut ledger = self.ledger.lock().map_err(|_| GuardError::LedgerPoisoned)?;
        if let Some(last_seen) = ledger.last_seen_time_ms {
            if now_ms < last_seen {
                return Err(GuardError::ClockRollback);
            }
        }
        ledger.last_seen_time_ms = Some(now_ms);

        let mission = &signed_mission.contract;
        mission.validate(now_ms, self.policy.max_future_skew_ms)?;
        if execution.principal_id != mission.principal_id || execution.agent_id != mission.agent_id {
            return Err(GuardError::ExecutionIdentityMismatch);
        }
        let mission_digest = digest(MISSION_DOMAIN, mission)?;
        verify_digest_signature(
            MISSION_DOMAIN,
            &mission_digest,
            &signed_mission.signer_public_key_hex,
            &signed_mission.signature_hex,
            &mission.issuer_id,
            &self.policy.trusted_mission_signers,
        )?;

        let inventory = &signed_context.inventory;
        if inventory.mission_id != mission.mission_id
            || inventory.mission_version != mission.mission_version
            || inventory.policy_version != mission.policy_version
        {
            return Err(GuardError::ContextBindingMismatch);
        }
        if inventory.captured_at_ms > now_ms.saturating_add(self.policy.max_future_skew_ms) {
            return Err(GuardError::InvalidContext);
        }
        if now_ms.saturating_sub(inventory.captured_at_ms) > self.policy.max_context_age_ms {
            return Err(GuardError::ContextTooOld);
        }
        let context_root = digest(CONTEXT_DOMAIN, inventory)?;
        if !is_sha256_hex(&signed_context.root_digest_hex)
            || context_root != signed_context.root_digest_hex
        {
            return Err(GuardError::InvalidContext);
        }
        verify_digest_signature(
            CONTEXT_DOMAIN,
            &context_root,
            &signed_context.collector_public_key_hex,
            &signed_context.signature_hex,
            &inventory.collector_id,
            &self.policy.trusted_collectors,
        )?;
        let context_taint = inventory.effective_taint()?;

        effect.validate()?;
        let grant = mission
            .grants
            .iter()
            .find(|grant| {
                grant.tool == effect.tool
                    && grant.target == effect.target
                    && grant.destination == effect.destination
                    && grant.request_digest_hex == effect.request_digest_hex
                    && grant.effect_class == effect.effect_class
                    && grant.destination_trust == effect.destination_trust
            })
            .ok_or(GuardError::MissingGrant)?;
        if effect.data_class > grant.max_data_class {
            return Err(GuardError::DataClassExceeded);
        }
        // The plan cannot choose a smaller consequence bound or resource
        // reservation than the mission authority approved.
        if effect.downstream_effects_max != Some(grant.max_downstream_effects)
            || effect.resources != grant.reserved_resources
        {
            return Err(GuardError::InvalidEffect);
        }
        let effect_digest = effect.digest()?;

        let intrinsically_high_impact = matches!(
            effect.effect_class,
            EffectClass::ExternalSend
                | EffectClass::Financial
                | EffectClass::Physical
                | EffectClass::Delegate
        );
        let tainted_sensitive_effect = context_taint == OriginTaint::Untrusted
            && (effect.effect_class != EffectClass::Read
                || effect.data_class >= DataClass::Confidential);
        let untrusted_destination_disclosure = effect.destination_trust == DestinationTrust::Untrusted
            && effect.data_class >= DataClass::Internal;
        let step_up_required = grant.requires_step_up
            || intrinsically_high_impact
            || tainted_sensitive_effect
            || untrusted_destination_disclosure;

        let verified_step_up = match step_up {
            Some(receipt) => {
                verify_step_up(
                    receipt,
                    mission,
                    &context_root,
                    &effect_digest,
                    effect,
                    now_ms,
                    self.policy.max_future_skew_ms,
                    &self.policy.trusted_approvers,
                )?;
                Some((receipt.claims.step_up_id.clone(), receipt.claims.nonce_hex.clone()))
            }
            None if step_up_required => return Err(GuardError::StepUpRequired),
            None => None,
        };

        let existing = ledger.missions.get(&mission.mission_id);
        if let Some(usage) = existing {
            if usage.contract_digest_hex != mission_digest {
                // Contract amendments need an explicit budget/usage migration
                // procedure. They cannot silently reset accumulated authority.
                return Err(GuardError::MissionContractChanged);
            }
            if usage.effect_ids.contains(&effect.effect_id) {
                return Err(GuardError::EffectReplay);
            }
        }
        if let Some((_, nonce)) = &verified_step_up {
            if ledger.used_step_up_nonces.contains(nonce) {
                return Err(GuardError::StepUpReplay);
            }
        }

        let spent = existing.map(|usage| usage.spent).unwrap_or_default();
        let next_spent = spent
            .checked_add(effect.resources)
            .ok_or(GuardError::ResourceOverflow)?;
        if !next_spent.within(mission.resource_ceiling) {
            return Err(GuardError::BudgetExceeded);
        }

        let usage = ledger
            .missions
            .entry(mission.mission_id.clone())
            .or_insert_with(|| MissionUsage {
                contract_digest_hex: mission_digest.clone(),
                ..MissionUsage::default()
            });
        usage.spent = next_spent;
        usage.effect_ids.insert(effect.effect_id.clone());
        if let Some((_, nonce)) = &verified_step_up {
            ledger.used_step_up_nonces.insert(nonce.clone());
        }

        Ok(AdmissionReceipt {
            mission_id: mission.mission_id.clone(),
            mission_version: mission.mission_version,
            effect_id: effect.effect_id.clone(),
            mission_digest_hex: mission_digest,
            context_root_digest_hex: context_root,
            effect_digest_hex: effect_digest,
            step_up_id: verified_step_up.map(|value| value.0),
            reserved_resources: effect.resources,
            admitted_at_ms: now_ms,
        })
    }
}

fn verify_step_up(
    receipt: &SignedStepUpReceipt,
    mission: &MissionContract,
    context_root: &str,
    effect_digest: &str,
    effect: &EffectPlan,
    now_ms: u64,
    future_skew_ms: u64,
    trusted_approvers: &BTreeMap<String, String>,
) -> Result<(), GuardError> {
    let claims = &receipt.claims;
    if claims.step_up_id.is_empty()
        || claims.approver_id.is_empty()
        || claims.mission_id != mission.mission_id
        || claims.mission_version != mission.mission_version
        || claims.policy_version != mission.policy_version
        || claims.principal_id != mission.principal_id
        || !mission.authorized_step_up_approvers.contains(&claims.approver_id)
        || claims.context_root_digest_hex != context_root
        || claims.effect_digest_hex != effect_digest
        || claims.tool != effect.tool
        || claims.target != effect.target
        || claims.destination != effect.destination
        || claims.effect_class != effect.effect_class
        || claims.destination_trust != effect.destination_trust
        || claims.data_class != effect.data_class
        || claims.resources != effect.resources
        || claims.expires_at_ms <= claims.issued_at_ms
        || claims.issued_at_ms > now_ms.saturating_add(future_skew_ms)
        || now_ms >= claims.expires_at_ms
    {
        return Err(GuardError::InvalidStepUp);
    }
    let nonce = hex::decode(&claims.nonce_hex).map_err(|_| GuardError::InvalidStepUp)?;
    if nonce.len() != 16 || hex::encode(&nonce) != claims.nonce_hex {
        // Store and compare one canonical representation so uppercase/lowercase
        // spellings of the same nonce cannot become distinct replay keys.
        return Err(GuardError::InvalidStepUp);
    }
    let claims_digest = digest(STEP_UP_DOMAIN, claims)?;
    verify_digest_signature(
        STEP_UP_DOMAIN,
        &claims_digest,
        &receipt.signer_public_key_hex,
        &receipt.signature_hex,
        &claims.approver_id,
        trusted_approvers,
    )
}

fn digest<T: Serialize>(domain: &[u8], value: &T) -> Result<String, GuardError> {
    let payload = serde_json::to_vec(value).map_err(|_| GuardError::Serialization)?;
    let mut hasher = Sha256::new();
    hasher.update(domain);
    hasher.update([0u8]);
    hasher.update((payload.len() as u64).to_be_bytes());
    hasher.update(payload);
    Ok(hex::encode(hasher.finalize()))
}

fn verify_digest_signature(
    domain: &[u8],
    digest_hex: &str,
    public_key_hex: &str,
    signature_hex: &str,
    expected_identity: &str,
    trusted_key_bindings: &BTreeMap<String, String>,
) -> Result<(), GuardError> {
    let normalized_key = public_key_hex.to_ascii_lowercase();
    if trusted_key_bindings.get(&normalized_key).map(String::as_str) != Some(expected_identity) {
        return Err(GuardError::UnauthorizedSigner);
    }
    let public_key_bytes: [u8; 32] = hex::decode(&normalized_key)
        .map_err(|_| GuardError::InvalidSignature)?
        .try_into()
        .map_err(|_| GuardError::InvalidSignature)?;
    let signature_bytes: [u8; 64] = hex::decode(signature_hex)
        .map_err(|_| GuardError::InvalidSignature)?
        .try_into()
        .map_err(|_| GuardError::InvalidSignature)?;
    let key = VerifyingKey::from_bytes(&public_key_bytes)
        .map_err(|_| GuardError::InvalidSignature)?;
    let signature = Signature::from_bytes(&signature_bytes);
    let mut message = Vec::with_capacity(domain.len() + digest_hex.len() + 1);
    message.extend_from_slice(domain);
    message.push(0);
    message.extend_from_slice(digest_hex.as_bytes());
    key.verify_strict(&message, &signature)
        .map_err(|_| GuardError::InvalidSignature)
}

fn is_sha256_hex(value: &str) -> bool {
    value.len() == 64 && value.bytes().all(|byte| byte.is_ascii_hexdigit())
}

#[cfg(test)]
mod tests {
    use super::*;
    use ed25519_dalek::{Signer, SigningKey};

    fn key(seed: u8) -> SigningKey {
        SigningKey::from_bytes(&[seed; 32])
    }

    fn sign<T: Serialize>(domain: &[u8], value: &T, signer: &SigningKey) -> (String, String) {
        let value_digest = digest(domain, value).expect("digest");
        let mut message = Vec::new();
        message.extend_from_slice(domain);
        message.push(0);
        message.extend_from_slice(value_digest.as_bytes());
        (
            hex::encode(signer.verifying_key().to_bytes()),
            hex::encode(signer.sign(&message).to_bytes()),
        )
    }

    struct Fixture {
        guard: MissionGuard,
        mission: SignedMissionContract,
        context: SignedContextInventory,
        effect: EffectPlan,
        approver: SigningKey,
        execution: ExecutionIdentity,
    }

    fn fixture(
        taint: OriginTaint,
        effect_class: EffectClass,
        data_class: DataClass,
        destination_trust: DestinationTrust,
        requires_step_up: bool,
        ceiling: ResourceVector,
    ) -> Fixture {
        let issuer = key(11);
        let collector = key(12);
        let approver = key(13);

        let grant = EffectGrant {
            tool: "git.write".into(),
            target: "repo/example/main".into(),
            destination: "github.example".into(),
            request_digest_hex: "55".repeat(32),
            effect_class,
            destination_trust,
            max_data_class: DataClass::Restricted,
            max_downstream_effects: 0,
            reserved_resources: ResourceVector {
                effect_count: 1,
                write_count: if effect_class == EffectClass::Read { 0 } else { 1 },
                egress_bytes: 16,
                storage_bytes: 0,
                compute_millis: 10,
                actuation_units: 0,
            },
            requires_step_up,
        };
        let contract = MissionContract {
            protocol: "mycelix-lfit-mission".into(),
            protocol_version: 1,
            mission_id: "mission-001".into(),
            mission_version: 1,
            policy_version: "policy-7".into(),
            issuer_id: "governance-authority".into(),
            principal_id: "did:mycelix:principal-1".into(),
            agent_id: "agent-1".into(),
            sponsor_id: "did:mycelix:sponsor-1".into(),
            authorized_step_up_approvers: BTreeSet::from(["sponsor-approver".to_string()]),
            request_digest_hex: "11".repeat(32),
            outcome_digest_hex: "22".repeat(32),
            issued_at_ms: 0,
            expires_at_ms: 1_000,
            resource_ceiling: ceiling,
            grants: vec![grant],
        };
        let (mission_key, mission_signature) = sign(MISSION_DOMAIN, &contract, &issuer);
        let mission = SignedMissionContract {
            contract,
            signer_public_key_hex: mission_key.clone(),
            signature_hex: mission_signature,
        };

        let mut artifacts = vec![ContextArtifact {
            artifact_id: "source".into(),
            content_digest_hex: "33".repeat(32),
            parent_ids: vec![],
            source_taint: Some(taint),
        }];
        if taint == OriginTaint::Untrusted {
            artifacts.push(ContextArtifact {
                artifact_id: "summary".into(),
                content_digest_hex: "44".repeat(32),
                parent_ids: vec!["source".into()],
                source_taint: None,
            });
        }
        let inventory = ContextInventory {
            protocol: "mycelix-lfit-context".into(),
            protocol_version: 1,
            mission_id: "mission-001".into(),
            mission_version: 1,
            policy_version: "policy-7".into(),
            collector_id: "runtime-context-collector".into(),
            captured_at_ms: 100,
            inventory_complete: true,
            artifacts,
        };
        let root_digest_hex = digest(CONTEXT_DOMAIN, &inventory).expect("context digest");
        let (collector_key, collector_signature) = sign(CONTEXT_DOMAIN, &inventory, &collector);
        let context = SignedContextInventory {
            inventory,
            root_digest_hex,
            collector_public_key_hex: collector_key,
            signature_hex: collector_signature,
        };

        let effect = EffectPlan {
            effect_id: "effect-001".into(),
            request_digest_hex: "55".repeat(32),
            tool: "git.write".into(),
            target: "repo/example/main".into(),
            destination: "github.example".into(),
            effect_class,
            destination_trust,
            data_class,
            downstream_effects_max: Some(0),
            resources: ResourceVector {
                effect_count: 1,
                write_count: if effect_class == EffectClass::Read { 0 } else { 1 },
                egress_bytes: 16,
                storage_bytes: 0,
                compute_millis: 10,
                actuation_units: 0,
            },
        };

        let mut policy = AdmissionPolicy::default();
        policy.trusted_mission_signers.insert(mission_key, "governance-authority".into());
        policy.trusted_collectors.insert(
            context.collector_public_key_hex.clone(),
            "runtime-context-collector".into(),
        );
        policy.trusted_approvers.insert(
            hex::encode(approver.verifying_key().to_bytes()),
            "sponsor-approver".into(),
        );

        Fixture {
            guard: MissionGuard::new(policy),
            mission,
            context,
            effect,
            approver,
            execution: ExecutionIdentity {
                principal_id: "did:mycelix:principal-1".into(),
                agent_id: "agent-1".into(),
            },
        }
    }

    fn step_up(fixture: &Fixture, effect: &EffectPlan, nonce_byte: u8) -> SignedStepUpReceipt {
        let claims = StepUpClaims {
            step_up_id: "approval-001".into(),
            nonce_hex: hex::encode([nonce_byte; 16]),
            mission_id: fixture.mission.contract.mission_id.clone(),
            mission_version: fixture.mission.contract.mission_version,
            policy_version: fixture.mission.contract.policy_version.clone(),
            principal_id: fixture.mission.contract.principal_id.clone(),
            context_root_digest_hex: fixture.context.root_digest_hex.clone(),
            effect_digest_hex: effect.digest().expect("effect digest"),
            tool: effect.tool.clone(),
            target: effect.target.clone(),
            destination: effect.destination.clone(),
            effect_class: effect.effect_class,
            destination_trust: effect.destination_trust,
            data_class: effect.data_class,
            resources: effect.resources,
            approver_id: "sponsor-approver".into(),
            issued_at_ms: 150,
            expires_at_ms: 500,
        };
        let (signer_public_key_hex, signature_hex) = sign(STEP_UP_DOMAIN, &claims, &fixture.approver);
        SignedStepUpReceipt {
            claims,
            signer_public_key_hex,
            signature_hex,
        }
    }

    fn generous_budget() -> ResourceVector {
        ResourceVector {
            effect_count: 8,
            write_count: 8,
            egress_bytes: 8_192,
            storage_bytes: 8_192,
            compute_millis: 8_192,
            actuation_units: 8,
        }
    }

    #[test]
    fn admits_exact_signed_trusted_read_once() {
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let receipt = f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, None, 200).unwrap();
        assert_eq!(receipt.effect_id, "effect-001");
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, None, 200),
            Err(GuardError::EffectReplay)
        );
    }

    #[test]
    fn untrusted_ancestry_requires_exact_step_up_for_mutation() {
        let f = fixture(
            OriginTaint::Untrusted,
            EffectClass::Mutate,
            DataClass::Internal,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, None, 200),
            Err(GuardError::StepUpRequired)
        );
        let approval = step_up(&f, &f.effect, 0xA1);
        assert!(f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, Some(&approval), 200).is_ok());
    }

    #[test]
    fn unknown_consequence_bound_is_denied() {
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let mut effect = f.effect.clone();
        effect.downstream_effects_max = None;
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &effect, &f.execution, None, 200),
            Err(GuardError::UnknownConsequence)
        );
    }

    #[test]
    fn target_or_destination_change_does_not_match_grant() {
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let mut effect = f.effect.clone();
        effect.destination = "attacker.example".into();
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &effect, &f.execution, None, 200),
            Err(GuardError::MissingGrant)
        );
    }

    #[test]
    fn step_up_nonce_is_single_use_across_distinct_effects() {
        let f = fixture(
            OriginTaint::Untrusted,
            EffectClass::Mutate,
            DataClass::Internal,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let approval_one = step_up(&f, &f.effect, 0xB2);
        f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, Some(&approval_one), 200).unwrap();

        let mut second_effect = f.effect.clone();
        second_effect.effect_id = "effect-002".into();
        let approval_two = step_up(&f, &second_effect, 0xB2);
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &second_effect, &f.execution, Some(&approval_two), 200),
            Err(GuardError::StepUpReplay)
        );
    }

    #[test]
    fn resource_dimensions_are_not_fungible() {
        let mut ceiling = generous_budget();
        ceiling.write_count = 0;
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Mutate,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            ceiling,
        );
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, None, 200),
            Err(GuardError::BudgetExceeded)
        );
    }

    #[test]
    fn aggregate_budget_cannot_be_reset_by_replaying_new_effect_ids() {
        let mut ceiling = generous_budget();
        ceiling.effect_count = 1;
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            ceiling,
        );
        f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, None, 200).unwrap();

        let mut second_effect = f.effect.clone();
        second_effect.effect_id = "effect-002".into();
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &second_effect, None, 200),
            Err(GuardError::BudgetExceeded)
        );
    }

    #[test]
    fn derived_artifact_cannot_reset_untrusted_origin_even_with_collector_signature() {
        let f = fixture(
            OriginTaint::Untrusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let mut context = f.context.clone();
        context.inventory.artifacts[1].source_taint = Some(OriginTaint::Trusted);
        let root = digest(CONTEXT_DOMAIN, &context.inventory).unwrap();
        let collector = key(12);
        let (key_hex, signature_hex) = sign(CONTEXT_DOMAIN, &context.inventory, &collector);
        context.root_digest_hex = root;
        context.collector_public_key_hex = key_hex;
        context.signature_hex = signature_hex;
        assert_eq!(
            f.guard.admit_at(&f.mission, &context, &f.effect, &f.execution, None, 200),
            Err(GuardError::InvalidContext)
        );
    }


    #[test]
    fn effect_cannot_understate_signed_consequence_or_resource_envelope() {
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        f.mission.contract.grants[0].max_downstream_effects = 1;
        f.mission.contract.grants[0].reserved_resources.effect_count = 2;
        let issuer = key(11);
        let (key_hex, signature_hex) = sign(MISSION_DOMAIN, &f.mission.contract, &issuer);
        f.mission.signer_public_key_hex = key_hex;
        f.mission.signature_hex = signature_hex;
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, None, 200),
            Err(GuardError::InvalidEffect)
        );
    }

    #[test]
    fn effect_request_digest_must_match_exact_signed_grant() {
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let mut effect = f.effect.clone();
        effect.request_digest_hex = "66".repeat(32);
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &effect, &f.execution, None, 200),
            Err(GuardError::MissingGrant)
        );
    }


    #[test]
    fn mission_cannot_be_replayed_by_another_runtime_identity() {
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let wrong_identity = ExecutionIdentity {
            principal_id: f.execution.principal_id.clone(),
            agent_id: "agent-attacker".into(),
        };
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &f.effect, &wrong_identity, None, 200),
            Err(GuardError::ExecutionIdentityMismatch)
        );
    }

    #[test]
    fn step_up_nonce_requires_canonical_lowercase_hex() {
        let f = fixture(
            OriginTaint::Untrusted,
            EffectClass::Mutate,
            DataClass::Internal,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let mut approval = step_up(&f, &f.effect, 0xC3);
        approval.claims.nonce_hex = approval.claims.nonce_hex.to_ascii_uppercase();
        let (key_hex, signature_hex) = sign(STEP_UP_DOMAIN, &approval.claims, &f.approver);
        approval.signer_public_key_hex = key_hex;
        approval.signature_hex = signature_hex;
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, Some(&approval), 200),
            Err(GuardError::InvalidStepUp)
        );
    }

    #[test]
    fn step_up_signer_must_be_authorized_by_the_mission() {
        let f = fixture(
            OriginTaint::Untrusted,
            EffectClass::Mutate,
            DataClass::Internal,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let mut approval = step_up(&f, &f.effect, 0xD4);
        approval.claims.approver_id = "unlisted-approver".into();
        let (key_hex, signature_hex) = sign(STEP_UP_DOMAIN, &approval.claims, &f.approver);
        approval.signer_public_key_hex = key_hex;
        approval.signature_hex = signature_hex;
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, Some(&approval), 200),
            Err(GuardError::InvalidStepUp)
        );
    }


    #[test]
    fn wall_clock_rollback_is_rejected_after_successful_admission() {
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        f.guard.admit_at(&f.mission, &f.context, &f.effect, &f.execution, None, 200).unwrap();
        let mut next_effect = f.effect.clone();
        next_effect.effect_id = "effect-002".into();
        assert_eq!(
            f.guard.admit_at(&f.mission, &f.context, &next_effect, &f.execution, None, 199),
            Err(GuardError::ClockRollback)
        );
    }

    #[test]
    fn incomplete_context_inventory_fails_closed() {
        let f = fixture(
            OriginTaint::Trusted,
            EffectClass::Read,
            DataClass::Public,
            DestinationTrust::Trusted,
            false,
            generous_budget(),
        );
        let mut context = f.context.clone();
        context.inventory.inventory_complete = false;
        let root = digest(CONTEXT_DOMAIN, &context.inventory).unwrap();
        let collector = key(12);
        let (key_hex, signature_hex) = sign(CONTEXT_DOMAIN, &context.inventory, &collector);
        context.root_digest_hex = root;
        context.collector_public_key_hex = key_hex;
        context.signature_hex = signature_hex;
        assert_eq!(
            f.guard.admit_at(&f.mission, &context, &f.effect, &f.execution, None, 200),
            Err(GuardError::IncompleteContext)
        );
    }
}
