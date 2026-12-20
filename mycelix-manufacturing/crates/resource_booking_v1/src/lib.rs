// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Single-process reference model for one physical resource owner's booking authority.
//!
//! This crate deliberately does not implement durable storage, cryptographic
//! issuer authentication, cross-node consensus, a scheduler, or an ERP/MES
//! adapter. A Mutex serializes callers sharing this coordinator instance.
//! Production use requires the same state transitions to be enforced by the
//! resource owner's durable transactional store or by an adapter to the
//! owner's existing authoritative booking system.

use manufacturing_common::capacity::{
    CapacityAssessment, CapacityConflict, CapacityPool, CapacityReservation, assess_capacity,
};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::sync::{Mutex, MutexGuard};

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ResourceAuthorityConfig {
    pub owner_id: String,
    pub resource_id: String,
    pub site_id: String,
    /// Structural pointer only. This reference implementation does not
    /// authenticate the issuer or prove that it controls the physical resource.
    pub authority_reference: String,
    pub capacity: CapacityPool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct IntentRequest {
    pub request_id: String,
    pub owner_id: String,
    pub resource_id: String,
    pub site_id: String,
    pub work_package_reference: String,
    pub process_reference: String,
    pub capability_reference: String,
    pub terms_reference: String,
    pub start_micros: i64,
    pub end_micros: i64,
    pub units: u64,
    pub unit: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct IntentReceipt {
    pub request_id: String,
    pub owner_id: String,
    pub resource_id: String,
    pub received_at_micros: i64,
    /// The schedule frontier observed when the non-binding intent was recorded.
    pub observed_schedule_revision: u64,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct HoldReceipt {
    pub hold_id: String,
    pub request_id: String,
    pub owner_id: String,
    pub resource_id: String,
    pub expires_at_micros: i64,
    pub issued_at_micros: i64,
    pub schedule_revision_before: u64,
    pub schedule_revision_after: u64,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct BookingReceipt {
    pub booking_id: String,
    pub hold_id: String,
    pub request_id: String,
    pub owner_id: String,
    pub resource_id: String,
    pub site_id: String,
    pub authority_reference: String,
    pub work_package_reference: String,
    pub process_reference: String,
    pub capability_reference: String,
    pub terms_reference: String,
    pub start_micros: i64,
    pub end_micros: i64,
    pub units: u64,
    pub unit: String,
    pub accepted_at_micros: i64,
    pub schedule_revision_before: u64,
    pub schedule_revision_after: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum IntentStatus {
    Pending,
    Held,
    Rejected,
    Booked,
    Expired,
    Cancelled,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum HoldStatus {
    Active,
    Accepted,
    Expired,
    Cancelled,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BookingStatus {
    Accepted,
    Executed,
    Cancelled,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum TransitionDisposition {
    IntentRejected,
    HoldExpired,
    HoldCancelled,
    BookingCancelled,
    ExecutionRecorded,
    CapacityScheduleReplaced,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum OwnerScheduleEventKind {
    HoldPlaced,
    HoldAccepted,
    HoldExpired,
    HoldCancelled,
    BookingCancelled,
    ExecutionRecorded,
    CapacityScheduleReplaced,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct OwnerScheduleEvent {
    pub event_index: u64,
    pub revision_before: u64,
    pub revision_after: u64,
    pub event_kind: OwnerScheduleEventKind,
    pub entity_id: String,
    pub occurred_at_micros: i64,
    pub reason: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ScheduleHistoryReceipt {
    pub valid: bool,
    pub event_count: usize,
    pub reconstructed_revision: u64,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct TransitionReceipt {
    pub entity_id: String,
    pub owner_id: String,
    pub resource_id: String,
    pub disposition: TransitionDisposition,
    pub effective_at_micros: i64,
    pub schedule_revision_before: u64,
    pub schedule_revision_after: u64,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ResourceScheduleSnapshot {
    pub owner_id: String,
    pub resource_id: String,
    pub site_id: String,
    pub schedule_revision: u64,
    pub active_hold_count: usize,
    pub accepted_booking_count: usize,
    pub executed_booking_count: usize,
    pub capacity_window_start_micros: i64,
    pub capacity_window_end_micros: i64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BookingError {
    InvalidConfiguration(&'static str),
    InvalidRequest(&'static str),
    MissingIdempotencyKey,
    DuplicateRequestId(String),
    IdempotencyConflict,
    StaleScheduleRevision { expected: u64, actual: u64 },
    RevisionOverflow,
    UnknownIntent(String),
    IntentNotPending(String),
    UnknownHold(String),
    HoldNotActive(String),
    HoldExpired(String),
    HoldNotExpired(String),
    UnknownBooking(String),
    BookingNotCancellable(String),
    BookingAlreadyStarted(String),
    BookingNotStarted(String),
    BookingAlreadyExecuted(String),
    OutOfScheduleWindow,
    CapacityConflict(Vec<CapacityConflict>),
    InvalidCapacityInput(String),
    LockPoisoned,
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
enum Operation {
    SubmitIntent,
    PlaceHold,
    RejectIntent,
    AcceptHold,
    CancelHold,
    ExpireHold,
    CancelBooking,
    RecordExecution,
    ReplaceCapacity,
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
struct OperationKey {
    operation: Operation,
    key: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Fingerprint {
    Intent(IntentRequest),
    Hold {
        intent_id: String,
        expires_at_micros: i64,
    },
    RejectIntent {
        intent_id: String,
        reason: String,
    },
    AcceptHold {
        hold_id: String,
    },
    CancelHold {
        hold_id: String,
        reason: String,
    },
    ExpireHold {
        hold_id: String,
    },
    CancelBooking {
        booking_id: String,
        reason: String,
    },
    RecordExecution {
        booking_id: String,
        execution_reference: String,
    },
    ReplaceCapacity(CapacityPool),
}

#[derive(Clone)]
enum StoredResult {
    Intent(IntentReceipt),
    Hold(HoldReceipt),
    Booking(Box<BookingReceipt>),
    Transition(TransitionReceipt),
}

#[derive(Clone)]
struct IdempotencyEntry {
    fingerprint: Fingerprint,
    result: StoredResult,
}

#[derive(Clone)]
struct IntentRecord {
    request: IntentRequest,
    status: IntentStatus,
}

#[derive(Clone)]
struct HoldRecord {
    hold_id: String,
    request_id: String,
    expires_at_micros: i64,
    status: HoldStatus,
}

#[derive(Clone)]
struct BookingRecord {
    receipt: BookingReceipt,
    status: BookingStatus,
    execution_reference: Option<String>,
    executed_at_micros: Option<i64>,
}

struct CoordinatorState {
    config: ResourceAuthorityConfig,
    schedule_revision: u64,
    intents: HashMap<String, IntentRecord>,
    holds: HashMap<String, HoldRecord>,
    bookings: HashMap<String, BookingRecord>,
    idempotency: HashMap<OperationKey, IdempotencyEntry>,
    schedule_events: Vec<OwnerScheduleEvent>,
}

/// A single-resource, single-process serialized reference coordinator.
///
/// Cloning is intentionally not implemented: callers share one instance
/// through `Arc<ResourceBookingCoordinator>`. Multiple processes or replicas
/// require a durable owner-side compare-and-set/serializable transaction.
pub struct ResourceBookingCoordinator {
    state: Mutex<CoordinatorState>,
}

impl ResourceBookingCoordinator {
    pub fn new(config: ResourceAuthorityConfig) -> Result<Self, BookingError> {
        if config.owner_id.trim().is_empty() {
            return Err(BookingError::InvalidConfiguration("owner_id is required"));
        }
        if config.resource_id.trim().is_empty() {
            return Err(BookingError::InvalidConfiguration(
                "resource_id is required",
            ));
        }
        if config.site_id.trim().is_empty() {
            return Err(BookingError::InvalidConfiguration("site_id is required"));
        }
        if config.authority_reference.trim().is_empty() {
            return Err(BookingError::InvalidConfiguration(
                "authority_reference is required",
            ));
        }
        config
            .capacity
            .validate()
            .map_err(|error| BookingError::InvalidCapacityInput(format!("{error:?}")))?;
        if config.capacity.resource_id != config.resource_id {
            return Err(BookingError::InvalidConfiguration(
                "capacity resource_id must match coordinator resource_id",
            ));
        }
        Ok(Self {
            state: Mutex::new(CoordinatorState {
                config,
                schedule_revision: 0,
                intents: HashMap::new(),
                holds: HashMap::new(),
                bookings: HashMap::new(),
                idempotency: HashMap::new(),
                schedule_events: Vec::new(),
            }),
        })
    }

    /// Records a non-binding request. It does not reserve capacity or advance
    /// the resource schedule revision.
    pub fn submit_intent(
        &self,
        request: IntentRequest,
        idempotency_key: &str,
        received_at_micros: i64,
    ) -> Result<IntentReceipt, BookingError> {
        Self::validate_idempotency_key(idempotency_key)?;
        let mut state = self.lock()?;
        let fingerprint = Fingerprint::Intent(request.clone());
        if let Some(receipt) = Self::replay(
            &state,
            Operation::SubmitIntent,
            idempotency_key,
            &fingerprint,
            |stored| match stored {
                StoredResult::Intent(value) => Some(value.clone()),
                _ => None,
            },
        )? {
            return Ok(receipt);
        }
        Self::validate_request(&state.config, &request)?;
        if state.intents.contains_key(&request.request_id) {
            return Err(BookingError::DuplicateRequestId(request.request_id));
        }
        let receipt = IntentReceipt {
            request_id: request.request_id.clone(),
            owner_id: state.config.owner_id.clone(),
            resource_id: state.config.resource_id.clone(),
            received_at_micros,
            observed_schedule_revision: state.schedule_revision,
        };
        state.intents.insert(
            request.request_id.clone(),
            IntentRecord {
                request,
                status: IntentStatus::Pending,
            },
        );
        Self::store(
            &mut state,
            Operation::SubmitIntent,
            idempotency_key,
            fingerprint,
            StoredResult::Intent(receipt.clone()),
        );
        Ok(receipt)
    }

    /// Converts a pending intent into a provisional, owner-issued hold.
    /// The hold immediately consumes capacity until accepted, cancelled or
    /// expired. The schedule revision is compare-and-set protected.
    pub fn place_hold(
        &self,
        intent_id: &str,
        idempotency_key: &str,
        expected_schedule_revision: u64,
        now_micros: i64,
        expires_at_micros: i64,
    ) -> Result<HoldReceipt, BookingError> {
        Self::validate_idempotency_key(idempotency_key)?;
        let mut state = self.lock()?;
        let fingerprint = Fingerprint::Hold {
            intent_id: intent_id.to_owned(),
            expires_at_micros,
        };
        if let Some(receipt) = Self::replay(
            &state,
            Operation::PlaceHold,
            idempotency_key,
            &fingerprint,
            |stored| match stored {
                StoredResult::Hold(value) => Some(value.clone()),
                _ => None,
            },
        )? {
            return Ok(receipt);
        }
        Self::check_revision(&state, expected_schedule_revision)?;
        if expires_at_micros <= now_micros {
            return Err(BookingError::InvalidRequest(
                "hold expiry must be later than issue time",
            ));
        }
        let intent = state
            .intents
            .get(intent_id)
            .cloned()
            .ok_or_else(|| BookingError::UnknownIntent(intent_id.to_owned()))?;
        if intent.status != IntentStatus::Pending {
            return Err(BookingError::IntentNotPending(intent_id.to_owned()));
        }
        Self::validate_request(&state.config, &intent.request)?;
        if intent.request.start_micros < now_micros {
            return Err(BookingError::InvalidRequest(
                "a new hold cannot begin in the past",
            ));
        }
        let hold_id = format!("hold:{}", intent.request.request_id);
        let candidate = Self::reservation_from_request(&hold_id, &intent.request);
        let mut reservations = Self::active_reservations(&state, now_micros);
        reservations.push(candidate);
        let assessment = Self::assess(&state.config.capacity, &reservations)?;
        if !assessment.feasible {
            return Err(BookingError::CapacityConflict(assessment.conflicts));
        }
        let before = state.schedule_revision;
        let after = Self::next_revision(before)?;
        state.schedule_revision = after;
        Self::append_schedule_event(
            &mut state,
            before,
            after,
            OwnerScheduleEventKind::HoldPlaced,
            &hold_id,
            now_micros,
            None,
        );
        state.holds.insert(
            hold_id.clone(),
            HoldRecord {
                hold_id: hold_id.clone(),
                request_id: intent.request.request_id.clone(),
                expires_at_micros,
                status: HoldStatus::Active,
            },
        );
        if let Some(record) = state.intents.get_mut(intent_id) {
            record.status = IntentStatus::Held;
        }
        let receipt = HoldReceipt {
            hold_id,
            request_id: intent.request.request_id,
            owner_id: state.config.owner_id.clone(),
            resource_id: state.config.resource_id.clone(),
            expires_at_micros,
            issued_at_micros: now_micros,
            schedule_revision_before: before,
            schedule_revision_after: after,
        };
        Self::store(
            &mut state,
            Operation::PlaceHold,
            idempotency_key,
            fingerprint,
            StoredResult::Hold(receipt.clone()),
        );
        Ok(receipt)
    }

    /// Rejects a pending intent. Rejection does not reserve capacity.
    pub fn reject_intent(
        &self,
        intent_id: &str,
        idempotency_key: &str,
        reason: &str,
        now_micros: i64,
    ) -> Result<TransitionReceipt, BookingError> {
        Self::validate_idempotency_key(idempotency_key)?;
        if reason.trim().is_empty() {
            return Err(BookingError::InvalidRequest("rejection reason is required"));
        }
        let mut state = self.lock()?;
        let fingerprint = Fingerprint::RejectIntent {
            intent_id: intent_id.to_owned(),
            reason: reason.to_owned(),
        };
        if let Some(receipt) = Self::replay(
            &state,
            Operation::RejectIntent,
            idempotency_key,
            &fingerprint,
            |stored| match stored {
                StoredResult::Transition(value) => Some(value.clone()),
                _ => None,
            },
        )? {
            return Ok(receipt);
        }
        let record = state
            .intents
            .get(intent_id)
            .ok_or_else(|| BookingError::UnknownIntent(intent_id.to_owned()))?;
        if record.status != IntentStatus::Pending {
            return Err(BookingError::IntentNotPending(intent_id.to_owned()));
        }
        let revision = state.schedule_revision;
        if let Some(record) = state.intents.get_mut(intent_id) {
            record.status = IntentStatus::Rejected;
        }
        let receipt = Self::transition_receipt(
            &state,
            intent_id,
            TransitionDisposition::IntentRejected,
            now_micros,
            revision,
            revision,
        );
        Self::store(
            &mut state,
            Operation::RejectIntent,
            idempotency_key,
            fingerprint,
            StoredResult::Transition(receipt.clone()),
        );
        Ok(receipt)
    }

    /// Converts an active hold to a binding booking without changing occupancy.
    /// A revision advance records the owner-authorized lifecycle transition.
    pub fn accept_hold(
        &self,
        hold_id: &str,
        idempotency_key: &str,
        expected_schedule_revision: u64,
        accepted_at_micros: i64,
    ) -> Result<BookingReceipt, BookingError> {
        Self::validate_idempotency_key(idempotency_key)?;
        let mut state = self.lock()?;
        let fingerprint = Fingerprint::AcceptHold {
            hold_id: hold_id.to_owned(),
        };
        if let Some(receipt) = Self::replay(
            &state,
            Operation::AcceptHold,
            idempotency_key,
            &fingerprint,
            |stored| match stored {
                StoredResult::Booking(value) => Some((**value).clone()),
                _ => None,
            },
        )? {
            return Ok(receipt);
        }
        Self::check_revision(&state, expected_schedule_revision)?;
        let hold = state
            .holds
            .get(hold_id)
            .cloned()
            .ok_or_else(|| BookingError::UnknownHold(hold_id.to_owned()))?;
        if hold.status == HoldStatus::Expired || accepted_at_micros >= hold.expires_at_micros {
            return Err(BookingError::HoldExpired(hold_id.to_owned()));
        }
        if hold.status != HoldStatus::Active {
            return Err(BookingError::HoldNotActive(hold_id.to_owned()));
        }
        let intent = state
            .intents
            .get(&hold.request_id)
            .cloned()
            .ok_or_else(|| BookingError::UnknownIntent(hold.request_id.clone()))?;
        if intent.status != IntentStatus::Held {
            return Err(BookingError::IntentNotPending(hold.request_id.clone()));
        }
        if accepted_at_micros > intent.request.start_micros {
            return Err(BookingError::BookingAlreadyStarted(hold_id.to_owned()));
        }
        let before = state.schedule_revision;
        let after = Self::next_revision(before)?;
        state.schedule_revision = after;
        Self::append_schedule_event(
            &mut state,
            before,
            after,
            OwnerScheduleEventKind::HoldAccepted,
            hold_id,
            accepted_at_micros,
            None,
        );
        if let Some(record) = state.holds.get_mut(hold_id) {
            record.status = HoldStatus::Accepted;
        }
        if let Some(record) = state.intents.get_mut(&hold.request_id) {
            record.status = IntentStatus::Booked;
        }
        let request = intent.request;
        let booking_id = format!("booking:{}", request.request_id);
        let receipt = BookingReceipt {
            booking_id: booking_id.clone(),
            hold_id: hold_id.to_owned(),
            request_id: request.request_id,
            owner_id: state.config.owner_id.clone(),
            resource_id: state.config.resource_id.clone(),
            site_id: state.config.site_id.clone(),
            authority_reference: state.config.authority_reference.clone(),
            work_package_reference: request.work_package_reference,
            process_reference: request.process_reference,
            capability_reference: request.capability_reference,
            terms_reference: request.terms_reference,
            start_micros: request.start_micros,
            end_micros: request.end_micros,
            units: request.units,
            unit: request.unit,
            accepted_at_micros,
            schedule_revision_before: before,
            schedule_revision_after: after,
        };
        state.bookings.insert(
            booking_id,
            BookingRecord {
                receipt: receipt.clone(),
                status: BookingStatus::Accepted,
                execution_reference: None,
                executed_at_micros: None,
            },
        );
        Self::store(
            &mut state,
            Operation::AcceptHold,
            idempotency_key,
            fingerprint,
            StoredResult::Booking(Box::new(receipt.clone())),
        );
        Ok(receipt)
    }

    /// Releases an active, unexpired provisional hold.
    pub fn cancel_hold(
        &self,
        hold_id: &str,
        idempotency_key: &str,
        expected_schedule_revision: u64,
        reason: &str,
        now_micros: i64,
    ) -> Result<TransitionReceipt, BookingError> {
        Self::validate_idempotency_key(idempotency_key)?;
        if reason.trim().is_empty() {
            return Err(BookingError::InvalidRequest(
                "cancellation reason is required",
            ));
        }
        let mut state = self.lock()?;
        let fingerprint = Fingerprint::CancelHold {
            hold_id: hold_id.to_owned(),
            reason: reason.to_owned(),
        };
        if let Some(receipt) = Self::replay(
            &state,
            Operation::CancelHold,
            idempotency_key,
            &fingerprint,
            |stored| match stored {
                StoredResult::Transition(value) => Some(value.clone()),
                _ => None,
            },
        )? {
            return Ok(receipt);
        }
        Self::check_revision(&state, expected_schedule_revision)?;
        let hold = state
            .holds
            .get(hold_id)
            .cloned()
            .ok_or_else(|| BookingError::UnknownHold(hold_id.to_owned()))?;
        if now_micros >= hold.expires_at_micros || hold.status == HoldStatus::Expired {
            return Err(BookingError::HoldExpired(hold_id.to_owned()));
        }
        if hold.status != HoldStatus::Active {
            return Err(BookingError::HoldNotActive(hold_id.to_owned()));
        }
        let before = state.schedule_revision;
        let after = Self::next_revision(before)?;
        state.schedule_revision = after;
        Self::append_schedule_event(
            &mut state,
            before,
            after,
            OwnerScheduleEventKind::HoldCancelled,
            hold_id,
            now_micros,
            Some(reason.to_owned()),
        );
        if let Some(record) = state.holds.get_mut(hold_id) {
            record.status = HoldStatus::Cancelled;
        }
        if let Some(record) = state.intents.get_mut(&hold.request_id) {
            record.status = IntentStatus::Cancelled;
        }
        let receipt = Self::transition_receipt(
            &state,
            hold_id,
            TransitionDisposition::HoldCancelled,
            now_micros,
            before,
            after,
        );
        Self::store(
            &mut state,
            Operation::CancelHold,
            idempotency_key,
            fingerprint,
            StoredResult::Transition(receipt.clone()),
        );
        Ok(receipt)
    }

    /// Records the time-based expiry transition. Before expiry, it refuses to
    /// release the hold. Expired holds no longer count against capacity.
    pub fn expire_hold(
        &self,
        hold_id: &str,
        idempotency_key: &str,
        expected_schedule_revision: u64,
        now_micros: i64,
    ) -> Result<TransitionReceipt, BookingError> {
        Self::validate_idempotency_key(idempotency_key)?;
        let mut state = self.lock()?;
        let fingerprint = Fingerprint::ExpireHold {
            hold_id: hold_id.to_owned(),
        };
        if let Some(receipt) = Self::replay(
            &state,
            Operation::ExpireHold,
            idempotency_key,
            &fingerprint,
            |stored| match stored {
                StoredResult::Transition(value) => Some(value.clone()),
                _ => None,
            },
        )? {
            return Ok(receipt);
        }
        Self::check_revision(&state, expected_schedule_revision)?;
        let hold = state
            .holds
            .get(hold_id)
            .cloned()
            .ok_or_else(|| BookingError::UnknownHold(hold_id.to_owned()))?;
        if now_micros < hold.expires_at_micros {
            return Err(BookingError::HoldNotExpired(hold_id.to_owned()));
        }
        if hold.status != HoldStatus::Active {
            return Err(BookingError::HoldNotActive(hold_id.to_owned()));
        }
        let before = state.schedule_revision;
        let after = Self::next_revision(before)?;
        state.schedule_revision = after;
        Self::append_schedule_event(
            &mut state,
            before,
            after,
            OwnerScheduleEventKind::HoldExpired,
            hold_id,
            now_micros,
            None,
        );
        if let Some(record) = state.holds.get_mut(hold_id) {
            record.status = HoldStatus::Expired;
        }
        if let Some(record) = state.intents.get_mut(&hold.request_id) {
            record.status = IntentStatus::Expired;
        }
        let receipt = Self::transition_receipt(
            &state,
            hold_id,
            TransitionDisposition::HoldExpired,
            now_micros,
            before,
            after,
        );
        Self::store(
            &mut state,
            Operation::ExpireHold,
            idempotency_key,
            fingerprint,
            StoredResult::Transition(receipt.clone()),
        );
        Ok(receipt)
    }

    /// Cancels an accepted booking only before its start time. Once execution
    /// begins, the commitment cannot be released by ordinary cancellation.
    pub fn cancel_booking(
        &self,
        booking_id: &str,
        idempotency_key: &str,
        expected_schedule_revision: u64,
        reason: &str,
        now_micros: i64,
    ) -> Result<TransitionReceipt, BookingError> {
        Self::validate_idempotency_key(idempotency_key)?;
        if reason.trim().is_empty() {
            return Err(BookingError::InvalidRequest(
                "cancellation reason is required",
            ));
        }
        let mut state = self.lock()?;
        let fingerprint = Fingerprint::CancelBooking {
            booking_id: booking_id.to_owned(),
            reason: reason.to_owned(),
        };
        if let Some(receipt) = Self::replay(
            &state,
            Operation::CancelBooking,
            idempotency_key,
            &fingerprint,
            |stored| match stored {
                StoredResult::Transition(value) => Some(value.clone()),
                _ => None,
            },
        )? {
            return Ok(receipt);
        }
        Self::check_revision(&state, expected_schedule_revision)?;
        let booking = state
            .bookings
            .get(booking_id)
            .cloned()
            .ok_or_else(|| BookingError::UnknownBooking(booking_id.to_owned()))?;
        match booking.status {
            BookingStatus::Executed => {
                return Err(BookingError::BookingAlreadyExecuted(booking_id.to_owned()));
            }
            BookingStatus::Cancelled => {
                return Err(BookingError::BookingNotCancellable(booking_id.to_owned()));
            }
            BookingStatus::Accepted => {}
        }
        if now_micros >= booking.receipt.start_micros {
            return Err(BookingError::BookingAlreadyStarted(booking_id.to_owned()));
        }
        let before = state.schedule_revision;
        let after = Self::next_revision(before)?;
        state.schedule_revision = after;
        Self::append_schedule_event(
            &mut state,
            before,
            after,
            OwnerScheduleEventKind::BookingCancelled,
            booking_id,
            now_micros,
            Some(reason.to_owned()),
        );
        if let Some(record) = state.bookings.get_mut(booking_id) {
            record.status = BookingStatus::Cancelled;
        }
        let receipt = Self::transition_receipt(
            &state,
            booking_id,
            TransitionDisposition::BookingCancelled,
            now_micros,
            before,
            after,
        );
        Self::store(
            &mut state,
            Operation::CancelBooking,
            idempotency_key,
            fingerprint,
            StoredResult::Transition(receipt.clone()),
        );
        Ok(receipt)
    }

    /// Attaches execution evidence to an accepted booking. This does not
    /// assert accepted product output, quality release or payment.
    pub fn record_execution(
        &self,
        booking_id: &str,
        idempotency_key: &str,
        expected_schedule_revision: u64,
        execution_reference: &str,
        executed_at_micros: i64,
    ) -> Result<TransitionReceipt, BookingError> {
        Self::validate_idempotency_key(idempotency_key)?;
        if execution_reference.trim().is_empty() {
            return Err(BookingError::InvalidRequest(
                "execution_reference is required",
            ));
        }
        let mut state = self.lock()?;
        let fingerprint = Fingerprint::RecordExecution {
            booking_id: booking_id.to_owned(),
            execution_reference: execution_reference.to_owned(),
        };
        if let Some(receipt) = Self::replay(
            &state,
            Operation::RecordExecution,
            idempotency_key,
            &fingerprint,
            |stored| match stored {
                StoredResult::Transition(value) => Some(value.clone()),
                _ => None,
            },
        )? {
            return Ok(receipt);
        }
        Self::check_revision(&state, expected_schedule_revision)?;
        let booking = state
            .bookings
            .get(booking_id)
            .cloned()
            .ok_or_else(|| BookingError::UnknownBooking(booking_id.to_owned()))?;
        if booking.status != BookingStatus::Accepted {
            return Err(BookingError::BookingNotCancellable(booking_id.to_owned()));
        }
        if executed_at_micros < booking.receipt.start_micros {
            return Err(BookingError::BookingNotStarted(booking_id.to_owned()));
        }
        let before = state.schedule_revision;
        let after = Self::next_revision(before)?;
        state.schedule_revision = after;
        Self::append_schedule_event(
            &mut state,
            before,
            after,
            OwnerScheduleEventKind::ExecutionRecorded,
            booking_id,
            executed_at_micros,
            Some(execution_reference.to_owned()),
        );
        if let Some(record) = state.bookings.get_mut(booking_id) {
            record.status = BookingStatus::Executed;
            record.execution_reference = Some(execution_reference.to_owned());
            record.executed_at_micros = Some(executed_at_micros);
        }
        let receipt = Self::transition_receipt(
            &state,
            booking_id,
            TransitionDisposition::ExecutionRecorded,
            executed_at_micros,
            before,
            after,
        );
        Self::store(
            &mut state,
            Operation::RecordExecution,
            idempotency_key,
            fingerprint,
            StoredResult::Transition(receipt.clone()),
        );
        Ok(receipt)
    }

    /// Changes the owner-declared capacity schedule only when every active
    /// hold/booking still fits. This is an owner-authority operation, not a
    /// capacity-source authentication mechanism.
    pub fn replace_capacity(
        &self,
        new_capacity: CapacityPool,
        idempotency_key: &str,
        expected_schedule_revision: u64,
        now_micros: i64,
    ) -> Result<TransitionReceipt, BookingError> {
        Self::validate_idempotency_key(idempotency_key)?;
        let mut state = self.lock()?;
        let fingerprint = Fingerprint::ReplaceCapacity(new_capacity.clone());
        if let Some(receipt) = Self::replay(
            &state,
            Operation::ReplaceCapacity,
            idempotency_key,
            &fingerprint,
            |stored| match stored {
                StoredResult::Transition(value) => Some(value.clone()),
                _ => None,
            },
        )? {
            return Ok(receipt);
        }
        Self::check_revision(&state, expected_schedule_revision)?;
        new_capacity
            .validate()
            .map_err(|error| BookingError::InvalidCapacityInput(format!("{error:?}")))?;
        if new_capacity.resource_id != state.config.resource_id
            || new_capacity.unit != state.config.capacity.unit
        {
            return Err(BookingError::InvalidConfiguration(
                "capacity update must preserve resource identity and unit",
            ));
        }
        let reservations = Self::active_reservations(&state, now_micros);
        for reservation in &reservations {
            if reservation.start_micros < new_capacity.window_start_micros
                || reservation.end_micros > new_capacity.window_end_micros
            {
                return Err(BookingError::OutOfScheduleWindow);
            }
        }
        let assessment = Self::assess(&new_capacity, &reservations)?;
        if !assessment.feasible {
            return Err(BookingError::CapacityConflict(assessment.conflicts));
        }
        let before = state.schedule_revision;
        let after = Self::next_revision(before)?;
        state.schedule_revision = after;
        let resource_id = state.config.resource_id.clone();
        Self::append_schedule_event(
            &mut state,
            before,
            after,
            OwnerScheduleEventKind::CapacityScheduleReplaced,
            &resource_id,
            now_micros,
            None,
        );
        state.config.capacity = new_capacity;
        let receipt = Self::transition_receipt(
            &state,
            &state.config.resource_id.clone(),
            TransitionDisposition::CapacityScheduleReplaced,
            now_micros,
            before,
            after,
        );
        Self::store(
            &mut state,
            Operation::ReplaceCapacity,
            idempotency_key,
            fingerprint,
            StoredResult::Transition(receipt.clone()),
        );
        Ok(receipt)
    }

    /// A narrow read model that avoids returning the supplier's full schedule.
    pub fn snapshot(&self, now_micros: i64) -> Result<ResourceScheduleSnapshot, BookingError> {
        let state = self.lock()?;
        let active_hold_count = state
            .holds
            .values()
            .filter(|hold| hold.status == HoldStatus::Active && now_micros < hold.expires_at_micros)
            .count();
        let accepted_booking_count = state
            .bookings
            .values()
            .filter(|booking| {
                booking.status == BookingStatus::Accepted && booking.receipt.end_micros > now_micros
            })
            .count();
        let executed_booking_count = state
            .bookings
            .values()
            .filter(|booking| {
                booking.status == BookingStatus::Executed && booking.receipt.end_micros > now_micros
            })
            .count();
        Ok(ResourceScheduleSnapshot {
            owner_id: state.config.owner_id.clone(),
            resource_id: state.config.resource_id.clone(),
            site_id: state.config.site_id.clone(),
            schedule_revision: state.schedule_revision,
            active_hold_count,
            accepted_booking_count,
            executed_booking_count,
            capacity_window_start_micros: state.config.capacity.window_start_micros,
            capacity_window_end_micros: state.config.capacity.window_end_micros,
        })
    }

    /// Queries the owner-local request record to resolve an ambiguous client
    /// acknowledgement. This lookup is only as durable as this process state.
    pub fn lookup_booking_by_request(
        &self,
        request_id: &str,
    ) -> Result<Option<BookingReceipt>, BookingError> {
        let state = self.lock()?;
        Ok(state
            .bookings
            .values()
            .find(|booking| booking.receipt.request_id == request_id)
            .map(|booking| booking.receipt.clone()))
    }

    pub fn intent_status(
        &self,
        intent_id: &str,
        now_micros: i64,
    ) -> Result<Option<IntentStatus>, BookingError> {
        let state = self.lock()?;
        let Some(record) = state.intents.get(intent_id) else {
            return Ok(None);
        };
        if record.status == IntentStatus::Held
            && state.holds.values().any(|hold| {
                hold.request_id == intent_id
                    && hold.status == HoldStatus::Active
                    && now_micros >= hold.expires_at_micros
            })
        {
            return Ok(Some(IntentStatus::Expired));
        }
        Ok(Some(record.status))
    }

    pub fn hold_status(
        &self,
        hold_id: &str,
        now_micros: i64,
    ) -> Result<Option<HoldStatus>, BookingError> {
        let state = self.lock()?;
        Ok(state.holds.get(hold_id).map(|record| {
            if record.status == HoldStatus::Active && now_micros >= record.expires_at_micros {
                HoldStatus::Expired
            } else {
                record.status
            }
        }))
    }

    pub fn booking_status(&self, booking_id: &str) -> Result<Option<BookingStatus>, BookingError> {
        let state = self.lock()?;
        Ok(state.bookings.get(booking_id).map(|record| record.status))
    }

    pub fn execution_record(
        &self,
        booking_id: &str,
    ) -> Result<Option<(String, i64)>, BookingError> {
        let state = self.lock()?;
        let Some(record) = state.bookings.get(booking_id) else {
            return Ok(None);
        };
        Ok(record
            .execution_reference
            .clone()
            .zip(record.executed_at_micros))
    }

    pub fn schedule_events(&self) -> Result<Vec<OwnerScheduleEvent>, BookingError> {
        let state = self.lock()?;
        Ok(state.schedule_events.clone())
    }

    /// Reconstructs the monotonic schedule frontier from the local event stream.
    /// This detects missing/reordered transitions in this process snapshot; it
    /// does not authenticate the issuer or prove durable storage.
    pub fn verify_schedule_history(&self) -> Result<ScheduleHistoryReceipt, BookingError> {
        let state = self.lock()?;
        let mut revision = 0_u64;
        let mut valid = true;
        for (index, event) in state.schedule_events.iter().enumerate() {
            let expected_index =
                u64::try_from(index + 1).map_err(|_| BookingError::RevisionOverflow)?;
            let expected_after = event.revision_before.checked_add(1);
            if event.event_index != expected_index
                || event.revision_before != revision
                || expected_after != Some(event.revision_after)
            {
                valid = false;
                break;
            }
            revision = event.revision_after;
        }
        if revision != state.schedule_revision {
            valid = false;
        }
        Ok(ScheduleHistoryReceipt {
            valid,
            event_count: state.schedule_events.len(),
            reconstructed_revision: revision,
        })
    }

    fn lock(&self) -> Result<MutexGuard<'_, CoordinatorState>, BookingError> {
        self.state.lock().map_err(|_| BookingError::LockPoisoned)
    }

    fn append_schedule_event(
        state: &mut CoordinatorState,
        before: u64,
        after: u64,
        event_kind: OwnerScheduleEventKind,
        entity_id: &str,
        occurred_at_micros: i64,
        reason: Option<String>,
    ) {
        let event_index = u64::try_from(state.schedule_events.len() + 1)
            .expect("schedule event count fits in u64");
        state.schedule_events.push(OwnerScheduleEvent {
            event_index,
            revision_before: before,
            revision_after: after,
            event_kind,
            entity_id: entity_id.to_owned(),
            occurred_at_micros,
            reason,
        });
    }

    fn validate_idempotency_key(key: &str) -> Result<(), BookingError> {
        if key.trim().is_empty() {
            Err(BookingError::MissingIdempotencyKey)
        } else {
            Ok(())
        }
    }

    fn validate_request(
        config: &ResourceAuthorityConfig,
        request: &IntentRequest,
    ) -> Result<(), BookingError> {
        if request.request_id.trim().is_empty()
            || request.work_package_reference.trim().is_empty()
            || request.process_reference.trim().is_empty()
            || request.capability_reference.trim().is_empty()
            || request.terms_reference.trim().is_empty()
        {
            return Err(BookingError::InvalidRequest(
                "request and owner-reference fields are required",
            ));
        }
        if request.owner_id != config.owner_id
            || request.resource_id != config.resource_id
            || request.site_id != config.site_id
        {
            return Err(BookingError::InvalidRequest(
                "owner, resource and site must match this coordinator",
            ));
        }
        if request.unit != config.capacity.unit {
            return Err(BookingError::InvalidRequest(
                "request unit must match the resource capacity unit",
            ));
        }
        if request.start_micros >= request.end_micros {
            return Err(BookingError::InvalidRequest(
                "booking interval must be non-empty",
            ));
        }
        if request.units == 0 {
            return Err(BookingError::InvalidRequest(
                "booking units must be positive",
            ));
        }
        if request.start_micros < config.capacity.window_start_micros
            || request.end_micros > config.capacity.window_end_micros
        {
            return Err(BookingError::OutOfScheduleWindow);
        }
        Ok(())
    }

    fn check_revision(
        state: &CoordinatorState,
        expected_revision: u64,
    ) -> Result<(), BookingError> {
        if expected_revision != state.schedule_revision {
            return Err(BookingError::StaleScheduleRevision {
                expected: expected_revision,
                actual: state.schedule_revision,
            });
        }
        Ok(())
    }

    fn next_revision(revision: u64) -> Result<u64, BookingError> {
        revision
            .checked_add(1)
            .ok_or(BookingError::RevisionOverflow)
    }

    fn reservation_from_request(
        reservation_id: &str,
        request: &IntentRequest,
    ) -> CapacityReservation {
        CapacityReservation {
            reservation_id: reservation_id.to_owned(),
            resource_id: request.resource_id.clone(),
            unit: request.unit.clone(),
            start_micros: request.start_micros,
            end_micros: request.end_micros,
            units: request.units,
        }
    }

    fn active_reservations(state: &CoordinatorState, now_micros: i64) -> Vec<CapacityReservation> {
        let mut reservations = Vec::new();
        for hold in state.holds.values() {
            if hold.status == HoldStatus::Active
                && now_micros < hold.expires_at_micros
                && let Some(intent) = state.intents.get(&hold.request_id)
            {
                reservations.push(Self::reservation_from_request(
                    &hold.hold_id,
                    &intent.request,
                ));
            }
        }
        for booking in state.bookings.values() {
            if matches!(
                booking.status,
                BookingStatus::Accepted | BookingStatus::Executed
            ) {
                reservations.push(Self::reservation_from_request(
                    &booking.receipt.booking_id,
                    &IntentRequest {
                        request_id: booking.receipt.request_id.clone(),
                        owner_id: booking.receipt.owner_id.clone(),
                        resource_id: booking.receipt.resource_id.clone(),
                        site_id: booking.receipt.site_id.clone(),
                        work_package_reference: booking.receipt.work_package_reference.clone(),
                        process_reference: booking.receipt.process_reference.clone(),
                        capability_reference: booking.receipt.capability_reference.clone(),
                        terms_reference: booking.receipt.terms_reference.clone(),
                        start_micros: booking.receipt.start_micros,
                        end_micros: booking.receipt.end_micros,
                        units: booking.receipt.units,
                        unit: booking.receipt.unit.clone(),
                    },
                ));
            }
        }
        reservations
    }

    fn assess(
        capacity: &CapacityPool,
        reservations: &[CapacityReservation],
    ) -> Result<CapacityAssessment, BookingError> {
        assess_capacity(capacity, reservations)
            .map_err(|error| BookingError::InvalidCapacityInput(format!("{error:?}")))
    }

    fn transition_receipt(
        state: &CoordinatorState,
        entity_id: &str,
        disposition: TransitionDisposition,
        effective_at_micros: i64,
        before: u64,
        after: u64,
    ) -> TransitionReceipt {
        TransitionReceipt {
            entity_id: entity_id.to_owned(),
            owner_id: state.config.owner_id.clone(),
            resource_id: state.config.resource_id.clone(),
            disposition,
            effective_at_micros,
            schedule_revision_before: before,
            schedule_revision_after: after,
        }
    }

    fn replay<T: Clone>(
        state: &CoordinatorState,
        operation: Operation,
        key: &str,
        fingerprint: &Fingerprint,
        select: impl FnOnce(&StoredResult) -> Option<T>,
    ) -> Result<Option<T>, BookingError> {
        let operation_key = OperationKey {
            operation,
            key: key.to_owned(),
        };
        let Some(entry) = state.idempotency.get(&operation_key) else {
            return Ok(None);
        };
        if entry.fingerprint != *fingerprint {
            return Err(BookingError::IdempotencyConflict);
        }
        select(&entry.result)
            .map(Some)
            .ok_or(BookingError::IdempotencyConflict)
    }

    fn store(
        state: &mut CoordinatorState,
        operation: Operation,
        key: &str,
        fingerprint: Fingerprint,
        result: StoredResult,
    ) {
        state.idempotency.insert(
            OperationKey {
                operation,
                key: key.to_owned(),
            },
            IdempotencyEntry {
                fingerprint,
                result,
            },
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use manufacturing_common::capacity::{CapacityPool, CapacitySegment};
    use std::sync::{Arc, Barrier};
    use std::thread;

    fn config(capacity_units: u64) -> ResourceAuthorityConfig {
        ResourceAuthorityConfig {
            owner_id: "owner:machine-shop-a".into(),
            resource_id: "resource:test-bay-a".into(),
            site_id: "site:shop-a".into(),
            authority_reference: "authority:owner-booking-key-1".into(),
            capacity: CapacityPool {
                resource_id: "resource:test-bay-a".into(),
                unit: "parallel_test_slots".into(),
                window_start_micros: 0,
                window_end_micros: 100,
                segments: vec![CapacitySegment {
                    start_micros: 0,
                    end_micros: 100,
                    capacity_units,
                }],
            },
        }
    }

    fn request(request_id: &str, start: i64, end: i64) -> IntentRequest {
        IntentRequest {
            request_id: request_id.into(),
            owner_id: "owner:machine-shop-a".into(),
            resource_id: "resource:test-bay-a".into(),
            site_id: "site:shop-a".into(),
            work_package_reference: format!("work-package:{request_id}"),
            process_reference: "process:pressure-test-v1".into(),
            capability_reference: "capability:pressure-test-bay-v1".into(),
            terms_reference:
                "terms:sha256:aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
                    .into(),
            start_micros: start,
            end_micros: end,
            units: 1,
            unit: "parallel_test_slots".into(),
        }
    }

    fn coordinator(capacity: u64) -> ResourceBookingCoordinator {
        ResourceBookingCoordinator::new(config(capacity)).unwrap()
    }

    /// Deliberately simple independent tick-by-tick capacity oracle.
    /// It does not call manufacturing_common::assess_capacity.
    fn discrete_capacity_oracle(
        service: &ResourceBookingCoordinator,
        now_micros: i64,
    ) -> bool {
        let state = service.lock().unwrap();
        let pool = &state.config.capacity;
        for tick in pool.window_start_micros..pool.window_end_micros {
            let mut reserved_units = 0_u64;
            for hold in state.holds.values() {
                if hold.status == HoldStatus::Active && now_micros < hold.expires_at_micros {
                    if let Some(intent) = state.intents.get(&hold.request_id) {
                        let request = &intent.request;
                        if request.start_micros <= tick && tick < request.end_micros {
                            let Some(next) = reserved_units.checked_add(request.units) else {
                                return false;
                            };
                            reserved_units = next;
                        }
                    }
                }
            }
            for booking in state.bookings.values() {
                if matches!(
                    booking.status,
                    BookingStatus::Accepted | BookingStatus::Executed
                ) && booking.receipt.start_micros <= tick
                    && tick < booking.receipt.end_micros
                {
                    let Some(next) = reserved_units.checked_add(booking.receipt.units) else {
                        return false;
                    };
                    reserved_units = next;
                }
            }
            let Some(segment) = pool
                .segments
                .iter()
                .find(|segment| segment.start_micros <= tick && tick < segment.end_micros)
            else {
                return false;
            };
            if reserved_units > segment.capacity_units {
                return false;
            }
        }
        true
    }

    fn submit(coordinator: &ResourceBookingCoordinator, id: &str, start: i64, end: i64) {
        coordinator
            .submit_intent(request(id, start, end), &format!("submit:{id}"), 0)
            .unwrap();
    }

    #[test]
    fn intent_hold_booking_lifecycle_preserves_owner_revision_chain() {
        let service = coordinator(1);
        submit(&service, "job-1", 10, 20);
        let intent = service.intent_status("job-1", 0).unwrap();
        assert_eq!(intent, Some(IntentStatus::Pending));
        assert_eq!(service.snapshot(0).unwrap().active_hold_count, 0);

        let hold = service.place_hold("job-1", "hold:job-1", 0, 1, 30).unwrap();
        assert_eq!(hold.schedule_revision_before, 0);
        assert_eq!(hold.schedule_revision_after, 1);
        assert_eq!(service.snapshot(1).unwrap().active_hold_count, 1);

        let booking = service
            .accept_hold(&hold.hold_id, "accept:job-1", 1, 2)
            .unwrap();
        assert_eq!(booking.schedule_revision_before, 1);
        assert_eq!(booking.schedule_revision_after, 2);
        assert_eq!(
            service.booking_status(&booking.booking_id).unwrap(),
            Some(BookingStatus::Accepted)
        );
        assert_eq!(service.snapshot(2).unwrap().active_hold_count, 0);
        assert_eq!(service.snapshot(2).unwrap().accepted_booking_count, 1);
        assert_eq!(
            service.lookup_booking_by_request("job-1").unwrap(),
            Some(booking)
        );
    }

    #[test]
    fn simultaneous_last_slot_requests_accept_at_most_one_hold() {
        let service = Arc::new(coordinator(1));
        let contenders = 16_usize;
        for index in 0..contenders {
            submit(&service, &format!("race-{index}"), 10, 20);
        }
        let barrier = Arc::new(Barrier::new(contenders));
        let mut workers = Vec::new();
        for index in 0..contenders {
            let service = Arc::clone(&service);
            let barrier = Arc::clone(&barrier);
            workers.push(thread::spawn(move || {
                let id = format!("race-{index}");
                barrier.wait();
                service.place_hold(&id, &format!("hold:{id}"), 0, 1, 30)
            }));
        }
        let results = workers
            .into_iter()
            .map(|worker| worker.join().unwrap())
            .collect::<Vec<_>>();
        let accepted = results.iter().filter(|result| result.is_ok()).count();
        let stale = results
            .iter()
            .filter(|result| matches!(result, Err(BookingError::StaleScheduleRevision { .. })))
            .count();
        assert_eq!(accepted, 1);
        assert_eq!(stale, contenders - 1);
        assert_eq!(service.snapshot(1).unwrap().active_hold_count, 1);
        assert_eq!(service.snapshot(1).unwrap().schedule_revision, 1);
        let winner_index = results
            .iter()
            .position(Result::is_ok)
            .expect("exactly one request won the first reservation race");

        // Every loser refreshes the owner revision and retries. The
        // compare-and-set now succeeds, but the arithmetic owner rejects the
        // actual last-slot conflict for every contender.
        let retry_barrier = Arc::new(Barrier::new(contenders - 1));
        let mut retry_workers = Vec::new();
        for index in 0..contenders {
            if index == winner_index {
                continue;
            }
            let service = Arc::clone(&service);
            let barrier = Arc::clone(&retry_barrier);
            retry_workers.push(thread::spawn(move || {
                let id = format!("race-{index}");
                barrier.wait();
                service.place_hold(&id, &format!("hold:{id}:retry"), 1, 2, 30)
            }));
        }
        let retries = retry_workers
            .into_iter()
            .map(|worker| worker.join().unwrap())
            .collect::<Vec<_>>();
        assert_eq!(retries.len(), contenders - 1);
        assert!(
            retries
                .iter()
                .all(|result| matches!(result, Err(BookingError::CapacityConflict(_))))
        );
        assert_eq!(service.snapshot(2).unwrap().active_hold_count, 1);
        assert_eq!(service.snapshot(2).unwrap().schedule_revision, 1);
    }

    #[test]
    fn exact_hold_retry_returns_same_receipt_and_changed_payload_conflicts() {
        let service = coordinator(1);
        submit(&service, "retry-1", 10, 20);
        let first = service.place_hold("retry-1", "same-key", 0, 1, 30).unwrap();
        let replay = service
            .place_hold("retry-1", "same-key", 99, 2, 30)
            .unwrap();
        assert_eq!(first, replay);
        assert_eq!(
            service.place_hold("retry-1", "same-key", 0, 2, 31),
            Err(BookingError::IdempotencyConflict)
        );
        assert_eq!(service.snapshot(2).unwrap().active_hold_count, 1);
    }

    #[test]
    fn half_open_touching_bookings_do_not_conflict() {
        let service = coordinator(1);
        submit(&service, "first", 10, 20);
        let hold_a = service.place_hold("first", "hold:first", 0, 0, 50).unwrap();
        let booking_a = service
            .accept_hold(&hold_a.hold_id, "accept:first", 1, 1)
            .unwrap();

        submit(&service, "second", 20, 30);
        let hold_b = service
            .place_hold("second", "hold:second", 2, 2, 50)
            .unwrap();
        assert_eq!(hold_b.schedule_revision_after, 3);
        assert_eq!(service.snapshot(2).unwrap().accepted_booking_count, 1);
        assert_eq!(
            service.booking_status(&booking_a.booking_id).unwrap(),
            Some(BookingStatus::Accepted)
        );
    }

    #[test]
    fn hold_and_acceptance_respect_the_exact_booking_start_boundary() {
        let service = coordinator(1);
        submit(&service, "past-start", 10, 20);
        assert_eq!(
            service.place_hold("past-start", "hold:past", 0, 11, 30),
            Err(BookingError::InvalidRequest(
                "a new hold cannot begin in the past"
            ))
        );
        assert_eq!(service.snapshot(11).unwrap().schedule_revision, 0);

        submit(&service, "start-boundary", 10, 20);
        let hold = service
            .place_hold("start-boundary", "hold:start", 0, 1, 30)
            .unwrap();
        assert_eq!(
            service.accept_hold(&hold.hold_id, "accept:after-start", 1, 11),
            Err(BookingError::BookingAlreadyStarted(hold.hold_id.clone()))
        );
        assert_eq!(
            service.hold_status(&hold.hold_id, 10).unwrap(),
            Some(HoldStatus::Active)
        );

        let booking = service
            .accept_hold(&hold.hold_id, "accept:at-start", 1, 10)
            .unwrap();
        assert_eq!(booking.accepted_at_micros, booking.start_micros);
        assert_eq!(
            service.booking_status(&booking.booking_id).unwrap(),
            Some(BookingStatus::Accepted)
        );
    }

    #[test]
    fn expired_hold_can_be_released_but_cannot_be_accepted() {
        let service = coordinator(1);
        submit(&service, "expires", 10, 20);
        let hold = service
            .place_hold("expires", "hold:expires", 0, 1, 5)
            .unwrap();
        assert_eq!(
            service.accept_hold(&hold.hold_id, "accept:expired", 1, 5),
            Err(BookingError::HoldExpired(hold.hold_id.clone()))
        );
        assert_eq!(
            service.hold_status(&hold.hold_id, 5).unwrap(),
            Some(HoldStatus::Expired)
        );
        assert_eq!(
            service.intent_status("expires", 5).unwrap(),
            Some(IntentStatus::Expired)
        );
        assert_eq!(
            service
                .expire_hold(&hold.hold_id, "expire:1", 1, 5)
                .unwrap()
                .disposition,
            TransitionDisposition::HoldExpired
        );
        assert_eq!(
            service.hold_status(&hold.hold_id, 5).unwrap(),
            Some(HoldStatus::Expired)
        );
        assert_eq!(service.snapshot(5).unwrap().active_hold_count, 0);
    }

    #[test]
    fn cancelled_hold_and_future_booking_release_only_their_own_capacity() {
        let service = coordinator(1);
        submit(&service, "cancel-hold", 10, 20);
        let hold = service
            .place_hold("cancel-hold", "hold:cancel", 0, 1, 50)
            .unwrap();
        service
            .cancel_hold(&hold.hold_id, "cancel:hold", 1, "buyer withdrew", 2)
            .unwrap();
        assert_eq!(service.snapshot(2).unwrap().active_hold_count, 0);

        submit(&service, "cancel-booking", 10, 20);
        let next_hold = service
            .place_hold("cancel-booking", "hold:booking", 2, 3, 60)
            .unwrap();
        let booking = service
            .accept_hold(&next_hold.hold_id, "accept:booking", 3, 4)
            .unwrap();
        service
            .cancel_booking(
                &booking.booking_id,
                "cancel:booking",
                4,
                "order withdrawn",
                5,
            )
            .unwrap();
        assert_eq!(
            service.booking_status(&booking.booking_id).unwrap(),
            Some(BookingStatus::Cancelled)
        );
        assert_eq!(service.snapshot(5).unwrap().accepted_booking_count, 0);
    }

    #[test]
    fn booking_cannot_be_cancelled_after_start_or_execution() {
        let service = coordinator(1);
        submit(&service, "started", 10, 20);
        let hold = service
            .place_hold("started", "hold:started", 0, 1, 50)
            .unwrap();
        let booking = service
            .accept_hold(&hold.hold_id, "accept:started", 1, 2)
            .unwrap();
        assert_eq!(
            service.cancel_booking(&booking.booking_id, "cancel:started", 2, "late", 10),
            Err(BookingError::BookingAlreadyStarted(
                booking.booking_id.clone()
            ))
        );
        service
            .record_execution(
                &booking.booking_id,
                "execute:started",
                2,
                "execution:proof-1",
                11,
            )
            .unwrap();
        assert_eq!(
            service.cancel_booking(&booking.booking_id, "cancel:executed", 3, "late", 12),
            Err(BookingError::BookingAlreadyExecuted(booking.booking_id))
        );
    }

    #[test]
    fn capacity_reduction_cannot_overbook_existing_holds_or_bookings() {
        let service = coordinator(2);
        submit(&service, "one", 10, 20);
        submit(&service, "two", 10, 20);
        let first = service.place_hold("one", "hold:one", 0, 1, 50).unwrap();
        let second = service.place_hold("two", "hold:two", 1, 1, 50).unwrap();
        assert_eq!(second.schedule_revision_after, 2);
        let reduced = CapacityPool {
            resource_id: "resource:test-bay-a".into(),
            unit: "parallel_test_slots".into(),
            window_start_micros: 0,
            window_end_micros: 100,
            segments: vec![CapacitySegment {
                start_micros: 0,
                end_micros: 100,
                capacity_units: 1,
            }],
        };
        assert!(matches!(
            service.replace_capacity(reduced, "capacity:reduce", 2, 2),
            Err(BookingError::CapacityConflict(_))
        ));
        assert_eq!(service.snapshot(2).unwrap().active_hold_count, 2);
        assert_eq!(service.snapshot(2).unwrap().schedule_revision, 2);
        assert_eq!(
            service.hold_status(&first.hold_id, 2).unwrap(),
            Some(HoldStatus::Active)
        );
    }

    #[test]
    fn stale_revision_and_identity_mismatches_fail_closed() {
        let service = coordinator(1);
        let mut wrong = request("wrong-site", 10, 20);
        wrong.site_id = "site:another-shop".into();
        assert!(matches!(
            service.submit_intent(wrong, "intent:wrong", 0),
            Err(BookingError::InvalidRequest(_))
        ));

        submit(&service, "stale", 10, 20);
        service.place_hold("stale", "hold:stale", 0, 1, 50).unwrap();
        submit(&service, "stale-2", 10, 20);
        assert_eq!(
            service.place_hold("stale-2", "hold:stale-2", 0, 2, 50),
            Err(BookingError::StaleScheduleRevision {
                expected: 0,
                actual: 1
            })
        );
        assert_eq!(service.snapshot(2).unwrap().active_hold_count, 1);
    }

    #[test]
    fn owner_schedule_history_reconstructs_every_capacity_revision() {
        let service = coordinator(1);
        submit(&service, "history", 10, 20);
        let hold = service
            .place_hold("history", "hold:history", 0, 1, 40)
            .unwrap();
        let booking = service
            .accept_hold(&hold.hold_id, "accept:history", 1, 2)
            .unwrap();
        service
            .record_execution(
                &booking.booking_id,
                "execute:history",
                2,
                "execution:history-proof",
                11,
            )
            .unwrap();

        let history = service.verify_schedule_history().unwrap();
        assert!(history.valid);
        assert_eq!(history.event_count, 3);
        assert_eq!(history.reconstructed_revision, 3);
        let events = service.schedule_events().unwrap();
        assert_eq!(events[0].event_kind, OwnerScheduleEventKind::HoldPlaced);
        assert_eq!(events[1].event_kind, OwnerScheduleEventKind::HoldAccepted);
        assert_eq!(
            events[2].event_kind,
            OwnerScheduleEventKind::ExecutionRecorded
        );
        assert_eq!(
            service.execution_record(&booking.booking_id).unwrap(),
            Some(("execution:history-proof".into(), 11))
        );
    }

    #[test]
    fn generated_booking_history_matches_independent_discrete_capacity_oracle() {
        let service = coordinator(3);
        let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
        let mut active_holds = Vec::new();

        for index in 0..150 {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            let start = 10 + ((seed >> 32) % 70) as i64;
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            let duration = 1 + ((seed >> 24) % 20) as i64;
            let mut item = request(&format!("generated-{index}"), start, start + duration);
            item.units = 1 + (seed % 2);

            service
                .submit_intent(item, &format!("submit:generated-{index}"), 0)
                .unwrap();
            let revision = service.snapshot(0).unwrap().schedule_revision;
            match service.place_hold(
                &format!("generated-{index}"),
                &format!("hold:generated-{index}"),
                revision,
                0,
                100,
            ) {
                Ok(hold) => {
                    active_holds.push(hold.hold_id.clone());
                    match seed % 4 {
                        0 => {
                            service
                                .accept_hold(
                                    &hold.hold_id,
                                    &format!("accept:generated-{index}"),
                                    hold.schedule_revision_after,
                                    0,
                                )
                                .unwrap();
                        }
                        1 => {
                            service
                                .cancel_hold(
                                    &hold.hold_id,
                                    &format!("cancel:generated-{index}"),
                                    hold.schedule_revision_after,
                                    "generated cancellation",
                                    0,
                                )
                                .unwrap();
                        }
                        _ => {}
                    }
                }
                Err(BookingError::CapacityConflict(_)) => {}
                Err(error) => panic!("unexpected generated request failure: {error:?}"),
            }
            assert!(
                discrete_capacity_oracle(&service, 0),
                "oracle detected over-capacity state after generated request {index}"
            );
            assert!(service.verify_schedule_history().unwrap().valid);
        }

        for hold_id in active_holds {
            if service.hold_status(&hold_id, 100).unwrap() == Some(HoldStatus::Expired) {
                let revision = service.snapshot(100).unwrap().schedule_revision;
                service
                    .expire_hold(
                        &hold_id,
                        &format!("expire:{hold_id}"),
                        revision,
                        100,
                    )
                    .unwrap();
            }
            assert!(discrete_capacity_oracle(&service, 100));
            assert!(service.verify_schedule_history().unwrap().valid);
        }
    }

    #[test]
    fn rejected_intent_never_consumes_capacity() {
        let service = coordinator(1);
        submit(&service, "reject", 10, 20);
        let receipt = service
            .reject_intent("reject", "reject:1", "scope not eligible", 1)
            .unwrap();
        assert_eq!(receipt.disposition, TransitionDisposition::IntentRejected);
        assert_eq!(
            receipt.schedule_revision_before,
            receipt.schedule_revision_after
        );
        assert_eq!(
            service.intent_status("reject", 1).unwrap(),
            Some(IntentStatus::Rejected)
        );
        assert_eq!(service.snapshot(1).unwrap().active_hold_count, 0);
    }
}
