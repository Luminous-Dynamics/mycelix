// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Durable one-resource PostgreSQL booking authority adapter.
//!
//! The adapter reuses the #7119 reference state machine's public request and
//! receipt types and delegates interval arithmetic to #6993. It does not
//! implement multi-resource atomicity, an ERP/MES adapter, an independent
//! lease issuer, or a production KMS/HSM agent.

use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};
use manufacturing_common::capacity::{
    CapacityConflict, CapacityPool, CapacityReservation, assess_capacity,
};
use resource_booking_v1::{
    BookingReceipt, HoldReceipt, IntentReceipt, IntentRequest, ResourceAuthorityConfig,
};
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use sqlx::postgres::PgPool;
use sqlx::{Postgres, Row, Transaction};
use std::collections::BTreeMap;
use std::sync::Arc;
use thiserror::Error;

const MAX_SERIALIZATION_RETRIES: u32 = 8;
const WRITE_LEASE_DOMAIN: &[u8] = b"mycelix-resource-booking-write-lease-v1\0";
const BOOKING_RECEIPT_DOMAIN: &[u8] = b"mycelix-resource-booking-receipt-v1\0";

#[derive(Debug, Error)]
pub enum DurableBookingError {
    #[error("PostgreSQL operation failed: {0}")]
    Sql(String),
    #[error("transaction serialization failed; retry the complete transaction: {0}")]
    RetryableTransaction(String),
    #[error("transaction serialization failed after bounded retry: {0}")]
    SerializationExhausted(String),
    #[error("commit outcome is indeterminate; query the exact idempotency key: {0}")]
    IndeterminateCommit(String),
    #[error("invalid booking request: {0}")]
    InvalidRequest(&'static str),
    #[error("resource identity or capacity configuration conflicts with the registered owner record")]
    ResourceConfigurationConflict,
    #[error("resource does not exist: {0}")]
    UnknownResource(String),
    #[error("intent does not exist: {0}")]
    UnknownIntent(String),
    #[error("intent is not pending: {0}")]
    IntentNotPending(String),
    #[error("hold does not exist: {0}")]
    UnknownHold(String),
    #[error("hold is not active: {0}")]
    HoldNotActive(String),
    #[error("hold expired: {0}")]
    HoldExpired(String),
    #[error("booking interval has already started: {0}")]
    BookingAlreadyStarted(String),
    #[error("stale schedule revision: expected {expected}, actual {actual}")]
    StaleScheduleRevision { expected: u64, actual: u64 },
    #[error("schedule revision overflow")]
    RevisionOverflow,
    #[error("idempotency key is empty")]
    MissingIdempotencyKey,
    #[error("same idempotency key was reused with a different request")]
    IdempotencyConflict,
    #[error("capacity conflict: {0:?}")]
    CapacityConflict(Vec<CapacityConflict>),
    #[error("invalid capacity input: {0}")]
    InvalidCapacity(String),
    #[error("write lease is absent, expired, untrusted, or does not authorize this operation")]
    WriteLeaseRejected,
    #[error("database identity does not match the externally issued write lease")]
    DatabaseIdentityMismatch,
    #[error("a stale or conflicting write lease generation was presented")]
    WriteFenceRejected,
    #[error("receipt signer is not in the configured trust set or returned an invalid signature")]
    ReceiptSignerRejected,
    #[error("write lease issuer is not in the configured trust set or returned an invalid signature")]
    LeaseIssuerRejected,
    #[error("schedule event history is incomplete or inconsistent")]
    InvalidScheduleHistory,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BookingWriteScope {
    ProvisionResource,
    SubmitIntent,
    PlaceHold,
    AcceptHold,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BookingWriteLeaseClaimsV1 {
    pub lease_id: String,
    pub deployment_id: String,
    pub owner_id: String,
    pub resource_id: String,
    pub primary_id: String,
    pub database_system_identifier: String,
    pub timeline_id: u32,
    pub generation: u64,
    pub valid_from_micros: i64,
    pub expires_at_micros: i64,
    pub scopes: Vec<BookingWriteScope>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedBookingWriteLeaseV1 {
    pub claims: BookingWriteLeaseClaimsV1,
    pub issuer_key_id: String,
    pub issuer_public_key: [u8; 32],
    pub signature: Vec<u8>,
}

impl SignedBookingWriteLeaseV1 {
    pub fn sign(
        claims: BookingWriteLeaseClaimsV1,
        issuer_key_id: impl Into<String>,
        key: &SigningKey,
    ) -> Result<Self, DurableBookingError> {
        let issuer_key_id = issuer_key_id.into();
        if issuer_key_id.trim().is_empty() || issuer_key_id.len() > 256 {
            return Err(DurableBookingError::InvalidRequest(
                "lease issuer key id must contain 1-256 bytes",
            ));
        }
        let issuer_public_key = key.verifying_key().to_bytes();
        let message = lease_signing_bytes(&claims, &issuer_key_id, &issuer_public_key)?;
        let signature = key.sign(&message).to_bytes().to_vec();
        Ok(Self {
            claims,
            issuer_key_id,
            issuer_public_key,
            signature,
        })
    }

    fn digest(&self) -> Result<[u8; 32], DurableBookingError> {
        let encoded = serde_json::to_vec(self)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        Ok(Sha256::digest(encoded).into())
    }
}

/// A lease provider is an external authority boundary. Production providers
/// should read a short-lived signed lease from an independently operated
/// issuer and must not keep issuer private keys on the database/API host.
pub trait BookingWriteLeaseProvider: Send + Sync {
    fn current_lease(
        &self,
        owner_id: &str,
        resource_id: &str,
        scope: BookingWriteScope,
    ) -> Result<SignedBookingWriteLeaseV1, DurableBookingError>;
}

/// HSM/KMS/remote-signer compatible boundary for signed owner booking receipts.
/// Every returned signature is independently verified before it is persisted.
pub trait BookingReceiptSigner: Send + Sync {
    fn key_id(&self) -> &str;
    fn verifying_key(&self) -> VerifyingKey;
    fn sign_message(&self, message: &[u8]) -> Result<Vec<u8>, DurableBookingError>;
}

pub struct SoftwareBookingReceiptSigner {
    key_id: String,
    key: SigningKey,
}

impl SoftwareBookingReceiptSigner {
    pub fn new(key_id: impl Into<String>, key: SigningKey) -> Result<Self, DurableBookingError> {
        let key_id = key_id.into();
        if key_id.trim().is_empty() || key_id.len() > 256 {
            return Err(DurableBookingError::InvalidRequest(
                "receipt signer key id must contain 1-256 bytes",
            ));
        }
        Ok(Self {
            key_id: key_id.trim().to_owned(),
            key,
        })
    }
}

impl BookingReceiptSigner for SoftwareBookingReceiptSigner {
    fn key_id(&self) -> &str {
        &self.key_id
    }

    fn verifying_key(&self) -> VerifyingKey {
        self.key.verifying_key()
    }

    fn sign_message(&self, message: &[u8]) -> Result<Vec<u8>, DurableBookingError> {
        Ok(self.key.sign(message).to_bytes().to_vec())
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SignedBookingReceiptV1 {
    pub receipt: BookingReceipt,
    pub signer_key_id: String,
    pub signer_public_key: [u8; 32],
    pub signature: Vec<u8>,
}

impl SignedBookingReceiptV1 {
    fn signing_bytes(
        receipt: &BookingReceipt,
        signer_key_id: &str,
        signer_public_key: &[u8; 32],
    ) -> Result<Vec<u8>, DurableBookingError> {
        let encoded = serde_json::to_vec(&json!({
            "receipt": receipt,
            "signer_key_id": signer_key_id,
            "signer_public_key": signer_public_key,
        }))
        .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        let mut message = Vec::with_capacity(BOOKING_RECEIPT_DOMAIN.len() + encoded.len());
        message.extend_from_slice(BOOKING_RECEIPT_DOMAIN);
        message.extend_from_slice(&encoded);
        Ok(message)
    }

    pub fn verify(
        &self,
        trusted_keys: &BTreeMap<String, [u8; 32]>,
    ) -> Result<(), DurableBookingError> {
        let trusted = trusted_keys
            .get(&self.signer_key_id)
            .ok_or(DurableBookingError::ReceiptSignerRejected)?;
        if trusted != &self.signer_public_key {
            return Err(DurableBookingError::ReceiptSignerRejected);
        }
        let key = VerifyingKey::from_bytes(trusted)
            .map_err(|_| DurableBookingError::ReceiptSignerRejected)?;
        let signature = Signature::from_slice(&self.signature)
            .map_err(|_| DurableBookingError::ReceiptSignerRejected)?;
        key.verify(
            &Self::signing_bytes(&self.receipt, &self.signer_key_id, &self.signer_public_key)?,
            &signature,
        )
            .map_err(|_| DurableBookingError::ReceiptSignerRejected)
    }
}

#[derive(Clone, Debug)]
pub struct PostgresBookingConfig {
    pub deployment_id: String,
    /// Operator-defined primary identity, independently bound by the write lease.
    pub primary_id: String,
    pub max_serialization_retries: u32,
}

impl PostgresBookingConfig {
    pub fn new(deployment_id: impl Into<String>, primary_id: impl Into<String>) -> Self {
        Self {
            deployment_id: deployment_id.into(),
            primary_id: primary_id.into(),
            max_serialization_retries: MAX_SERIALIZATION_RETRIES,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ResourceRegistrationReceipt {
    pub owner_id: String,
    pub resource_id: String,
    pub site_id: String,
    pub initial_schedule_revision: u64,
    pub capacity_digest: [u8; 32],
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ScheduleHistoryReceipt {
    pub valid: bool,
    pub event_count: usize,
    pub reconstructed_revision: u64,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct DurableResourceSnapshot {
    pub owner_id: String,
    pub resource_id: String,
    pub site_id: String,
    pub schedule_revision: u64,
    pub active_hold_count: usize,
    pub accepted_booking_count: usize,
    pub capacity_digest: [u8; 32],
}

#[derive(Clone)]
struct ResourceRow {
    site_id: String,
    authority_reference: String,
    schedule_revision: u64,
    capacity: CapacityPool,
}

pub struct PostgresResourceBookingStore {
    pool: PgPool,
    config: PostgresBookingConfig,
    receipt_signer: Arc<dyn BookingReceiptSigner>,
    trusted_receipt_keys: BTreeMap<String, [u8; 32]>,
    lease_provider: Arc<dyn BookingWriteLeaseProvider>,
    trusted_lease_keys: BTreeMap<String, [u8; 32]>,
}

impl PostgresResourceBookingStore {
    pub fn new(
        pool: PgPool,
        config: PostgresBookingConfig,
        receipt_signer: Arc<dyn BookingReceiptSigner>,
        trusted_receipt_keys: BTreeMap<String, [u8; 32]>,
        lease_provider: Arc<dyn BookingWriteLeaseProvider>,
        trusted_lease_keys: BTreeMap<String, [u8; 32]>,
    ) -> Result<Self, DurableBookingError> {
        if config.deployment_id.trim().is_empty() || config.primary_id.trim().is_empty() {
            return Err(DurableBookingError::InvalidRequest(
                "deployment_id and primary_id are required",
            ));
        }
        if config.max_serialization_retries == 0 || config.max_serialization_retries > 64 {
            return Err(DurableBookingError::InvalidRequest(
                "max_serialization_retries must be between 1 and 64",
            ));
        }
        if trusted_receipt_keys.get(receipt_signer.key_id())
            != Some(&receipt_signer.verifying_key().to_bytes())
        {
            return Err(DurableBookingError::ReceiptSignerRejected);
        }
        if trusted_lease_keys.is_empty() {
            return Err(DurableBookingError::LeaseIssuerRejected);
        }
        for public_key in trusted_lease_keys.values() {
            VerifyingKey::from_bytes(public_key)
                .map_err(|_| DurableBookingError::LeaseIssuerRejected)?;
        }
        Ok(Self {
            pool,
            config,
            receipt_signer,
            trusted_receipt_keys,
            lease_provider,
            trusted_lease_keys,
        })
    }

    /// Applies idempotent schema creation. Production deployments should run
    /// migrations from a controlled job and disable runtime schema mutation.
    pub async fn migrate(&self) -> Result<(), DurableBookingError> {
        for statement in MIGRATION_SQL {
            sqlx::query(statement)
                .execute(&self.pool)
                .await
                .map_err(map_sql)?;
        }
        Ok(())
    }

    pub async fn register_resource(
        &self,
        config: ResourceAuthorityConfig,
    ) -> Result<ResourceRegistrationReceipt, DurableBookingError> {
        validate_resource_config(&config)?;
        let capacity_digest = digest_json(&config.capacity)?;
        let lease = self.acquire_lease(
            &config.owner_id,
            &config.resource_id,
            BookingWriteScope::ProvisionResource,
        )?;
        let resource_key = resource_lock_key(&config.owner_id, &config.resource_id);

        let mut transaction = self.begin_serializable().await?;
        lock_resource(&mut transaction, &resource_key).await?;
        let database_now_micros = self
            .enforce_write_lease(
                &mut transaction,
                &lease,
                &config.owner_id,
                &config.resource_id,
                BookingWriteScope::ProvisionResource,
            )
            .await?;

        let existing = sqlx::query(
            r#"
            SELECT site_id, authority_reference, schedule_revision,
                   active_capacity_version
            FROM resource_booking_resources
            WHERE owner_id = $1 AND resource_id = $2
            FOR UPDATE
            "#,
        )
        .bind(&config.owner_id)
        .bind(&config.resource_id)
        .fetch_optional(&mut *transaction)
        .await
        .map_err(map_sql)?;

        if let Some(row) = existing {
            let site_id: String = row.try_get("site_id").map_err(map_sql)?;
            let authority_reference: String =
                row.try_get("authority_reference").map_err(map_sql)?;
            let version: i64 = row.try_get("active_capacity_version").map_err(map_sql)?;
            let stored_digest: Vec<u8> = sqlx::query_scalar(
                r#"
                SELECT capacity_digest
                FROM resource_booking_capacity_versions
                WHERE owner_id = $1 AND resource_id = $2 AND version = $3
                "#,
            )
            .bind(&config.owner_id)
            .bind(&config.resource_id)
            .bind(version)
            .fetch_one(&mut *transaction)
            .await
            .map_err(map_sql)?;
            if site_id != config.site_id
                || authority_reference != config.authority_reference
                || stored_digest.as_slice() != capacity_digest.as_slice()
            {
                return Err(DurableBookingError::ResourceConfigurationConflict);
            }
            let schedule_revision: i64 = row.try_get("schedule_revision").map_err(map_sql)?;
            transaction.commit().await.map_err(map_commit)?;
            return Ok(ResourceRegistrationReceipt {
                owner_id: config.owner_id,
                resource_id: config.resource_id,
                site_id: config.site_id,
                initial_schedule_revision: to_u64(schedule_revision)?,
                capacity_digest,
            });
        }

        let capacity_json = serde_json::to_value(&config.capacity)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        sqlx::query(
            r#"
            INSERT INTO resource_booking_capacity_versions (
                owner_id, resource_id, version, capacity_digest, capacity_json, created_at_micros
            ) VALUES ($1, $2, 1, $3, $4, $5)
            "#,
        )
        .bind(&config.owner_id)
        .bind(&config.resource_id)
        .bind(capacity_digest.to_vec())
        .bind(capacity_json)
        .bind(database_now_micros)
        .execute(&mut *transaction)
        .await
        .map_err(map_sql)?;
        sqlx::query(
            r#"
            INSERT INTO resource_booking_resources (
                owner_id, resource_id, site_id, authority_reference,
                schedule_revision, active_capacity_version, created_at_micros
            ) VALUES ($1, $2, $3, $4, 0, 1, $5)
            "#,
        )
        .bind(&config.owner_id)
        .bind(&config.resource_id)
        .bind(&config.site_id)
        .bind(&config.authority_reference)
        .bind(database_now_micros)
        .execute(&mut *transaction)
        .await
        .map_err(map_sql)?;

        self.enforce_write_lease(
            &mut transaction,
            &lease,
            &config.owner_id,
            &config.resource_id,
            BookingWriteScope::ProvisionResource,
        )
        .await?;
        transaction.commit().await.map_err(map_commit)?;
        Ok(ResourceRegistrationReceipt {
            owner_id: config.owner_id,
            resource_id: config.resource_id,
            site_id: config.site_id,
            initial_schedule_revision: 0,
            capacity_digest,
        })
    }

    pub async fn submit_intent(
        &self,
        request: IntentRequest,
        idempotency_key: &str,
    ) -> Result<IntentReceipt, DurableBookingError> {
        validate_idempotency_key(idempotency_key)?;
        validate_request_fields(&request)?;
        let fingerprint = digest_json(&request)?;
        let resource_key = resource_lock_key(&request.owner_id, &request.resource_id);
        let mut last_retry_error = String::new();

        for attempt in 0..self.config.max_serialization_retries {
            match self
                .submit_intent_once(&request, idempotency_key, fingerprint, &resource_key)
                .await
            {
                Ok(receipt) => return Ok(receipt),
                Err(DurableBookingError::RetryableTransaction(message)) => {
                    last_retry_error = message;
                    retry_pause(attempt).await;
                }
                Err(error) => return Err(error),
            }
        }
        Err(DurableBookingError::SerializationExhausted(last_retry_error))
    }

    async fn submit_intent_once(
        &self,
        request: &IntentRequest,
        idempotency_key: &str,
        fingerprint: [u8; 32],
        resource_key: &str,
    ) -> Result<IntentReceipt, DurableBookingError> {
        let mut transaction = self.begin_serializable().await?;
        lock_resource(&mut transaction, resource_key).await?;

        if let Some(value) = self
            .load_idempotent_result::<IntentReceipt>(
                &mut transaction,
                &request.owner_id,
                &request.resource_id,
                "submit_intent",
                idempotency_key,
                &fingerprint,
            )
            .await?
        {
            transaction.commit().await.map_err(map_commit)?;
            return Ok(value);
        }

        let lease = self.acquire_lease(
            &request.owner_id,
            &request.resource_id,
            BookingWriteScope::SubmitIntent,
        )?;
        let database_now_micros = self
            .enforce_write_lease(
                &mut transaction,
                &lease,
                &request.owner_id,
                &request.resource_id,
                BookingWriteScope::SubmitIntent,
            )
            .await?;

        let resource = self
            .load_resource(&mut transaction, &request.owner_id, &request.resource_id)
            .await?;
        validate_request_against_resource(request, &resource)?;
        let receipt = IntentReceipt {
            request_id: request.request_id.clone(),
            owner_id: request.owner_id.clone(),
            resource_id: request.resource_id.clone(),
            received_at_micros: database_now_micros,
            observed_schedule_revision: resource.schedule_revision,
        };
        let request_json = serde_json::to_value(request)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        sqlx::query(
            r#"
            INSERT INTO resource_booking_intents (
                request_id, owner_id, resource_id, request_digest, request_json,
                status, received_at_micros
            ) VALUES ($1, $2, $3, $4, $5, 'pending', $6)
            "#,
        )
        .bind(&request.request_id)
        .bind(&request.owner_id)
        .bind(&request.resource_id)
        .bind(fingerprint.to_vec())
        .bind(request_json)
        .bind(database_now_micros)
        .execute(&mut *transaction)
        .await
        .map_err(map_sql)?;
        self.store_idempotent_result(
            &mut transaction,
            &request.owner_id,
            &request.resource_id,
            "submit_intent",
            idempotency_key,
            &fingerprint,
            &receipt,
            database_now_micros,
        )
        .await?;
        self.enforce_write_lease(
            &mut transaction,
            &lease,
            &request.owner_id,
            &request.resource_id,
            BookingWriteScope::SubmitIntent,
        )
        .await?;
        transaction.commit().await.map_err(map_commit)?;
        Ok(receipt)
    }

    pub async fn place_hold(
        &self,
        owner_id: &str,
        resource_id: &str,
        intent_id: &str,
        idempotency_key: &str,
        expected_schedule_revision: u64,
        expires_at_micros: i64,
    ) -> Result<HoldReceipt, DurableBookingError> {
        validate_idempotency_key(idempotency_key)?;
        let fingerprint = digest_json(&json!({
            "intent_id": intent_id,
            "expires_at_micros": expires_at_micros
        }))?;
        let resource_key = resource_lock_key(owner_id, resource_id);
        let mut last_retry_error = String::new();

        for attempt in 0..self.config.max_serialization_retries {
            match self
                .place_hold_once(
                    owner_id,
                    resource_id,
                    intent_id,
                    idempotency_key,
                    fingerprint,
                    expected_schedule_revision,
                    expires_at_micros,
                    &resource_key,
                )
                .await
            {
                Ok(receipt) => return Ok(receipt),
                Err(DurableBookingError::RetryableTransaction(message)) => {
                    last_retry_error = message;
                    retry_pause(attempt).await;
                }
                Err(error) => return Err(error),
            }
        }
        Err(DurableBookingError::SerializationExhausted(last_retry_error))
    }

    #[allow(clippy::too_many_arguments)]
    async fn place_hold_once(
        &self,
        owner_id: &str,
        resource_id: &str,
        intent_id: &str,
        idempotency_key: &str,
        fingerprint: [u8; 32],
        expected_schedule_revision: u64,
        expires_at_micros: i64,
        resource_key: &str,
    ) -> Result<HoldReceipt, DurableBookingError> {
        let mut transaction = self.begin_serializable().await?;
        lock_resource(&mut transaction, resource_key).await?;
        if let Some(value) = self
            .load_idempotent_result::<HoldReceipt>(
                &mut transaction,
                owner_id,
                resource_id,
                "place_hold",
                idempotency_key,
                &fingerprint,
            )
            .await?
        {
            transaction.commit().await.map_err(map_commit)?;
            return Ok(value);
        }

        let lease = self.acquire_lease(
            owner_id,
            resource_id,
            BookingWriteScope::PlaceHold,
        )?;
        let database_now_micros = self
            .enforce_write_lease(
                &mut transaction,
                &lease,
                owner_id,
                resource_id,
                BookingWriteScope::PlaceHold,
            )
            .await?;
        if expires_at_micros <= database_now_micros {
            return Err(DurableBookingError::InvalidRequest(
                "hold expiry must be later than database time",
            ));
        }

        let resource = self.load_resource(&mut transaction, owner_id, resource_id).await?;
        check_revision(resource.schedule_revision, expected_schedule_revision)?;
        let intent_row = sqlx::query(
            r#"
            SELECT request_json, request_digest, status
            FROM resource_booking_intents
            WHERE request_id = $1 AND owner_id = $2 AND resource_id = $3
            FOR UPDATE
            "#,
        )
        .bind(intent_id)
        .bind(owner_id)
        .bind(resource_id)
        .fetch_optional(&mut *transaction)
        .await
        .map_err(map_sql)?
        .ok_or_else(|| DurableBookingError::UnknownIntent(intent_id.to_owned()))?;
        let intent_status: String = intent_row.try_get("status").map_err(map_sql)?;
        if intent_status != "pending" {
            return Err(DurableBookingError::IntentNotPending(intent_id.to_owned()));
        }
        let request_value: Value = intent_row.try_get("request_json").map_err(map_sql)?;
        let request: IntentRequest = serde_json::from_value(request_value)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        let stored_request_digest: Vec<u8> =
            intent_row.try_get("request_digest").map_err(map_sql)?;
        let computed_request_digest = digest_json(&request)?;
        if stored_request_digest.as_slice() != computed_request_digest.as_slice() {
            return Err(DurableBookingError::InvalidRequest(
                "stored intent request digest mismatch",
            ));
        }
        if request.owner_id != owner_id || request.resource_id != resource_id {
            return Err(DurableBookingError::InvalidRequest(
                "intent owner/resource identity does not match booking authority",
            ));
        }
        validate_request_against_resource(&request, &resource)?;
        if request.start_micros < database_now_micros {
            return Err(DurableBookingError::InvalidRequest(
                "a new hold cannot begin in the past",
            ));
        }

        let mut reservations = self
            .load_active_reservations(
                &mut transaction,
                owner_id,
                resource_id,
                database_now_micros,
            )
            .await?;
        let hold_id = format!("hold:{}", request.request_id);
        reservations.push(CapacityReservation {
            reservation_id: hold_id.clone(),
            resource_id: request.resource_id.clone(),
            unit: request.unit.clone(),
            start_micros: request.start_micros,
            end_micros: request.end_micros,
            units: request.units,
        });
        let assessment = assess_capacity(&resource.capacity, &reservations)
            .map_err(|error| DurableBookingError::InvalidCapacity(format!("{error:?}")))?;
        if !assessment.feasible {
            return Err(DurableBookingError::CapacityConflict(assessment.conflicts));
        }

        let before = resource.schedule_revision;
        let after = next_revision(before)?;
        sqlx::query(
            r#"
            INSERT INTO resource_booking_holds (
                hold_id, request_id, owner_id, resource_id, start_micros, end_micros,
                units, unit, issued_at_micros, expires_at_micros, status
            ) VALUES ($1, $2, $3, $4, $5, $6, $7, $8, $9, $10, 'active')
            "#,
        )
        .bind(&hold_id)
        .bind(&request.request_id)
        .bind(owner_id)
        .bind(resource_id)
        .bind(request.start_micros)
        .bind(request.end_micros)
        .bind(i64::try_from(request.units).map_err(|_| DurableBookingError::InvalidRequest("units exceed PostgreSQL BIGINT"))?)
        .bind(&request.unit)
        .bind(database_now_micros)
        .bind(expires_at_micros)
        .execute(&mut *transaction)
        .await
        .map_err(map_sql)?;

        sqlx::query(
            "UPDATE resource_booking_intents SET status = 'held' WHERE request_id = $1",
        )
        .bind(intent_id)
        .execute(&mut *transaction)
        .await
        .map_err(map_sql)?;
        self.advance_revision(
            &mut transaction,
            owner_id,
            resource_id,
            before,
            after,
        )
        .await?;
        let receipt = HoldReceipt {
            hold_id: hold_id.clone(),
            request_id: request.request_id,
            owner_id: owner_id.to_owned(),
            resource_id: resource_id.to_owned(),
            expires_at_micros,
            issued_at_micros: database_now_micros,
            schedule_revision_before: before,
            schedule_revision_after: after,
        };
        self.append_event_and_outbox(
            &mut transaction,
            owner_id,
            resource_id,
            before,
            after,
            "hold_placed",
            &hold_id,
            database_now_micros,
            None,
            json!({"receipt": receipt}),
        )
        .await?;
        self.store_idempotent_result(
            &mut transaction,
            owner_id,
            resource_id,
            "place_hold",
            idempotency_key,
            &fingerprint,
            &receipt,
            database_now_micros,
        )
        .await?;
        self.enforce_write_lease(
            &mut transaction,
            &lease,
            owner_id,
            resource_id,
            BookingWriteScope::PlaceHold,
        )
        .await?;
        transaction.commit().await.map_err(map_commit)?;
        Ok(receipt)
    }

    pub async fn accept_hold(
        &self,
        owner_id: &str,
        resource_id: &str,
        hold_id: &str,
        idempotency_key: &str,
        expected_schedule_revision: u64,
    ) -> Result<SignedBookingReceiptV1, DurableBookingError> {
        validate_idempotency_key(idempotency_key)?;
        let fingerprint = digest_json(&json!({"hold_id": hold_id}))?;
        let resource_key = resource_lock_key(owner_id, resource_id);
        let mut last_retry_error = String::new();

        for attempt in 0..self.config.max_serialization_retries {
            match self
                .accept_hold_once(
                    owner_id,
                    resource_id,
                    hold_id,
                    idempotency_key,
                    fingerprint,
                    expected_schedule_revision,
                    &resource_key,
                )
                .await
            {
                Ok(receipt) => return Ok(receipt),
                Err(DurableBookingError::RetryableTransaction(message)) => {
                    last_retry_error = message;
                    retry_pause(attempt).await;
                }
                Err(error) => return Err(error),
            }
        }
        Err(DurableBookingError::SerializationExhausted(last_retry_error))
    }

    #[allow(clippy::too_many_arguments)]
    async fn accept_hold_once(
        &self,
        owner_id: &str,
        resource_id: &str,
        hold_id: &str,
        idempotency_key: &str,
        fingerprint: [u8; 32],
        expected_schedule_revision: u64,
        resource_key: &str,
    ) -> Result<SignedBookingReceiptV1, DurableBookingError> {
        let mut transaction = self.begin_serializable().await?;
        lock_resource(&mut transaction, resource_key).await?;
        if let Some(value) = self
            .load_idempotent_result::<SignedBookingReceiptV1>(
                &mut transaction,
                owner_id,
                resource_id,
                "accept_hold",
                idempotency_key,
                &fingerprint,
            )
            .await?
        {
            value.verify(&self.trusted_receipt_keys)?;
            transaction.commit().await.map_err(map_commit)?;
            return Ok(value);
        }

        let lease = self.acquire_lease(
            owner_id,
            resource_id,
            BookingWriteScope::AcceptHold,
        )?;
        let database_now_micros = self
            .enforce_write_lease(
                &mut transaction,
                &lease,
                owner_id,
                resource_id,
                BookingWriteScope::AcceptHold,
            )
            .await?;

        let resource = self.load_resource(&mut transaction, owner_id, resource_id).await?;
        check_revision(resource.schedule_revision, expected_schedule_revision)?;
        let hold_row = sqlx::query(
            r#"
            SELECT request_id, start_micros, end_micros, units, unit,
                   expires_at_micros, status
            FROM resource_booking_holds
            WHERE hold_id = $1 AND owner_id = $2 AND resource_id = $3
            FOR UPDATE
            "#,
        )
        .bind(hold_id)
        .bind(owner_id)
        .bind(resource_id)
        .fetch_optional(&mut *transaction)
        .await
        .map_err(map_sql)?
        .ok_or_else(|| DurableBookingError::UnknownHold(hold_id.to_owned()))?;
        let status: String = hold_row.try_get("status").map_err(map_sql)?;
        if status != "active" {
            return Err(DurableBookingError::HoldNotActive(hold_id.to_owned()));
        }
        let expires_at_micros: i64 = hold_row.try_get("expires_at_micros").map_err(map_sql)?;
        if database_now_micros >= expires_at_micros {
            return Err(DurableBookingError::HoldExpired(hold_id.to_owned()));
        }
        let request_id: String = hold_row.try_get("request_id").map_err(map_sql)?;
        let request_row = sqlx::query(
            "SELECT request_json, request_digest, status FROM resource_booking_intents WHERE request_id = $1 AND owner_id = $2 AND resource_id = $3 FOR UPDATE",
        )
        .bind(&request_id)
        .bind(owner_id)
        .bind(resource_id)
        .fetch_one(&mut *transaction)
        .await
        .map_err(map_sql)?;
        let intent_status: String = request_row.try_get("status").map_err(map_sql)?;
        if intent_status != "held" {
            return Err(DurableBookingError::IntentNotPending(request_id));
        }
        let request_json: Value = request_row.try_get("request_json").map_err(map_sql)?;
        let request: IntentRequest = serde_json::from_value(request_json)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        let stored_request_digest: Vec<u8> =
            request_row.try_get("request_digest").map_err(map_sql)?;
        let computed_request_digest = digest_json(&request)?;
        if stored_request_digest.as_slice() != computed_request_digest.as_slice() {
            return Err(DurableBookingError::InvalidRequest(
                "stored intent request digest mismatch",
            ));
        }
        if request.owner_id != owner_id || request.resource_id != resource_id {
            return Err(DurableBookingError::InvalidRequest(
                "intent owner/resource identity does not match booking authority",
            ));
        }
        let hold_start: i64 = hold_row.try_get("start_micros").map_err(map_sql)?;
        let hold_end: i64 = hold_row.try_get("end_micros").map_err(map_sql)?;
        let hold_units: i64 = hold_row.try_get("units").map_err(map_sql)?;
        let hold_unit: String = hold_row.try_get("unit").map_err(map_sql)?;
        if hold_start != request.start_micros
            || hold_end != request.end_micros
            || u64::try_from(hold_units).ok() != Some(request.units)
            || hold_unit != request.unit
        {
            return Err(DurableBookingError::InvalidRequest(
                "active hold payload differs from immutable intent",
            ));
        }
        if database_now_micros > request.start_micros {
            return Err(DurableBookingError::BookingAlreadyStarted(hold_id.to_owned()));
        }
        let before = resource.schedule_revision;
        let after = next_revision(before)?;
        let booking_id = format!("booking:{}", request.request_id);
        let receipt = BookingReceipt {
            booking_id: booking_id.clone(),
            hold_id: hold_id.to_owned(),
            request_id: request.request_id,
            owner_id: owner_id.to_owned(),
            resource_id: resource_id.to_owned(),
            site_id: resource.site_id,
            authority_reference: resource.authority_reference,
            work_package_reference: request.work_package_reference,
            process_reference: request.process_reference,
            capability_reference: request.capability_reference,
            terms_reference: request.terms_reference,
            start_micros: request.start_micros,
            end_micros: request.end_micros,
            units: request.units,
            unit: request.unit,
            accepted_at_micros: database_now_micros,
            schedule_revision_before: before,
            schedule_revision_after: after,
        };
        let signed_receipt = self.sign_booking_receipt(receipt.clone())?;
        let signed_json = serde_json::to_value(&signed_receipt)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        let receipt_json = serde_json::to_value(&receipt)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;

        sqlx::query("UPDATE resource_booking_holds SET status = 'accepted' WHERE hold_id = $1")
            .bind(hold_id)
            .execute(&mut *transaction)
            .await
            .map_err(map_sql)?;
        sqlx::query("UPDATE resource_booking_intents SET status = 'booked' WHERE request_id = $1")
            .bind(&receipt.request_id)
            .execute(&mut *transaction)
            .await
            .map_err(map_sql)?;
        sqlx::query(
            r#"
            INSERT INTO resource_booking_bookings (
                booking_id, hold_id, request_id, owner_id, resource_id,
                start_micros, end_micros, units, unit, status,
                receipt_json, signed_receipt_json, accepted_at_micros
            ) VALUES ($1, $2, $3, $4, $5, $6, $7, $8, $9, 'accepted', $10, $11, $12)
            "#,
        )
        .bind(&booking_id)
        .bind(hold_id)
        .bind(&receipt.request_id)
        .bind(owner_id)
        .bind(resource_id)
        .bind(receipt.start_micros)
        .bind(receipt.end_micros)
        .bind(i64::try_from(receipt.units).map_err(|_| DurableBookingError::InvalidRequest("units exceed PostgreSQL BIGINT"))?)
        .bind(&receipt.unit)
        .bind(receipt_json)
        .bind(signed_json)
        .bind(database_now_micros)
        .execute(&mut *transaction)
        .await
        .map_err(map_sql)?;
        self.advance_revision(
            &mut transaction,
            owner_id,
            resource_id,
            before,
            after,
        )
        .await?;
        self.append_event_and_outbox(
            &mut transaction,
            owner_id,
            resource_id,
            before,
            after,
            "hold_accepted",
            &booking_id,
            database_now_micros,
            None,
            json!({"signed_booking_receipt": signed_receipt}),
        )
        .await?;
        self.store_idempotent_result(
            &mut transaction,
            owner_id,
            resource_id,
            "accept_hold",
            idempotency_key,
            &fingerprint,
            &signed_receipt,
            database_now_micros,
        )
        .await?;
        self.enforce_write_lease(
            &mut transaction,
            &lease,
            owner_id,
            resource_id,
            BookingWriteScope::AcceptHold,
        )
        .await?;
        transaction.commit().await.map_err(map_commit)?;
        Ok(signed_receipt)
    }

    pub async fn lookup_booking_by_request(
        &self,
        owner_id: &str,
        resource_id: &str,
        request_id: &str,
    ) -> Result<Option<SignedBookingReceiptV1>, DurableBookingError> {
        let row = sqlx::query(
            r#"
            SELECT signed_receipt_json
            FROM resource_booking_bookings
            WHERE owner_id = $1 AND resource_id = $2 AND request_id = $3
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(request_id)
        .fetch_optional(&self.pool)
        .await
        .map_err(map_sql)?;
        row.map(|row| {
            let value: Value = row.try_get("signed_receipt_json").map_err(map_sql)?;
            let signed: SignedBookingReceiptV1 = serde_json::from_value(value)
                .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
            signed.verify(&self.trusted_receipt_keys)?;
            Ok(signed)
        })
        .transpose()
    }

    /// Returns a count-only snapshot using one repeatable-read database-clock view.
    /// The caller cannot choose the observation time or request a detailed calendar.
    pub async fn snapshot(
        &self,
        owner_id: &str,
        resource_id: &str,
    ) -> Result<DurableResourceSnapshot, DurableBookingError> {
        let mut transaction = self.pool.begin().await.map_err(map_sql)?;
        sqlx::query("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
            .execute(&mut *transaction)
            .await
            .map_err(map_sql)?;
        let database_now_micros: i64 = sqlx::query_scalar(
            "(EXTRACT(EPOCH FROM clock_timestamp()) * 1000000)::bigint"
        )
        .fetch_one(&mut *transaction)
        .await
        .map_err(map_sql)?;

        let row = sqlx::query(
            r#"
            SELECT site_id, schedule_revision, active_capacity_version
            FROM resource_booking_resources
            WHERE owner_id = $1 AND resource_id = $2
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .fetch_optional(&mut *transaction)
        .await
        .map_err(map_sql)?
        .ok_or_else(|| DurableBookingError::UnknownResource(resource_id.to_owned()))?;
        let site_id: String = row.try_get("site_id").map_err(map_sql)?;
        let revision: i64 = row.try_get("schedule_revision").map_err(map_sql)?;
        let version: i64 = row.try_get("active_capacity_version").map_err(map_sql)?;
        let hold_count: i64 = sqlx::query_scalar(
            r#"
            SELECT COUNT(*) FROM resource_booking_holds
            WHERE owner_id = $1 AND resource_id = $2
              AND status = 'active' AND expires_at_micros > $3
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(database_now_micros)
        .fetch_one(&mut *transaction)
        .await
        .map_err(map_sql)?;
        let booking_count: i64 = sqlx::query_scalar(
            r#"
            SELECT COUNT(*) FROM resource_booking_bookings
            WHERE owner_id = $1 AND resource_id = $2
              AND status IN ('accepted', 'executed') AND end_micros > $3
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(database_now_micros)
        .fetch_one(&mut *transaction)
        .await
        .map_err(map_sql)?;
        let digest: Vec<u8> = sqlx::query_scalar(
            r#"
            SELECT capacity_digest FROM resource_booking_capacity_versions
            WHERE owner_id = $1 AND resource_id = $2 AND version = $3
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(version)
        .fetch_one(&mut *transaction)
        .await
        .map_err(map_sql)?;
        transaction.commit().await.map_err(map_commit)?;

        Ok(DurableResourceSnapshot {
            owner_id: owner_id.to_owned(),
            resource_id: resource_id.to_owned(),
            site_id,
            schedule_revision: to_u64(revision)?,
            active_hold_count: usize::try_from(hold_count)
                .map_err(|_| DurableBookingError::Sql("negative hold count".into()))?,
            accepted_booking_count: usize::try_from(booking_count)
                .map_err(|_| DurableBookingError::Sql("negative booking count".into()))?,
            capacity_digest: digest.try_into().map_err(|_| {
                DurableBookingError::Sql("capacity digest must be 32 bytes".into())
            })?,
        })
    }

    pub async fn verify_schedule_history(
        &self,
        owner_id: &str,
        resource_id: &str,
    ) -> Result<ScheduleHistoryReceipt, DurableBookingError> {
        let revision: i64 = sqlx::query_scalar(
            "SELECT schedule_revision FROM resource_booking_resources WHERE owner_id = $1 AND resource_id = $2",
        )
        .bind(owner_id)
        .bind(resource_id)
        .fetch_optional(&self.pool)
        .await
        .map_err(map_sql)?
        .ok_or_else(|| DurableBookingError::UnknownResource(resource_id.to_owned()))?;
        let rows = sqlx::query(
            r#"
            SELECT event_index, revision_before, revision_after
            FROM resource_booking_events
            WHERE owner_id = $1 AND resource_id = $2
            ORDER BY event_index
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .fetch_all(&self.pool)
        .await
        .map_err(map_sql)?;
        let mut expected_revision = 0_u64;
        let mut valid = true;
        for (index, row) in rows.iter().enumerate() {
            let event_index: i64 = row.try_get("event_index").map_err(map_sql)?;
            let before: i64 = row.try_get("revision_before").map_err(map_sql)?;
            let after: i64 = row.try_get("revision_after").map_err(map_sql)?;
            let expected_index = i64::try_from(index + 1)
                .map_err(|_| DurableBookingError::RevisionOverflow)?;
            if event_index != expected_index
                || to_u64(before)? != expected_revision
                || before.checked_add(1) != Some(after)
            {
                valid = false;
                break;
            }
            expected_revision = to_u64(after)?;
        }
        if expected_revision != to_u64(revision)? {
            valid = false;
        }
        Ok(ScheduleHistoryReceipt {
            valid,
            event_count: rows.len(),
            reconstructed_revision: expected_revision,
        })
    }

    pub async fn outbox_pending_count(
        &self,
        owner_id: &str,
        resource_id: &str,
    ) -> Result<u64, DurableBookingError> {
        let count: i64 = sqlx::query_scalar(
            "SELECT COUNT(*) FROM resource_booking_outbox WHERE owner_id = $1 AND resource_id = $2 AND published_at_micros IS NULL",
        )
        .bind(owner_id)
        .bind(resource_id)
        .fetch_one(&self.pool)
        .await
        .map_err(map_sql)?;
        to_u64(count)
    }

    async fn begin_serializable(
        &self,
    ) -> Result<Transaction<'_, Postgres>, DurableBookingError> {
        let mut transaction = self.pool.begin().await.map_err(map_sql)?;
        sqlx::query("SET TRANSACTION ISOLATION LEVEL SERIALIZABLE")
            .execute(&mut *transaction)
            .await
            .map_err(map_sql)?;
        Ok(transaction)
    }

    fn acquire_lease(
        &self,
        owner_id: &str,
        resource_id: &str,
        scope: BookingWriteScope,
    ) -> Result<SignedBookingWriteLeaseV1, DurableBookingError> {
        let lease = self
            .lease_provider
            .current_lease(owner_id, resource_id, scope)?;
        self.verify_lease(&lease, owner_id, resource_id, scope)?;
        Ok(lease)
    }

    fn verify_lease(
        &self,
        lease: &SignedBookingWriteLeaseV1,
        owner_id: &str,
        resource_id: &str,
        scope: BookingWriteScope,
    ) -> Result<(), DurableBookingError> {
        let trusted = self
            .trusted_lease_keys
            .get(&lease.issuer_key_id)
            .ok_or(DurableBookingError::LeaseIssuerRejected)?;
        if trusted != &lease.issuer_public_key {
            return Err(DurableBookingError::LeaseIssuerRejected);
        }
        let key = VerifyingKey::from_bytes(trusted)
            .map_err(|_| DurableBookingError::LeaseIssuerRejected)?;
        let signature = Signature::from_slice(&lease.signature)
            .map_err(|_| DurableBookingError::LeaseIssuerRejected)?;
        key.verify(
            &lease_signing_bytes(
                &lease.claims,
                &lease.issuer_key_id,
                &lease.issuer_public_key,
            )?,
            &signature,
        )
        .map_err(|_| DurableBookingError::LeaseIssuerRejected)?;
        if lease.claims.deployment_id != self.config.deployment_id
            || lease.claims.primary_id != self.config.primary_id
            || lease.claims.owner_id != owner_id
            || lease.claims.resource_id != resource_id
            || lease.claims.generation == 0
            || !lease.claims.scopes.contains(&scope)
        {
            return Err(DurableBookingError::WriteLeaseRejected);
        }
        Ok(())
    }

    async fn enforce_write_lease(
        &self,
        transaction: &mut Transaction<'_, Postgres>,
        lease: &SignedBookingWriteLeaseV1,
        owner_id: &str,
        resource_id: &str,
        scope: BookingWriteScope,
    ) -> Result<i64, DurableBookingError> {
        self.verify_lease(lease, owner_id, resource_id, scope)?;
        let identity = sqlx::query(
            r#"
            SELECT
                (SELECT system_identifier::text FROM pg_control_system()) AS system_identifier,
                (SELECT timeline_id::integer FROM pg_control_checkpoint()) AS timeline_id,
                pg_is_in_recovery() AS is_in_recovery,
                (EXTRACT(EPOCH FROM clock_timestamp()) * 1000000)::bigint AS database_now_micros
            "#,
        )
        .fetch_one(&mut **transaction)
        .await
        .map_err(map_sql)?;
        let system_identifier: String = identity.try_get("system_identifier").map_err(map_sql)?;
        let timeline_id: i32 = identity.try_get("timeline_id").map_err(map_sql)?;
        let is_in_recovery: bool = identity.try_get("is_in_recovery").map_err(map_sql)?;
        let database_now_micros: i64 = identity.try_get("database_now_micros").map_err(map_sql)?;
        if is_in_recovery
            || system_identifier != lease.claims.database_system_identifier
            || u32::try_from(timeline_id).ok() != Some(lease.claims.timeline_id)
        {
            return Err(DurableBookingError::DatabaseIdentityMismatch);
        }
        if lease.claims.valid_from_micros > database_now_micros
            || lease.claims.expires_at_micros <= database_now_micros
        {
            return Err(DurableBookingError::WriteLeaseRejected);
        }
        let lease_hash = lease.digest()?;
        let existing = sqlx::query(
            r#"
            SELECT generation, lease_hash
            FROM resource_booking_write_fences
            WHERE deployment_id = $1 AND owner_id = $2 AND resource_id = $3
            FOR UPDATE
            "#,
        )
        .bind(&self.config.deployment_id)
        .bind(owner_id)
        .bind(resource_id)
        .fetch_optional(&mut **transaction)
        .await
        .map_err(map_sql)?;
        match existing {
            None => {
                sqlx::query(
                    r#"
                    INSERT INTO resource_booking_write_fences (
                        deployment_id, owner_id, resource_id, generation, lease_hash,
                        primary_id, database_system_identifier, timeline_id, expires_at_micros
                    ) VALUES ($1, $2, $3, $4, $5, $6, $7, $8, $9)
                    "#,
                )
                .bind(&self.config.deployment_id)
                .bind(owner_id)
                .bind(resource_id)
                .bind(i64::try_from(lease.claims.generation).map_err(|_| DurableBookingError::InvalidRequest("lease generation exceeds PostgreSQL BIGINT"))?)
                .bind(lease_hash.to_vec())
                .bind(&lease.claims.primary_id)
                .bind(&lease.claims.database_system_identifier)
                .bind(i32::try_from(lease.claims.timeline_id).map_err(|_| DurableBookingError::InvalidRequest("timeline id exceeds PostgreSQL INTEGER"))?)
                .bind(lease.claims.expires_at_micros)
                .execute(&mut **transaction)
                .await
                .map_err(map_sql)?;
            }
            Some(row) => {
                let generation: i64 = row.try_get("generation").map_err(map_sql)?;
                let stored_hash: Vec<u8> = row.try_get("lease_hash").map_err(map_sql)?;
                let incoming = i64::try_from(lease.claims.generation)
                    .map_err(|_| DurableBookingError::InvalidRequest("lease generation exceeds PostgreSQL BIGINT"))?;
                if incoming < generation
                    || (incoming == generation && stored_hash.as_slice() != lease_hash)
                {
                    return Err(DurableBookingError::WriteFenceRejected);
                }
                if incoming > generation {
                    sqlx::query(
                        r#"
                        UPDATE resource_booking_write_fences
                        SET generation = $4, lease_hash = $5, primary_id = $6,
                            database_system_identifier = $7, timeline_id = $8,
                            expires_at_micros = $9
                        WHERE deployment_id = $1 AND owner_id = $2 AND resource_id = $3
                        "#,
                    )
                    .bind(&self.config.deployment_id)
                    .bind(owner_id)
                    .bind(resource_id)
                    .bind(incoming)
                    .bind(lease_hash.to_vec())
                    .bind(&lease.claims.primary_id)
                    .bind(&lease.claims.database_system_identifier)
                    .bind(i32::try_from(lease.claims.timeline_id).map_err(|_| DurableBookingError::InvalidRequest("timeline id exceeds PostgreSQL INTEGER"))?)
                    .bind(lease.claims.expires_at_micros)
                    .execute(&mut **transaction)
                    .await
                    .map_err(map_sql)?;
                }
            }
        }
        Ok(database_now_micros)
    }

    pub async fn database_now_micros(&self) -> Result<i64, DurableBookingError> {
        sqlx::query_scalar(
            "(EXTRACT(EPOCH FROM clock_timestamp()) * 1000000)::bigint"
        )
        .fetch_one(&self.pool)
        .await
        .map_err(map_sql)
    }

    async fn load_resource(
        &self,
        transaction: &mut Transaction<'_, Postgres>,
        owner_id: &str,
        resource_id: &str,
    ) -> Result<ResourceRow, DurableBookingError> {
        let row = sqlx::query(
            r#"
            SELECT site_id, authority_reference, schedule_revision, active_capacity_version
            FROM resource_booking_resources
            WHERE owner_id = $1 AND resource_id = $2
            FOR UPDATE
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .fetch_optional(&mut **transaction)
        .await
        .map_err(map_sql)?
        .ok_or_else(|| DurableBookingError::UnknownResource(resource_id.to_owned()))?;
        let site_id: String = row.try_get("site_id").map_err(map_sql)?;
        let authority_reference: String =
            row.try_get("authority_reference").map_err(map_sql)?;
        let schedule_revision: i64 = row.try_get("schedule_revision").map_err(map_sql)?;
        let capacity_version: i64 = row.try_get("active_capacity_version").map_err(map_sql)?;
        let capacity_row = sqlx::query(
            r#"
            SELECT capacity_json, capacity_digest
            FROM resource_booking_capacity_versions
            WHERE owner_id = $1 AND resource_id = $2 AND version = $3
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(capacity_version)
        .fetch_one(&mut **transaction)
        .await
        .map_err(map_sql)?;
        let capacity_json: Value = capacity_row.try_get("capacity_json").map_err(map_sql)?;
        let capacity: CapacityPool = serde_json::from_value(capacity_json)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        let stored_capacity_digest: Vec<u8> =
            capacity_row.try_get("capacity_digest").map_err(map_sql)?;
        let computed_capacity_digest = digest_json(&capacity)?;
        if stored_capacity_digest.as_slice() != computed_capacity_digest.as_slice() {
            return Err(DurableBookingError::InvalidCapacity(
                "versioned capacity snapshot digest mismatch".into(),
            ));
        }
        Ok(ResourceRow {
            site_id,
            authority_reference,
            schedule_revision: to_u64(schedule_revision)?,
            capacity,
        })
    }

    async fn load_active_reservations(
        &self,
        transaction: &mut Transaction<'_, Postgres>,
        owner_id: &str,
        resource_id: &str,
        now_micros: i64,
    ) -> Result<Vec<CapacityReservation>, DurableBookingError> {
        let mut reservations = Vec::new();
        let hold_rows = sqlx::query(
            r#"
            SELECT hold_id, start_micros, end_micros, units, unit
            FROM resource_booking_holds
            WHERE owner_id = $1 AND resource_id = $2
              AND status = 'active' AND expires_at_micros > $3
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(now_micros)
        .fetch_all(&mut **transaction)
        .await
        .map_err(map_sql)?;
        for row in hold_rows {
            reservations.push(read_reservation(row, resource_id)?);
        }
        let booking_rows = sqlx::query(
            r#"
            SELECT booking_id AS hold_id, start_micros, end_micros, units, unit
            FROM resource_booking_bookings
            WHERE owner_id = $1 AND resource_id = $2
              AND status IN ('accepted', 'executed') AND end_micros > $3
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(now_micros)
        .fetch_all(&mut **transaction)
        .await
        .map_err(map_sql)?;
        for row in booking_rows {
            reservations.push(read_reservation(row, resource_id)?);
        }
        Ok(reservations)
    }

    async fn advance_revision(
        &self,
        transaction: &mut Transaction<'_, Postgres>,
        owner_id: &str,
        resource_id: &str,
        before: u64,
        after: u64,
    ) -> Result<(), DurableBookingError> {
        let result = sqlx::query(
            r#"
            UPDATE resource_booking_resources
            SET schedule_revision = $4
            WHERE owner_id = $1 AND resource_id = $2 AND schedule_revision = $3
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(i64::try_from(before).map_err(|_| DurableBookingError::RevisionOverflow)?)
        .bind(i64::try_from(after).map_err(|_| DurableBookingError::RevisionOverflow)?)
        .execute(&mut **transaction)
        .await
        .map_err(map_sql)?;
        if result.rows_affected() != 1 {
            let actual: i64 = sqlx::query_scalar(
                "SELECT schedule_revision FROM resource_booking_resources WHERE owner_id = $1 AND resource_id = $2",
            )
            .bind(owner_id)
            .bind(resource_id)
            .fetch_one(&mut **transaction)
            .await
            .map_err(map_sql)?;
            return Err(DurableBookingError::StaleScheduleRevision {
                expected: before,
                actual: to_u64(actual)?,
            });
        }
        Ok(())
    }

    async fn append_event_and_outbox(
        &self,
        transaction: &mut Transaction<'_, Postgres>,
        owner_id: &str,
        resource_id: &str,
        before: u64,
        after: u64,
        event_kind: &str,
        entity_id: &str,
        occurred_at_micros: i64,
        reason: Option<&str>,
        payload: Value,
    ) -> Result<(), DurableBookingError> {
        let event_index = after;
        let event = json!({
            "event_index": event_index,
            "revision_before": before,
            "revision_after": after,
            "event_kind": event_kind,
            "entity_id": entity_id,
            "occurred_at_micros": occurred_at_micros,
            "reason": reason
        });
        sqlx::query(
            r#"
            INSERT INTO resource_booking_events (
                owner_id, resource_id, event_index, revision_before,
                revision_after, event_kind, entity_id, occurred_at_micros,
                reason, event_json
            ) VALUES ($1, $2, $3, $4, $5, $6, $7, $8, $9, $10)
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(i64::try_from(event_index).map_err(|_| DurableBookingError::RevisionOverflow)?)
        .bind(i64::try_from(before).map_err(|_| DurableBookingError::RevisionOverflow)?)
        .bind(i64::try_from(after).map_err(|_| DurableBookingError::RevisionOverflow)?)
        .bind(event_kind)
        .bind(entity_id)
        .bind(occurred_at_micros)
        .bind(reason)
        .bind(event.clone())
        .execute(&mut **transaction)
        .await
        .map_err(map_sql)?;
        let outbox_id = format!(
            "{}:{owner_id}:{}:{resource_id}:{after}",
            owner_id.len(),
            resource_id.len()
        );
        let outbox_payload = json!({
            "schema": "mycelix-resource-booking-event.v1",
            "owner_id": owner_id,
            "resource_id": resource_id,
            "event": event,
            "payload": payload
        });
        let payload_bytes = serde_json::to_vec(&outbox_payload)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        let payload_hash: [u8; 32] = Sha256::digest(payload_bytes).into();
        sqlx::query(
            r#"
            INSERT INTO resource_booking_outbox (
                event_id, owner_id, resource_id, revision, topic,
                payload, payload_hash, created_at_micros
            ) VALUES ($1, $2, $3, $4, $5, $6, $7, $8)
            "#,
        )
        .bind(outbox_id)
        .bind(owner_id)
        .bind(resource_id)
        .bind(i64::try_from(after).map_err(|_| DurableBookingError::RevisionOverflow)?)
        .bind("resource.booking.transition.v1")
        .bind(outbox_payload)
        .bind(payload_hash.to_vec())
        .bind(occurred_at_micros)
        .execute(&mut **transaction)
        .await
        .map_err(map_sql)?;
        Ok(())
    }

    async fn load_idempotent_result<T: DeserializeOwned>(
        &self,
        transaction: &mut Transaction<'_, Postgres>,
        owner_id: &str,
        resource_id: &str,
        operation: &str,
        idempotency_key: &str,
        fingerprint: &[u8; 32],
    ) -> Result<Option<T>, DurableBookingError> {
        let row = sqlx::query(
            r#"
            SELECT request_fingerprint, response_json
            FROM resource_booking_idempotency
            WHERE owner_id = $1 AND resource_id = $2
              AND operation = $3 AND idempotency_key = $4
            FOR UPDATE
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(operation)
        .bind(idempotency_key)
        .fetch_optional(&mut **transaction)
        .await
        .map_err(map_sql)?;
        let Some(row) = row else {
            return Ok(None);
        };
        let stored_fingerprint: Vec<u8> = row.try_get("request_fingerprint").map_err(map_sql)?;
        if stored_fingerprint.as_slice() != fingerprint {
            return Err(DurableBookingError::IdempotencyConflict);
        }
        let response: Value = row.try_get("response_json").map_err(map_sql)?;
        serde_json::from_value(response)
            .map(Some)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))
    }

    async fn store_idempotent_result<T: Serialize>(
        &self,
        transaction: &mut Transaction<'_, Postgres>,
        owner_id: &str,
        resource_id: &str,
        operation: &str,
        idempotency_key: &str,
        fingerprint: &[u8; 32],
        response: &T,
        now_micros: i64,
    ) -> Result<(), DurableBookingError> {
        let response_json = serde_json::to_value(response)
            .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
        sqlx::query(
            r#"
            INSERT INTO resource_booking_idempotency (
                owner_id, resource_id, operation, idempotency_key,
                request_fingerprint, response_json, created_at_micros
            ) VALUES ($1, $2, $3, $4, $5, $6, $7)
            "#,
        )
        .bind(owner_id)
        .bind(resource_id)
        .bind(operation)
        .bind(idempotency_key)
        .bind(fingerprint.to_vec())
        .bind(response_json)
        .bind(now_micros)
        .execute(&mut **transaction)
        .await
        .map_err(map_sql)?;
        Ok(())
    }

    fn sign_booking_receipt(
        &self,
        receipt: BookingReceipt,
    ) -> Result<SignedBookingReceiptV1, DurableBookingError> {
        let signer_key_id = self.receipt_signer.key_id().to_owned();
        let signer_public_key = self.receipt_signer.verifying_key().to_bytes();
        let message = SignedBookingReceiptV1::signing_bytes(
            &receipt,
            &signer_key_id,
            &signer_public_key,
        )?;
        let signature = self
            .receipt_signer
            .sign_message(&message)
            .map_err(|_| DurableBookingError::ReceiptSignerRejected)?;
        let signature_value = SignedBookingReceiptV1 {
            receipt,
            signer_key_id,
            signer_public_key,
            signature,
        };
        signature_value.verify(&self.trusted_receipt_keys)?;
        Ok(signature_value)
    }
}

fn validate_resource_config(config: &ResourceAuthorityConfig) -> Result<(), DurableBookingError> {
    if config.owner_id.trim().is_empty()
        || config.resource_id.trim().is_empty()
        || config.site_id.trim().is_empty()
        || config.authority_reference.trim().is_empty()
    {
        return Err(DurableBookingError::InvalidRequest(
            "owner, resource, site and authority references are required",
        ));
    }
    config
        .capacity
        .validate()
        .map_err(|error| DurableBookingError::InvalidCapacity(format!("{error:?}")))?;
    if config.capacity.resource_id != config.resource_id {
        return Err(DurableBookingError::InvalidRequest(
            "capacity resource identity must match registered resource",
        ));
    }
    Ok(())
}

fn validate_request_fields(request: &IntentRequest) -> Result<(), DurableBookingError> {
    if request.request_id.trim().is_empty()
        || request.owner_id.trim().is_empty()
        || request.resource_id.trim().is_empty()
        || request.site_id.trim().is_empty()
        || request.work_package_reference.trim().is_empty()
        || request.process_reference.trim().is_empty()
        || request.capability_reference.trim().is_empty()
        || request.terms_reference.trim().is_empty()
        || request.unit.trim().is_empty()
    {
        return Err(DurableBookingError::InvalidRequest(
            "request, owner and terms references must be non-empty",
        ));
    }
    if request.start_micros >= request.end_micros || request.units == 0 {
        return Err(DurableBookingError::InvalidRequest(
            "interval must be non-empty and units must be positive",
        ));
    }
    Ok(())
}

fn validate_request_against_resource(
    request: &IntentRequest,
    resource: &ResourceRow,
) -> Result<(), DurableBookingError> {
    if request.site_id != resource.site_id || request.unit != resource.capacity.unit {
        return Err(DurableBookingError::InvalidRequest(
            "request site and unit must match the registered resource",
        ));
    }
    if request.start_micros < resource.capacity.window_start_micros
        || request.end_micros > resource.capacity.window_end_micros
    {
        return Err(DurableBookingError::InvalidRequest(
            "request interval is outside the capacity window",
        ));
    }
    Ok(())
}

fn validate_idempotency_key(key: &str) -> Result<(), DurableBookingError> {
    if key.trim().is_empty() || key.len() > 256 {
        return Err(DurableBookingError::MissingIdempotencyKey);
    }
    Ok(())
}

fn check_revision(actual: u64, expected: u64) -> Result<(), DurableBookingError> {
    if actual != expected {
        return Err(DurableBookingError::StaleScheduleRevision { expected, actual });
    }
    Ok(())
}

fn next_revision(revision: u64) -> Result<u64, DurableBookingError> {
    revision
        .checked_add(1)
        .ok_or(DurableBookingError::RevisionOverflow)
}

fn resource_lock_key(owner_id: &str, resource_id: &str) -> String {
    format!("{}:{owner_id}:{}:{resource_id}", owner_id.len(), resource_id.len())
}

async fn lock_resource(
    transaction: &mut Transaction<'_, Postgres>,
    resource_key: &str,
) -> Result<(), DurableBookingError> {
    sqlx::query("SELECT pg_advisory_xact_lock(hashtextextended($1, 0))")
        .bind(resource_key)
        .execute(&mut **transaction)
        .await
        .map_err(map_sql)?;
    Ok(())
}

fn digest_json<T: Serialize>(value: &T) -> Result<[u8; 32], DurableBookingError> {
    let encoded = serde_json::to_vec(value)
        .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
    Ok(Sha256::digest(encoded).into())
}

fn lease_signing_bytes(
    claims: &BookingWriteLeaseClaimsV1,
    issuer_key_id: &str,
    issuer_public_key: &[u8; 32],
) -> Result<Vec<u8>, DurableBookingError> {
    let encoded = serde_json::to_vec(&json!({
        "claims": claims,
        "issuer_key_id": issuer_key_id,
        "issuer_public_key": issuer_public_key,
    }))
    .map_err(|error| DurableBookingError::Sql(error.to_string()))?;
    let mut bytes = Vec::with_capacity(WRITE_LEASE_DOMAIN.len() + encoded.len());
    bytes.extend_from_slice(WRITE_LEASE_DOMAIN);
    bytes.extend_from_slice(&encoded);
    Ok(bytes)
}

fn read_reservation(
    row: sqlx::postgres::PgRow,
    resource_id: &str,
) -> Result<CapacityReservation, DurableBookingError> {
    let reservation_id: String = row.try_get("hold_id").map_err(map_sql)?;
    let start_micros: i64 = row.try_get("start_micros").map_err(map_sql)?;
    let end_micros: i64 = row.try_get("end_micros").map_err(map_sql)?;
    let units: i64 = row.try_get("units").map_err(map_sql)?;
    let unit: String = row.try_get("unit").map_err(map_sql)?;
    Ok(CapacityReservation {
        reservation_id,
        resource_id: resource_id.to_owned(),
        unit,
        start_micros,
        end_micros,
        units: u64::try_from(units)
            .map_err(|_| DurableBookingError::Sql("negative reservation units".into()))?,
    })
}

fn to_u64(value: i64) -> Result<u64, DurableBookingError> {
    u64::try_from(value).map_err(|_| DurableBookingError::Sql("negative PostgreSQL integer".into()))
}

fn map_sql(error: sqlx::Error) -> DurableBookingError {
    if let sqlx::Error::Database(database) = &error {
        if matches!(database.code().as_deref(), Some("40001" | "40P01")) {
            return DurableBookingError::RetryableTransaction(database.message().to_owned());
        }
    }
    DurableBookingError::Sql(error.to_string())
}

fn map_commit(error: sqlx::Error) -> DurableBookingError {
    if let sqlx::Error::Database(database) = &error {
        if matches!(database.code().as_deref(), Some("40001" | "40P01")) {
            return DurableBookingError::RetryableTransaction(database.message().to_owned());
        }
    }
    DurableBookingError::IndeterminateCommit(error.to_string())
}

async fn retry_pause(attempt: u32) {
    let millis = 2_u64.saturating_mul(u64::from(attempt + 1)).min(100);
    tokio::time::sleep(std::time::Duration::from_millis(millis)).await;
}

const MIGRATION_SQL: &[&str] = &[
    r#"
    CREATE TABLE IF NOT EXISTS resource_booking_capacity_versions (
        owner_id TEXT NOT NULL,
        resource_id TEXT NOT NULL,
        version BIGINT NOT NULL CHECK (version > 0),
        capacity_digest BYTEA NOT NULL CHECK (octet_length(capacity_digest) = 32),
        capacity_json JSONB NOT NULL,
        created_at_micros BIGINT NOT NULL,
        PRIMARY KEY (owner_id, resource_id, version)
    )
    "#,
    r#"
    CREATE TABLE IF NOT EXISTS resource_booking_resources (
        owner_id TEXT NOT NULL,
        resource_id TEXT NOT NULL,
        site_id TEXT NOT NULL,
        authority_reference TEXT NOT NULL,
        schedule_revision BIGINT NOT NULL DEFAULT 0 CHECK (schedule_revision >= 0),
        active_capacity_version BIGINT NOT NULL CHECK (active_capacity_version > 0),
        created_at_micros BIGINT NOT NULL,
        PRIMARY KEY (owner_id, resource_id),
        FOREIGN KEY (owner_id, resource_id, active_capacity_version)
            REFERENCES resource_booking_capacity_versions(owner_id, resource_id, version)
            DEFERRABLE INITIALLY DEFERRED
    )
    "#,
    r#"
    CREATE TABLE IF NOT EXISTS resource_booking_intents (
        request_id TEXT PRIMARY KEY,
        owner_id TEXT NOT NULL,
        resource_id TEXT NOT NULL,
        request_digest BYTEA NOT NULL CHECK (octet_length(request_digest) = 32),
        request_json JSONB NOT NULL,
        status TEXT NOT NULL CHECK (status IN ('pending', 'held', 'rejected', 'booked', 'expired', 'cancelled')),
        received_at_micros BIGINT NOT NULL,
        FOREIGN KEY (owner_id, resource_id)
            REFERENCES resource_booking_resources(owner_id, resource_id)
    )
    "#,
    r#"
    CREATE TABLE IF NOT EXISTS resource_booking_holds (
        hold_id TEXT PRIMARY KEY,
        request_id TEXT NOT NULL UNIQUE REFERENCES resource_booking_intents(request_id),
        owner_id TEXT NOT NULL,
        resource_id TEXT NOT NULL,
        start_micros BIGINT NOT NULL,
        end_micros BIGINT NOT NULL,
        units BIGINT NOT NULL CHECK (units > 0),
        unit TEXT NOT NULL,
        issued_at_micros BIGINT NOT NULL,
        expires_at_micros BIGINT NOT NULL,
        status TEXT NOT NULL CHECK (status IN ('active', 'accepted', 'expired', 'cancelled')),
        CHECK (start_micros < end_micros),
        CHECK (issued_at_micros < expires_at_micros),
        FOREIGN KEY (owner_id, resource_id)
            REFERENCES resource_booking_resources(owner_id, resource_id)
    )
    "#,
    r#"
    CREATE TABLE IF NOT EXISTS resource_booking_bookings (
        booking_id TEXT PRIMARY KEY,
        hold_id TEXT NOT NULL UNIQUE REFERENCES resource_booking_holds(hold_id),
        request_id TEXT NOT NULL UNIQUE REFERENCES resource_booking_intents(request_id),
        owner_id TEXT NOT NULL,
        resource_id TEXT NOT NULL,
        start_micros BIGINT NOT NULL,
        end_micros BIGINT NOT NULL,
        units BIGINT NOT NULL CHECK (units > 0),
        unit TEXT NOT NULL,
        status TEXT NOT NULL CHECK (status IN ('accepted', 'executed', 'cancelled')),
        receipt_json JSONB NOT NULL,
        signed_receipt_json JSONB NOT NULL,
        accepted_at_micros BIGINT NOT NULL,
        CHECK (start_micros < end_micros),
        FOREIGN KEY (owner_id, resource_id)
            REFERENCES resource_booking_resources(owner_id, resource_id)
    )
    "#,
    r#"
    CREATE TABLE IF NOT EXISTS resource_booking_events (
        owner_id TEXT NOT NULL,
        resource_id TEXT NOT NULL,
        event_index BIGINT NOT NULL CHECK (event_index > 0),
        revision_before BIGINT NOT NULL CHECK (revision_before >= 0),
        revision_after BIGINT NOT NULL CHECK (revision_after = revision_before + 1),
        event_kind TEXT NOT NULL,
        entity_id TEXT NOT NULL,
        occurred_at_micros BIGINT NOT NULL,
        reason TEXT,
        event_json JSONB NOT NULL,
        PRIMARY KEY (owner_id, resource_id, event_index),
        UNIQUE (owner_id, resource_id, revision_after),
        FOREIGN KEY (owner_id, resource_id)
            REFERENCES resource_booking_resources(owner_id, resource_id)
    )
    "#,
    r#"
    CREATE TABLE IF NOT EXISTS resource_booking_idempotency (
        owner_id TEXT NOT NULL,
        resource_id TEXT NOT NULL,
        operation TEXT NOT NULL,
        idempotency_key TEXT NOT NULL,
        request_fingerprint BYTEA NOT NULL CHECK (octet_length(request_fingerprint) = 32),
        response_json JSONB NOT NULL,
        created_at_micros BIGINT NOT NULL,
        PRIMARY KEY (owner_id, resource_id, operation, idempotency_key),
        FOREIGN KEY (owner_id, resource_id)
            REFERENCES resource_booking_resources(owner_id, resource_id)
    )
    "#,
    r#"
    CREATE TABLE IF NOT EXISTS resource_booking_outbox (
        event_id TEXT PRIMARY KEY,
        owner_id TEXT NOT NULL,
        resource_id TEXT NOT NULL,
        revision BIGINT NOT NULL CHECK (revision > 0),
        topic TEXT NOT NULL,
        payload JSONB NOT NULL,
        payload_hash BYTEA NOT NULL CHECK (octet_length(payload_hash) = 32),
        created_at_micros BIGINT NOT NULL,
        published_at_micros BIGINT,
        attempts INTEGER NOT NULL DEFAULT 0 CHECK (attempts >= 0),
        lease_owner TEXT,
        lease_until_micros BIGINT,
        last_error TEXT,
        UNIQUE (owner_id, resource_id, revision),
        FOREIGN KEY (owner_id, resource_id)
            REFERENCES resource_booking_resources(owner_id, resource_id)
    )
    "#,
    r#"
    CREATE INDEX IF NOT EXISTS resource_booking_outbox_pending_idx
    ON resource_booking_outbox (created_at_micros, event_id)
    WHERE published_at_micros IS NULL
    "#,
    r#"
    CREATE TABLE IF NOT EXISTS resource_booking_write_fences (
        deployment_id TEXT NOT NULL,
        owner_id TEXT NOT NULL,
        resource_id TEXT NOT NULL,
        generation BIGINT NOT NULL CHECK (generation > 0),
        lease_hash BYTEA NOT NULL CHECK (octet_length(lease_hash) = 32),
        primary_id TEXT NOT NULL,
        database_system_identifier TEXT NOT NULL,
        timeline_id INTEGER NOT NULL CHECK (timeline_id > 0),
        expires_at_micros BIGINT NOT NULL,
        PRIMARY KEY (deployment_id, owner_id, resource_id)
    )
    "#,
    r#"
    CREATE INDEX IF NOT EXISTS resource_booking_active_holds_idx
    ON resource_booking_holds (owner_id, resource_id, expires_at_micros, start_micros, end_micros)
    WHERE status = 'active'
    "#,
    r#"
    CREATE INDEX IF NOT EXISTS resource_booking_active_bookings_idx
    ON resource_booking_bookings (owner_id, resource_id, end_micros, start_micros)
    WHERE status IN ('accepted', 'executed')
    "#,
    r#"
    CREATE OR REPLACE FUNCTION resource_booking_reject_immutable_mutation()
    RETURNS trigger
    LANGUAGE plpgsql
    AS $
    BEGIN
        RAISE EXCEPTION 'resource booking table % is append-only', TG_TABLE_NAME
            USING ERRCODE = '55000';
    END;
    $
    "#,
    r#"
    DO $
    BEGIN
        IF NOT EXISTS (
            SELECT 1 FROM pg_trigger
            WHERE tgrelid = 'resource_booking_capacity_versions'::regclass
              AND tgname = 'resource_booking_capacity_versions_immutable'
        ) THEN
            CREATE TRIGGER resource_booking_capacity_versions_immutable
            BEFORE UPDATE OR DELETE ON resource_booking_capacity_versions
            FOR EACH ROW EXECUTE FUNCTION resource_booking_reject_immutable_mutation();
        END IF;
        IF NOT EXISTS (
            SELECT 1 FROM pg_trigger
            WHERE tgrelid = 'resource_booking_events'::regclass
              AND tgname = 'resource_booking_events_immutable'
        ) THEN
            CREATE TRIGGER resource_booking_events_immutable
            BEFORE UPDATE OR DELETE ON resource_booking_events
            FOR EACH ROW EXECUTE FUNCTION resource_booking_reject_immutable_mutation();
        END IF;
    END
    $
    "#,
];
