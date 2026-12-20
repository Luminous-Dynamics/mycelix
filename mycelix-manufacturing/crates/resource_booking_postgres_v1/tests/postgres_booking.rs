use ed25519_dalek::SigningKey;
use manufacturing_common::capacity::{CapacityPool, CapacitySegment};
use resource_booking_postgres_v1::{
    BookingReceiptSigner, BookingWriteLeaseClaimsV1, BookingWriteLeaseProvider,
    BookingWriteScope, DurableBookingError, PostgresBookingConfig,
    PostgresResourceBookingStore, SignedBookingWriteLeaseV1,
    SoftwareBookingReceiptSigner,
};
use resource_booking_v1::{IntentRequest, ResourceAuthorityConfig};
use sqlx::postgres::PgPoolOptions;
use sqlx::Row;
use std::collections::BTreeMap;
use std::sync::Arc;
use tokio::sync::Barrier;
use uuid::Uuid;

struct StaticLeaseProvider {
    lease: SignedBookingWriteLeaseV1,
}

impl BookingWriteLeaseProvider for StaticLeaseProvider {
    fn current_lease(
        &self,
        owner_id: &str,
        resource_id: &str,
        scope: BookingWriteScope,
    ) -> Result<SignedBookingWriteLeaseV1, DurableBookingError> {
        if self.lease.claims.owner_id != owner_id
            || self.lease.claims.resource_id != resource_id
            || !self.lease.claims.scopes.contains(&scope)
        {
            return Err(DurableBookingError::WriteLeaseRejected);
        }
        Ok(self.lease.clone())
    }
}

async fn fixture(
    capacity_units: u64,
) -> (Arc<PostgresResourceBookingStore>, String, String, BTreeMap<String, [u8; 32]>) {
    let database_url = std::env::var("DATABASE_URL")
        .expect("DATABASE_URL must point to the PostgreSQL service container");
    let pool = PgPoolOptions::new()
        .max_connections(32)
        .connect(&database_url)
        .await
        .expect("connect to PostgreSQL service");

    let identity = sqlx::query(
        r#"
        SELECT
            (SELECT system_identifier::text FROM pg_control_system()) AS system_identifier,
            (SELECT timeline_id FROM pg_control_checkpoint()) AS timeline_id
        "#,
    )
    .fetch_one(&pool)
    .await
    .expect("read PostgreSQL system identifier and timeline");
    let system_identifier: String = identity.try_get("system_identifier").unwrap();
    let timeline_id: i32 = identity.try_get("timeline_id").unwrap();
    let base_now_micros: i64 = sqlx::query_scalar(
        "(EXTRACT(EPOCH FROM clock_timestamp()) * 1000000)::bigint"
    )
    .fetch_one(&pool)
    .await
    .unwrap();

    let suffix = Uuid::new_v4().to_string();
    let owner_id = format!("owner:{suffix}");
    let resource_id = format!("resource:{suffix}");
    let site_id = format!("site:{suffix}");
    let deployment_id = "resource-booking-ci".to_owned();
    let primary_id = "postgres-primary-ci".to_owned();

    let lease_key = SigningKey::from_bytes(&[41; 32]);
    let lease = SignedBookingWriteLeaseV1::sign(
        BookingWriteLeaseClaimsV1 {
            lease_id: format!("lease:{suffix}"),
            deployment_id: deployment_id.clone(),
            owner_id: owner_id.clone(),
            resource_id: resource_id.clone(),
            primary_id: primary_id.clone(),
            database_system_identifier: system_identifier,
            timeline_id: u32::try_from(timeline_id).unwrap(),
            generation: 1,
            valid_from_micros: base_now_micros - 1_000_000,
            expires_at_micros: base_now_micros + 100_000_000,
            scopes: vec![
                BookingWriteScope::ProvisionResource,
                BookingWriteScope::SubmitIntent,
                BookingWriteScope::PlaceHold,
                BookingWriteScope::AcceptHold,
            ],
        },
        "lease-key-ci",
        &lease_key,
    )
    .unwrap();

    let receipt_key = SigningKey::from_bytes(&[42; 32]);
    let receipt_signer = Arc::new(
        SoftwareBookingReceiptSigner::new("receipt-key-ci", receipt_key).unwrap(),
    );
    let receipt_trust = BTreeMap::from([(
        receipt_signer.key_id().to_owned(),
        receipt_signer.verifying_key().to_bytes(),
    )]);
    let lease_trust = BTreeMap::from([(
        "lease-key-ci".to_owned(),
        lease_key.verifying_key().to_bytes(),
    )]);

    let store = Arc::new(
        PostgresResourceBookingStore::new(
            pool,
            PostgresBookingConfig::new(deployment_id, primary_id),
            receipt_signer,
            receipt_trust.clone(),
            Arc::new(StaticLeaseProvider { lease }),
            lease_trust,
        )
        .unwrap(),
    );
    store.migrate().await.unwrap();
    store
        .register_resource(
            ResourceAuthorityConfig {
                owner_id: owner_id.clone(),
                resource_id: resource_id.clone(),
                site_id,
                authority_reference: "authority:owner-booking-ci".into(),
                capacity: CapacityPool {
                    resource_id: resource_id.clone(),
                    unit: "parallel_test_slots".into(),
                    window_start_micros: base_now_micros - 1_000_000,
                    window_end_micros: base_now_micros + 100_000_000,
                    segments: vec![CapacitySegment {
                        start_micros: base_now_micros - 1_000_000,
                        end_micros: base_now_micros + 100_000_000,
                        capacity_units,
                    }],
                },
            },
        )
        .await
        .unwrap();
    (store, owner_id, resource_id, receipt_trust)
}

fn request(
    owner_id: &str,
    resource_id: &str,
    site_id: &str,
    request_id: &str,
    start_micros: i64,
    end_micros: i64,
) -> IntentRequest {
    IntentRequest {
        request_id: request_id.to_owned(),
        owner_id: owner_id.to_owned(),
        resource_id: resource_id.to_owned(),
        site_id: site_id.to_owned(),
        work_package_reference: format!("work-package:{request_id}"),
        process_reference: "process:pressure-test-v1".into(),
        capability_reference: "capability:test-bay-v1".into(),
        terms_reference: "terms:sha256:aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa".into(),
        start_micros,
        end_micros,
        units: 1,
        unit: "parallel_test_slots".into(),
    }
}

#[tokio::test]
async fn postgres_serializable_lifecycle_signs_receipts_and_resolves_lost_ack_retry() {
    let (store, owner_id, resource_id, trusted_receipt_keys) = fixture(1).await;
    let now = store.database_now_micros().await.unwrap();
    let site_id = store.snapshot(&owner_id, &resource_id, now).await.unwrap().site_id;
    let intent = request(
        &owner_id,
        &resource_id,
        &site_id,
        "durable-job-1",
        now + 10_000_000,
        now + 20_000_000,
    );

    store
        .submit_intent(intent, "submit:durable-job-1")
        .await
        .unwrap();

    let hold = store
        .place_hold(
            &owner_id,
            &resource_id,
            "durable-job-1",
            "hold:durable-job-1",
            0,
            now + 30_000_000,
        )
        .await
        .unwrap();

    // Simulate a lost client acknowledgement: replaying the same operation
    // key returns the exact persisted receipt and does not add a revision.
    let replay = store
        .place_hold(
            &owner_id,
            &resource_id,
            "durable-job-1",
            "hold:durable-job-1",
            0,
            now + 30_000_000,
        )
        .await
        .unwrap();
    assert_eq!(hold, replay);

    let signed = store
        .accept_hold(
            &owner_id,
            &resource_id,
            &hold.hold_id,
            "accept:durable-job-1",
            1,
        )
        .await
        .unwrap();
    signed.verify(&trusted_receipt_keys).unwrap();
    let replayed_booking = store
        .accept_hold(
            &owner_id,
            &resource_id,
            &hold.hold_id,
            "accept:durable-job-1",
            1,
        )
        .await
        .unwrap();
    assert_eq!(signed, replayed_booking);

    let persisted = store
        .lookup_booking_by_request(&owner_id, &resource_id, "durable-job-1")
        .await
        .unwrap()
        .unwrap();
    persisted.verify(&trusted_receipt_keys).unwrap();
    assert_eq!(persisted, signed);

    let snapshot = store
        .snapshot(&owner_id, &resource_id, now + 11_000_000)
        .await
        .unwrap();
    assert_eq!(snapshot.schedule_revision, 2);
    assert_eq!(snapshot.active_hold_count, 0);
    assert_eq!(snapshot.accepted_booking_count, 1);
    let history = store
        .verify_schedule_history(&owner_id, &resource_id)
        .await
        .unwrap();
    assert!(history.valid);
    assert_eq!(history.event_count, 2);
    assert_eq!(history.reconstructed_revision, 2);
    assert_eq!(
        store.outbox_pending_count(&owner_id, &resource_id).await.unwrap(),
        2
    );
}

#[tokio::test]
async fn postgres_concurrent_last_slot_race_and_refreshed_revision_retries_never_overbook() {
    let (store, owner_id, resource_id, _) = fixture(1).await;
    let now = store.database_now_micros().await.unwrap();
    let site_id = store.snapshot(&owner_id, &resource_id, now).await.unwrap().site_id;
    const CONTENDERS: usize = 16;

    for index in 0..CONTENDERS {
        let id = format!("durable-race-{index}");
        store
            .submit_intent(
                request(
                    &owner_id,
                    &resource_id,
                    &site_id,
                    &id,
                    now + 10_000_000,
                    now + 20_000_000,
                ),
                &format!("submit:{id}"),
            )
            .await
            .unwrap();
    }

    let barrier = Arc::new(Barrier::new(CONTENDERS));
    let mut workers = Vec::new();
    for index in 0..CONTENDERS {
        let store = Arc::clone(&store);
        let barrier = Arc::clone(&barrier);
        let owner = owner_id.clone();
        let resource = resource_id.clone();
        workers.push(tokio::spawn(async move {
            let id = format!("durable-race-{index}");
            barrier.wait().await;
            store
                .place_hold(
                    &owner,
                    &resource,
                    &id,
                    &format!("hold:{id}"),
                    0,
                    now + 50_000_000,
                )
                .await
        }));
    }

    let mut winner = None;
    for (index, worker) in workers.into_iter().enumerate() {
        if let Ok(Ok(receipt)) = worker.await {
            assert!(winner.replace((index, receipt)).is_none());
        }
    }
    let (winner_index, winner_receipt) = winner.expect("exactly one hold should commit");
    assert_eq!(
        store
            .snapshot(&owner_id, &resource_id, now + 1_000_000)
            .await
            .unwrap()
            .active_hold_count,
        1
    );

    // Every losing operation retries on the current revision. The capacity
    // calculator, not just the stale-revision check, must reject the last slot.
    let mut conflicts = 0;
    for index in 0..CONTENDERS {
        if index == winner_index {
            continue;
        }
        let id = format!("durable-race-{index}");
        let error = store
            .place_hold(
                &owner_id,
                &resource_id,
                &id,
                &format!("hold:{id}:retry"),
                1,
                now + 50_000_000,
            )
            .await
            .unwrap_err();
        if matches!(error, DurableBookingError::CapacityConflict(_)) {
            conflicts += 1;
        }
    }
    assert_eq!(conflicts, CONTENDERS - 1);
    assert_eq!(winner_receipt.schedule_revision_after, 1);
    let snapshot = store
        .snapshot(&owner_id, &resource_id, now + 2_000_000)
        .await
        .unwrap();
    assert_eq!(snapshot.schedule_revision, 1);
    assert_eq!(snapshot.active_hold_count, 1);
    assert!(
        store
            .verify_schedule_history(&owner_id, &resource_id)
            .await
            .unwrap()
            .valid
    );
}
