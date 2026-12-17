
use holochain::prelude::*;
use holochain::sweettest::*;
use std::path::PathBuf;

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
enum ResourceType { PowerTool }
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
enum ResourceCondition { Good }
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
enum LocationConstraint { FixedLocation(String) }

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct DateRange {
    start: Timestamp,
    end: Timestamp,
    reason: Option<String>,
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Availability {
    days: Vec<u8>,
    start_minutes: u16,
    end_minutes: u16,
    timezone_offset_minutes: i16,
    exceptions: Vec<DateRange>,
    notes: Option<String>,
}
impl Default for Availability {
    fn default() -> Self {
        Self {
            days: vec![1, 2, 3, 4, 5],
            start_minutes: 540,
            end_minutes: 1020,
            timezone_offset_minutes: 0,
            exceptions: vec![],
            notes: None,
        }
    }
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct SharingModel {
    free: bool,
    deposit: Option<i64>,
    hourly_rate: i64,
    daily_rate: Option<i64>,
    accepts_time_credits: bool,
    accepts_circle_credits: bool,
    circle_hash: Option<ActionHash>,
}
impl Default for SharingModel {
    fn default() -> Self {
        Self {
            free: true,
            deposit: None,
            hourly_rate: 0,
            daily_rate: None,
            accepts_time_credits: true,
            accepts_circle_credits: true,
            circle_hash: None,
        }
    }
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct CreateResourceInput {
    name: String,
    description: String,
    resource_type: ResourceType,
    condition: ResourceCondition,
    photos: Vec<String>,
    location: LocationConstraint,
    availability: Availability,
    sharing_model: SharingModel,
    usage_instructions: String,
    liability_notes: Option<String>,
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct SetResourceAvailabilityInput {
    hash: ActionHash,
    available: bool,
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct GrantOwnerAvailabilityPermitAccessInput {
    resource_hash: ActionHash,
    requester: AgentPubKey,
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct OwnerAvailabilityPermitAccessGrant {
    delegate_hash: ActionHash,
    cap_grant_hash: ActionHash,
    cap_secret: CapSecret,
}
impl std::fmt::Debug for OwnerAvailabilityPermitAccessGrant {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OwnerAvailabilityPermitAccessGrant")
            .field("delegate_hash", &self.delegate_hash)
            .field("cap_grant_hash", &self.cap_grant_hash)
            .field("cap_secret", &"[REDACTED]")
            .finish()
    }
}
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct RequestOwnerAvailabilityPermitInput {
    owner_agent: AgentPubKey,
    resource_hash: ActionHash,
    cap_secret: CapSecret,
    request_id: String,
    purpose: String,
    service_case_ref: String,
}
impl std::fmt::Debug for RequestOwnerAvailabilityPermitInput {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RequestOwnerAvailabilityPermitInput")
            .field("owner_agent", &self.owner_agent)
            .field("resource_hash", &self.resource_hash)
            .field("cap_secret", &"[REDACTED]")
            .field("request_id", &self.request_id)
            .field("purpose", &self.purpose)
            .field("service_case_ref", &self.service_case_ref)
            .finish()
    }
}
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct OwnerAvailabilityPermit {
    resource_hash: ActionHash,
    requester: AgentPubKey,
    request_id: String,
    purpose: String,
    service_case_ref: String,
    resource_revision_hash: ActionHash,
    issued_at: Timestamp,
    expires_at: Timestamp,
    policy_version: String,
}

fn commons_dna_path() -> PathBuf {
    if let Ok(custom) = std::env::var("COMMONS_DNA_PATH") {
        return PathBuf::from(custom);
    }
    let mut path = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    path.pop();
    path.push("dna");
    path.push("mycelix_commons.dna");
    path
}

fn new_resource(name: &str) -> CreateResourceInput {
    CreateResourceInput {
        name: name.to_string(),
        description: "Synthetic shared assistive-equipment test resource".into(),
        resource_type: ResourceType::PowerTool,
        condition: ResourceCondition::Good,
        photos: vec![],
        location: LocationConstraint::FixedLocation("synthetic test facility".into()),
        availability: Availability::default(),
        sharing_model: SharingModel::default(),
        usage_instructions: "Test fixture only".into(),
        liability_notes: None,
    }
}
fn request_input(
    owner_agent: AgentPubKey,
    resource_hash: ActionHash,
    cap_secret: CapSecret,
    request_id: &str,
) -> RequestOwnerAvailabilityPermitInput {
    RequestOwnerAvailabilityPermitInput {
        owner_agent,
        resource_hash,
        cap_secret,
        request_id: request_id.to_string(),
        purpose: "mobility-support-session".into(),
        service_case_ref: "case:synthetic-001".into(),
    }
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "requires a packed Commons DNA and Holochain conductor (nix develop)"]
async fn owner_availability_permits_are_resource_scoped_revocable_and_hold_race_safe() {
    let mut conductor = SweetConductor::from_standard_config().await;
    let dna_file = SweetDnaFile::from_bundle(&commons_dna_path())
        .await
        .expect("load packed Commons DNA");
    let agents = SweetAgents::get(conductor.keystore(), 3).await;
    let apps = conductor
        .setup_app_for_agents("agewell-owner-permit-test", &agents, &[dna_file])
        .await
        .expect("install Commons DNA for owner, requester and unauthorized agent");

    let owner = &apps[0].cells()[0];
    let requester = &apps[1].cells()[0];
    let unauthorized = &apps[2].cells()[0];
    let owner_agent = owner.agent_pubkey().clone();
    let requester_agent = requester.agent_pubkey().clone();

    let resource_a: Record = conductor.call(
        &owner.zome("mutualaid_resources"),
        "create_resource",
        new_resource("permit-test-a"),
    ).await;
    let resource_b: Record = conductor.call(
        &owner.zome("mutualaid_resources"),
        "create_resource",
        new_resource("permit-test-b"),
    ).await;
    let hash_a = resource_a.action_address().clone();
    let hash_b = resource_b.action_address().clone();
    let resource_c: Record = conductor.call(
        &owner.zome("mutualaid_resources"),
        "create_resource",
        new_resource("permit-test-c-race"),
    ).await;
    let hash_c = resource_c.action_address().clone();

    let grant_a: OwnerAvailabilityPermitAccessGrant = conductor.call(
        &owner.zome("mutualaid_resources"),
        "grant_owner_availability_permit_access",
        GrantOwnerAvailabilityPermitAccessInput {
            resource_hash: hash_a.clone(),
            requester: requester_agent.clone(),
        },
    ).await;
    let grant_b: OwnerAvailabilityPermitAccessGrant = conductor.call(
        &owner.zome("mutualaid_resources"),
        "grant_owner_availability_permit_access",
        GrantOwnerAvailabilityPermitAccessInput {
            resource_hash: hash_b.clone(),
            requester: requester_agent.clone(),
        },
    ).await;

    let non_owner_grant: Result<OwnerAvailabilityPermitAccessGrant, _> = conductor
        .call_fallible(
            &requester.zome("mutualaid_resources"),
            "grant_owner_availability_permit_access",
            GrantOwnerAvailabilityPermitAccessInput {
                resource_hash: hash_c.clone(),
                requester: requester_agent.clone(),
            },
        )
        .await;
    assert!(non_owner_grant.is_err(), "only the resource owner may delegate permit access");

    // A valid function-level grant for B must not authorize a product
    // instance for which the owner has not delegated the requester.
    let unshared_result: Result<Record, _> = conductor.call_fallible(
        &requester.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(
            owner_agent.clone(),
            hash_c.clone(),
            grant_b.cap_secret.clone(),
            "permit-c-before-delegation",
        ),
    ).await;
    assert!(
        unshared_result.is_err(),
        "a delegation for B must not authorize another product instance"
    );

    let permit_b: Record = conductor.call(
        &requester.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(owner_agent.clone(), hash_b.clone(), grant_b.cap_secret.clone(), "permit-b-001"),
    ).await;
    let permit_b_entry: OwnerAvailabilityPermit = permit_b
        .entry()
        .to_app_option()
        .expect("decode owner permit")
        .expect("permit entry is public");
    assert_eq!(permit_b.action().author(), &owner_agent);
    assert_eq!(permit_b_entry.requester, requester_agent);
    assert_eq!(permit_b_entry.resource_hash, hash_b);
    assert_eq!(permit_b_entry.request_id, "permit-b-001");
    assert_eq!(permit_b_entry.purpose, "mobility-support-session");
    assert_eq!(permit_b_entry.service_case_ref, "case:synthetic-001");
    assert_eq!(permit_b_entry.policy_version, "owner-availability-v0.1");
    assert!(permit_b_entry.expires_at.as_micros() > permit_b_entry.issued_at.as_micros());
    assert_eq!(
        permit_b_entry.expires_at.as_micros() - permit_b_entry.issued_at.as_micros(),
        30_000_000,
        "owner availability permits use the configured 30-second TTL"
    );

    let permit_b_retry: Record = conductor.call(
        &requester.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(owner_agent.clone(), hash_b.clone(), grant_b.cap_secret.clone(), "permit-b-001"),
    ).await;
    assert_eq!(
        permit_b_retry.action_address(),
        permit_b.action_address(),
        "a live request ID must return the same permit record"
    );

    let unauthorized_result: Result<Record, _> = conductor.call_fallible(
        &unauthorized.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(owner_agent.clone(), hash_b.clone(), grant_b.cap_secret.clone(), "permit-b-eve"),
    ).await;
    assert!(unauthorized_result.is_err(), "assigned capability must not authorize another agent");

    // Revoke A. Bob retains an active function-scoped capability for B, so
    // the resource-specific revocation tombstone must reject use of B's key on A.
    let _: () = conductor.call(
        &owner.zome("mutualaid_resources"),
        "revoke_owner_availability_permit_access",
        grant_a.delegate_hash.clone(),
    ).await;
    let _: () = conductor.call(
        &owner.zome("mutualaid_resources"),
        "revoke_owner_availability_permit_access",
        grant_a.delegate_hash.clone(),
    ).await;

    let cross_resource_result: Result<Record, _> = conductor.call_fallible(
        &requester.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(owner_agent.clone(), hash_a, grant_b.cap_secret.clone(), "permit-a-after-revocation"),
    ).await;
    assert!(cross_resource_result.is_err(), "resource B's key must not bypass resource A's revocation");

    let held_resource: Record = conductor.call(
        &owner.zome("mutualaid_resources"),
        "set_resource_availability",
        SetResourceAvailabilityInput { hash: hash_b.clone(), available: false },
    ).await;
    let held_json: serde_json::Value = held_resource.entry().to_app_option()
        .expect("decode resource JSON").expect("resource entry");
    assert_eq!(held_json["currently_available"], false);

    // The availability check precedes the idempotency lookup, so an old
    // request_id cannot replay a still-live permit after the owner sets a hold.
    let replay_after_hold: Result<Record, _> = conductor.call_fallible(
        &requester.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(owner_agent.clone(), hash_b.clone(), grant_b.cap_secret.clone(), "permit-b-001"),
    ).await;
    assert!(replay_after_hold.is_err(), "a prior request_id must not bypass a new hold");

    let new_after_hold: Result<Record, _> = conductor.call_fallible(
        &requester.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(owner_agent.clone(), hash_b, grant_b.cap_secret.clone(), "permit-b-after-hold"),
    ).await;
    assert!(new_after_hold.is_err(), "owner must refuse new permits while unavailable");

    // Multi-agent race: one call updates the owner's availability, the other
    // asks the owner to append a permit to that same owner's source chain.
    let grant_c: OwnerAvailabilityPermitAccessGrant = conductor.call(
        &owner.zome("mutualaid_resources"),
        "grant_owner_availability_permit_access",
        GrantOwnerAvailabilityPermitAccessInput {
            resource_hash: hash_c.clone(),
            requester: requester_agent,
        },
    ).await;
    let baseline_c: Record = conductor.call(
        &requester.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(
            owner_agent.clone(),
            hash_c.clone(),
            grant_c.cap_secret.clone(),
            "permit-c-before-race",
        ),
    ).await;
    let baseline_c_entry: OwnerAvailabilityPermit = baseline_c
        .entry()
        .to_app_option()
        .expect("decode pre-race permit")
        .expect("permit entry");
    assert_eq!(baseline_c_entry.resource_revision_hash, hash_c);

    let hold_future = conductor.call_fallible(
        &owner.zome("mutualaid_resources"),
        "set_resource_availability",
        SetResourceAvailabilityInput { hash: hash_c.clone(), available: false },
    );
    let permit_future = conductor.call_fallible(
        &requester.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(owner_agent.clone(), hash_c.clone(), grant_c.cap_secret.clone(), "permit-c-race-001"),
    );
    let (hold_result, race_permit_result): (Result<Record, _>, Result<Record, _>) =
        tokio::join!(hold_future, permit_future);

    let final_hold_record = match hold_result {
        Ok(record) => record,
        Err(_) => conductor.call(
            &owner.zome("mutualaid_resources"),
            "set_resource_availability",
            SetResourceAvailabilityInput { hash: hash_c.clone(), available: false },
        ).await,
    };
    let final_hold_json: serde_json::Value = final_hold_record.entry().to_app_option()
        .expect("decode final resource JSON").expect("resource entry");
    assert_eq!(final_hold_json["currently_available"], false);

    if let Ok(race_permit) = race_permit_result {
        let race_permit_entry: OwnerAvailabilityPermit = race_permit
            .entry()
            .to_app_option()
            .expect("decode racing permit")
            .expect("permit entry");
        assert_eq!(
            race_permit_entry.resource_revision_hash,
            hash_c,
            "a successful racing permit must be anchored to the pre-hold resource revision"
        );
    }

    let after_race_result: Result<Record, _> = conductor.call_fallible(
        &requester.zome("mutualaid_resources"),
        "request_owner_availability_permit",
        request_input(owner_agent, hash_c, grant_c.cap_secret, "permit-c-after-hold"),
    ).await;
    assert!(after_race_result.is_err(), "no new permit may be issued after the hold commits");
}
