// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Two-agent qualification for emergency-resource fulfillment authority.
//!
//! Contract: docs/research/CIVIC_RESOURCE_AUTHORITY_QUALIFICATION_V0.md
//! Related: public Mycelix issues #6929 and #6935.
//!
//! The test is ignored because it requires packed Identity and Civic DNA bundles
//! built against the pinned Holochain runtime. It uses synthetic trust-proof
//! bytes solely to satisfy the real Civic eligibility gate; it is not a
//! cryptographic trust-proof or production identity test.

mod harness;

use harness::{DnaPaths, TestAgent, setup_test_agents_from_roles};
use holochain::prelude::*;
use holochain::sweettest::await_consistency;
use serial_test::serial;

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct IssueTrustCredentialInput {
    subject_did: String,
    issuer_did: String,
    kvector_commitment: Vec<u8>,
    range_proof: Vec<u8>,
    trust_score_lower: f32,
    trust_score_upper: f32,
    expires_at: Option<Timestamp>,
    supersedes: Option<String>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
enum ResourceType {
    Medical,
    Personnel,
    Equipment,
    Shelter,
    Transport,
    Communication,
    Food,
    Water,
    Power,
    Fuel,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
enum UrgencyLevel {
    Critical,
    High,
    Medium,
    Low,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
enum RequestStatus {
    Pending,
    Approved,
    Fulfilled,
    PartiallyFulfilled,
    Denied,
    Cancelled,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct RegisterResourceInput {
    id: String,
    resource_type: ResourceType,
    name: String,
    quantity: u32,
    unit: String,
    location: String,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct RequestResourceInput {
    disaster_hash: ActionHash,
    resource_type: ResourceType,
    quantity_needed: u32,
    urgency: UrgencyLevel,
    location: String,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct FulfillRequestInput {
    request_hash: ActionHash,
    resource_hash: ActionHash,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct ResourceRequest {
    disaster_hash: ActionHash,
    requesting_team: AgentPubKey,
    resource_type: ResourceType,
    quantity_needed: u32,
    urgency: UrgencyLevel,
    location: String,
    status: RequestStatus,
    fulfilled_by: Option<ActionHash>,
}

fn did(agent: &TestAgent) -> String {
    format!("did:mycelix:{}", agent.agent_pubkey)
}

fn synthetic_commitment(seed: u8) -> Vec<u8> {
    vec![seed; 32]
}

async fn issue_synthetic_peer_attestation(issuer: &TestAgent, subject: &TestAgent, seed: u8) {
    let input = IssueTrustCredentialInput {
        subject_did: did(subject),
        issuer_did: did(issuer),
        kvector_commitment: synthetic_commitment(seed),
        // Intentionally synthetic. This is only a gate-fixture for this test,
        // not a valid/verified STARK range proof. See issue #6935.
        range_proof: vec![b'S', b'Y', b'N', b'T', b'H', b'E', b'T', b'I', b'C'],
        trust_score_lower: 0.99,
        trust_score_upper: 1.0,
        expires_at: None,
        supersedes: None,
    };

    let result: Result<Record, _> = issuer
        .call_zome_fn_on_role_fallible(
            "identity",
            "trust_credential",
            "issue_trust_credential",
            input,
        )
        .await;
    assert!(
        result.is_ok(),
        "synthetic trust credential fixture failed during setup; do not interpret this as evidence about cross-agent fulfillment: {:?}",
        result.as_ref().err()
    );
}

fn decode_request(record: &Record) -> ResourceRequest {
    record
        .entry()
        .to_app_option::<ResourceRequest>()
        .expect("ResourceRequest entry should deserialize")
        .expect("record should contain a public ResourceRequest entry")
}

async fn read_one_request(
    observer: &TestAgent,
    disaster_hash: ActionHash,
) -> ResourceRequest {
    let records: Vec<Record> = observer
        .call_zome_fn_on_role(
            "civic",
            "emergency_resources",
            "get_resource_requests",
            disaster_hash,
        )
        .await;

    assert_eq!(
        records.len(),
        1,
        "expected exactly one logical request visible to the independent observer"
    );
    decode_request(&records[0])
}

fn register_resource_input(id: &str) -> RegisterResourceInput {
    RegisterResourceInput {
        id: id.to_string(),
        resource_type: ResourceType::Medical,
        name: "Synthetic medical supply".to_string(),
        quantity: 10,
        unit: "kits".to_string(),
        location: "Sweettest-only staging area".to_string(),
    }
}

fn request_resource_input(disaster_hash: ActionHash, location: &str) -> RequestResourceInput {
    RequestResourceInput {
        disaster_hash,
        resource_type: ResourceType::Medical,
        quantity_needed: 2,
        urgency: UrgencyLevel::High,
        location: location.to_string(),
    }
}

#[tokio::test(flavor = "multi_thread")]
#[serial]
#[ignore = "requires packed Identity + Civic DNAs; synthetic identity bootstrap; qualification experiment"]
async fn provider_fulfillment_is_peer_visible_without_rewriting_request_author() {
    let agents = setup_test_agents_from_roles(
        &[
            ("identity", DnaPaths::identity()),
            ("civic", DnaPaths::civic()),
        ],
        2,
    )
    .await;

    assert_eq!(agents.len(), 2, "two independent conductors are required");
    let requester = &agents[0];
    let provider = &agents[1];

    assert_ne!(
        requester.agent_pubkey,
        provider.agent_pubkey,
        "requester and provider must have distinct agent keys"
    );
    for agent in [requester, provider] {
        assert!(
            agent.role_cells.contains_key("identity"),
            "Identity DNA missing from this conductor; do not continue with a partial hApp"
        );
        assert!(
            agent.role_cells.contains_key("civic"),
            "Civic DNA missing from this conductor; do not continue with a partial hApp"
        );
    }

    // Foundational DID creation auto-creates the initial MFA state inside the
    // Identity DNA. No production policy or author-binding rule is changed.
    for agent in [requester, provider] {
        let did_result: Result<Record, _> = agent
            .call_zome_fn_on_role_fallible("identity", "did_registry", "create_did", ())
            .await;
        assert!(
            did_result.is_ok(),
            "DID fixture setup failed; do not interpret this as evidence about cross-agent fulfillment: {:?}",
            did_result.as_ref().err()
        );
    }

    // Reciprocal test-only attestations are intended to raise community-derived
    // dimensions. The real Civic proposal gate is verified by the positive
    // control below; the test does not assume bootstrap succeeded. They use
    // synthetic proof bytes; cryptographic proof validity is out of scope and
    // explicitly tracked by #6935.
    issue_synthetic_peer_attestation(requester, provider, 0xA1).await;
    issue_synthetic_peer_attestation(provider, requester, 0xB2).await;

    let requester_identity = requester.role_cells.get("identity").unwrap();
    let provider_identity = provider.role_cells.get("identity").unwrap();
    await_consistency([requester_identity, provider_identity])
        .await
        .expect("Identity DHTs must converge before testing Civic gates");

    // POSITIVE CONTROL: provider B must first pass the real Civic bridge
    // proposal gate and fulfill its own request. If this fails, the run is
    // blocked at eligibility/setup and is not evidence of an author mismatch.
    let own_resource_result: Result<Record, _> = provider
        .call_zome_fn_on_role_fallible(
            "civic",
            "emergency_resources",
            "register_resource",
            register_resource_input("resource-provider-own"),
        )
        .await;
    assert!(
        own_resource_result.is_ok(),
        "provider Civic proposal-gate/resource positive control failed; do not interpret as author-binding evidence: {:?}",
        own_resource_result.as_ref().err()
    );
    let own_resource = own_resource_result.expect("checked provider resource result");
    let own_disaster = ActionHash::from_raw_36(vec![0x11; 36]);
    let own_request_result: Result<Record, _> = provider
        .call_zome_fn_on_role_fallible(
            "civic",
            "emergency_resources",
            "request_resource",
            request_resource_input(own_disaster.clone(), "positive-control zone"),
        )
        .await;
    assert!(
        own_request_result.is_ok(),
        "provider basic Civic request precondition failed: {:?}",
        own_request_result.as_ref().err()
    );
    let own_request = own_request_result.expect("checked provider request result");
    let own_fulfillment: Result<Record, _> = provider
        .call_zome_fn_on_role_fallible(
            "civic",
            "emergency_resources",
            "fulfill_request",
            FulfillRequestInput {
                request_hash: own_request.action_address().clone(),
                resource_hash: own_resource.action_address().clone(),
            },
        )
        .await;

    assert!(
        own_fulfillment.is_ok(),
        "same-author positive control must pass before interpreting cross-author behavior: {:?}",
        own_fulfillment.err()
    );

    let requester_civic = requester.role_cells.get("civic").unwrap();
    let provider_civic = provider.role_cells.get("civic").unwrap();
    await_consistency([requester_civic, provider_civic])
        .await
        .expect("positive-control Civic DHTs must converge");

    let own_visible = read_one_request(requester, own_disaster).await;
    assert_eq!(
        own_visible.status,
        RequestStatus::Fulfilled,
        "independent requester-side observer must see same-author positive control"
    );

    // CROSS-AUTHOR CASE: provider B has a second resource, while requester A
    // remains the author of the request that B is asked to fulfill.
    let provider_resource_result: Result<Record, _> = provider
        .call_zome_fn_on_role_fallible(
            "civic",
            "emergency_resources",
            "register_resource",
            register_resource_input("resource-provider-for-requester"),
        )
        .await;
    assert!(
        provider_resource_result.is_ok(),
        "provider resource precondition failed before cross-author case: {:?}",
        provider_resource_result.as_ref().err()
    );
    let provider_resource =
        provider_resource_result.expect("checked cross-author provider resource result");

    let requester_disaster = ActionHash::from_raw_36(vec![0x22; 36]);
    let requester_request_result: Result<Record, _> = requester
        .call_zome_fn_on_role_fallible(
            "civic",
            "emergency_resources",
            "request_resource",
            request_resource_input(requester_disaster.clone(), "cross-author test zone"),
        )
        .await;
    assert!(
        requester_request_result.is_ok(),
        "requester basic Civic gate failed; this is an eligibility precondition, not a provider-author result: {:?}",
        requester_request_result.as_ref().err()
    );
    let requester_request =
        requester_request_result.expect("checked original requester request result");

    // Ensure the provider can retrieve the exact request before attempting
    // fulfillment; a missing peer record is a synchronization/setup failure.
    await_consistency([requester_civic, provider_civic])
        .await
        .expect("request must propagate to provider before fulfillment");

    let provider_result: Result<Record, _> = provider
        .call_zome_fn_on_role_fallible(
            "civic",
            "emergency_resources",
            "fulfill_request",
            FulfillRequestInput {
                request_hash: requester_request.action_address().clone(),
                resource_hash: provider_resource.action_address().clone(),
            },
        )
        .await;

    await_consistency([requester_civic, provider_civic])
        .await
        .expect("post-fulfillment Civic DHTs must converge");

    let requester_visible = read_one_request(requester, requester_disaster).await;
    let error_text = provider_result
        .as_ref()
        .err()
        .map(|error| format!("{error:?}"))
        .unwrap_or_else(|| "provider coordinator returned Ok".to_string());

    assert!(
        provider_result.is_ok()
            && requester_visible.status == RequestStatus::Fulfilled
            && requester_visible.fulfilled_by.as_ref() == Some(provider_resource.action_address()),
        "CIV-RESOURCE-AUTH-001 failed: cross-author provider fulfillment was not independently visible. \
         provider_result={error_text}; requester_status={:?}; fulfilled_by={:?}; expected_resource={:?}. \
         Preserve original-author integrity rules; solve with a separate authorized append-only fulfillment assertion.",
        requester_visible.status,
        requester_visible.fulfilled_by,
        provider_resource.action_address()
    );

    // A retry after successful fulfillment must not create a second logical
    // effect or regress the request.
    let retry: Result<Record, _> = provider
        .call_zome_fn_on_role_fallible(
            "civic",
            "emergency_resources",
            "fulfill_request",
            FulfillRequestInput {
                request_hash: requester_request.action_address().clone(),
                resource_hash: provider_resource.action_address().clone(),
            },
        )
        .await;
    assert!(
        retry.is_err(),
        "retry of an already fulfilled request must not create another logical effect"
    );

    let after_retry = read_one_request(requester, requester_disaster).await;
    assert_eq!(after_retry.status, RequestStatus::Fulfilled);
    assert_eq!(
        after_retry.fulfilled_by,
        Some(provider_resource.action_address().clone())
    );
}
