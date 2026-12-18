// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Inspect the Identity organization-authority reference fixture.
//!
//! This page evaluates synthetic cases with the pure Rust reference core.
//! It does not query an organization registry, verify proofs, issue grants,
//! or authorize a Holochain mutation.

use leptos::prelude::*;
use serde::Deserialize;
use mycelix_org_authority_core::{evaluate_case, AuthorityCase, Disposition};

#[derive(Clone, Debug, Deserialize)]
struct AuthorityFixture {
    schema_version: String,
    fixture_id: String,
    evidence_class: String,
    cases: Vec<AuthorityCase>,
}

fn load_fixture() -> Result<AuthorityFixture, String> {
    serde_json::from_str(include_str!(
        "../../../../contracts/organization_authority_grants_v1.json"
    ))
    .map_err(|error| format!("Could not parse the frozen authority fixture: {error}"))
}

fn disposition_label(value: Disposition) -> &'static str {
    match value {
        Disposition::Authorized => "Authorized by reference policy",
        Disposition::Denied => "Denied",
        Disposition::Expired => "Expired",
        Disposition::Revoked => "Revoked",
        Disposition::Suspended => "Suspended",
        Disposition::ScopeMismatch => "Scope mismatch",
        Disposition::InvalidDelegation => "Invalid delegation",
        Disposition::IdempotentReplay => "Idempotent replay",
        Disposition::ReplayConflict => "Replay conflict",
        Disposition::SequenceConflict => "Sequence conflict",
        Disposition::Indeterminate => "Indeterminate",
    }
}

fn disposition_class(value: Disposition) -> &'static str {
    match value {
        Disposition::Authorized | Disposition::IdempotentReplay => "org-auth-status org-auth-status-ok",
        Disposition::Denied | Disposition::Expired | Disposition::Revoked
        | Disposition::Suspended | Disposition::ScopeMismatch
        | Disposition::InvalidDelegation | Disposition::ReplayConflict
        | Disposition::SequenceConflict => "org-auth-status org-auth-status-blocked",
        Disposition::Indeterminate => "org-auth-status org-auth-status-unknown",
    }
}

fn remediation_guidance(case_id: &str, disposition: Disposition) -> (&'static str, &'static str, &'static str) {
    match disposition {
        Disposition::Authorized => (
            "Reference evaluation allows this synthetic case",
            "No access request",
            "This is only the pure reference evaluator's result. The destination Policy Enforcement Point must still validate caller provenance and current source-owned evidence before a write.",
        ),
        Disposition::IdempotentReplay => (
            "Exact prior receipt recognized",
            "No new access request",
            "Preserve the original receipt and do not repeat the consequential effect. A replay conflict must be reconciled rather than converted into an approval request.",
        ),
        Disposition::Indeterminate if case_id == "OA-14" => (
            "Authority source unavailable",
            "Retry after source recovery",
            "The evaluator cannot establish current authority because its source is unavailable. This is a transient evidence/availability condition, not a request for new authority. Keep the operation uncommitted and re-evaluate after an authoritative source view is available.",
        ),
        Disposition::Indeterminate if case_id == "OA-16" => (
            "Conflicting authorization records",
            "Resolve the conflict; do not request approval",
            "Conflicting grant content requires source reconciliation and an auditable resolution. A human approval must not choose which signed record is authoritative or erase the conflict.",
        ),
        Disposition::ReplayConflict if case_id == "OA-29" => (
            "Conflicting prior receipts",
            "Reconcile the complete receipt set; do not retry or request approval",
            "Two prior receipts use the same idempotency key but bind conflicting effective scopes. The evaluator must inspect the complete receipt set and preserve the collision as ReplayConflict; it must not select the first receipt or turn a duplicate-effect conflict into a new access request.",
        ),
        Disposition::Denied if case_id == "OA-30" => (
            "Issuer-control proof has a stale authority epoch",
            "Resolve the current control snapshot; do not rewrite the epoch in the UI",
            "The issuer-control proof epoch does not match the current organization control snapshot. Obtain a fresh source-owned proof and re-evaluate through the trusted Identity adapter. The reference evaluator compares the epochs; it does not generate or advance them.",
        ),
        Disposition::Indeterminate => (
            "Required identity or control evidence is unresolved",
            "Resolve or verify evidence; do not request authority",
            "Unknown or insufficient organization-control, membership, or signing-key evidence is a missing-information condition. Resolve the source proof and re-evaluate; do not convert this state into a requestable access denial.",
        ),
        _ => (
            "Reference evaluator denies this synthetic request",
            "Not requestable in this fixture",
            "A denial is not automatically requestable. An AuthZEN PDP may expose an Access Request only when policy explicitly marks the denial requestable with context.access_request, an expiry, and integrity-protected or server-resolved binding. This fixture does not provide such a signal.",
        ),
    }
}

fn display_scope(scope: &mycelix_org_authority_core::ResourceScope) -> String {
    match scope.scope_mode {
        mycelix_org_authority_core::ScopeMode::AllInOrganization => {
            "All resources within this organization".to_string()
        }
        mycelix_org_authority_core::ScopeMode::Enumerated => format!(
            "Programmes [{}] / Tasks [{}] / Routes [{}] / Sites [{}] / Regions [{}]",
            scope.programme_ids.join(", "),
            scope.task_scope_ids.join(", "),
            scope.qualification_route_ids.join(", "),
            scope.site_ids.join(", "),
            scope.regions.join(", "),
        ),
    }
}

#[component]
pub fn OrganizationAuthorityPage() -> impl IntoView {
    let fixture = load_fixture();

    match fixture {
        Err(error) => view! {
            <div class="page org-auth-page">
                <div class="org-auth-header">
                    <span class="eyebrow">IDENTITY / ORGANIZATION AUTHORITY</span>
                    <h1>"Organization Authority Workbench"</h1>
                    <p>{error}</p>
                </div>
            </div>
        }.into_view(),
        Ok(fixture) => {
            let cases = fixture.cases;
            let case_count = cases.len();
            // Compute the entire fixture once so the overview reports actual evaluator
            // behavior, not merely the expected dispositions encoded in the fixture.
            let actual_dispositions: Vec<Disposition> = cases.iter()
                .map(|case| evaluate_case(case).disposition)
                .collect();
            let actual_authorized_count = actual_dispositions.iter()
                .filter(|disposition| **disposition == Disposition::Authorized)
                .count();
            let actual_blocked_count = actual_dispositions.iter()
                .filter(|disposition| matches!(
                    **disposition,
                    Disposition::Denied | Disposition::Expired | Disposition::Revoked
                        | Disposition::Suspended | Disposition::ScopeMismatch
                        | Disposition::InvalidDelegation | Disposition::ReplayConflict
                        | Disposition::SequenceConflict
                ))
                .count();
            let actual_indeterminate_count = actual_dispositions.iter()
                .filter(|disposition| **disposition == Disposition::Indeterminate)
                .count();
            let actual_replay_count = actual_dispositions.iter()
                .filter(|disposition| **disposition == Disposition::IdempotentReplay)
                .count();
            let mismatch_count = cases.iter().zip(actual_dispositions.iter())
                .filter(|(case, actual)| case.expected.disposition != **actual)
                .count();

            let selected = RwSignal::new(0usize);
            let options = cases.clone();
            let detail_cases = cases.clone();

            view! {
                <div class="page org-auth-page">
                    <div class="org-auth-header">
                        <span class="eyebrow">IDENTITY / ORGANIZATION AUTHORITY</span>
                        <h1>"Organization Authority Workbench"</h1>
                        <p class="page-subtitle">
                            "Inspect organization control, membership, scoped action grants, delegation, revocation and replay decisions using the canonical Identity reference evaluator."
                        </p>
                    </div>

                    <section class="org-auth-boundary" role="note" aria-label="Reference implementation boundary">
                        <div class="org-auth-boundary-mark">"i"</div>
                        <div>
                            <strong>"Synthetic reference evaluation — not live authorization"</strong>
                            <p>
                                {format!("This workbench evaluates the {} frozen synthetic cases bundled with Identity using ", case_count)}
                                <code>"mycelix-org-authority-core"</code>
                                ". Upstream proof statuses are fixture inputs. This page does not verify signatures, query a live organization registry, create grants, or authorize a Holochain mutation. No legal-entity verification is implied."
                            </p>
                        </div>
                    </section>

                    <section class="org-auth-metrics" aria-label="Fixture summary">
                        <div class="org-auth-metric">
                            <span class="org-auth-metric-value">{case_count}</span>
                            <span class="org-auth-metric-label">"Frozen cases"</span>
                        </div>
                        <div class="org-auth-metric">
                            <span class="org-auth-metric-value">{actual_authorized_count}</span>
                            <span class="org-auth-metric-label">"Actual authorized"</span>
                        </div>
                        <div class="org-auth-metric">
                            <span class="org-auth-metric-value">{actual_blocked_count}</span>
                            <span class="org-auth-metric-label">"Actual blocked"</span>
                        </div>
                        <div class="org-auth-metric">
                            <span class="org-auth-metric-value">{actual_indeterminate_count}</span>
                            <span class="org-auth-metric-label">"Actual indeterminate"</span>
                        </div>
                        <div class="org-auth-metric">
                            <span class="org-auth-metric-value">{actual_replay_count}</span>
                            <span class="org-auth-metric-label">"Actual idempotent replays"</span>
                        </div>
                        <div class="org-auth-metric">
                            <span class="org-auth-metric-value">{mismatch_count}</span>
                            <span class="org-auth-metric-label">"Expectation mismatches"</span>
                        </div>
                    </section>

                    <section class="org-auth-selector-panel">
                        <div class="org-auth-panel-heading">
                            <div>
                                <span class="eyebrow">FROZEN TEST VECTORS</span>
                                <h2>"Select an authority case"</h2>
                            </div>
                            <span class="org-auth-fixture-id">{format!("{} / v{} / {}", fixture.fixture_id, fixture.schema_version, fixture.evidence_class)}</span>
                        </div>
                        <label class="org-auth-label" for="org-auth-case">"Case identifier"</label>
                        <select
                            id="org-auth-case"
                            class="form-select org-auth-select"
                            prop:value=move || selected.get().to_string()
                            on:change=move |event| {
                                if let Ok(index) = event_target_value(&event).parse::<usize>() {
                                    selected.set(index);
                                }
                            }
                        >
                            {options.iter().enumerate().map(|(index, case)| {
                                let id = case.case_id.clone();
                                let expected = disposition_label(case.expected.disposition);
                                view! {
                                    <option value=index.to_string()>
                                        {format!("{id} / {expected}")}
                                    </option>
                                }
                            }).collect_view()}
                        </select>
                        <p class="org-auth-selector-caption">
                            "Changing the case re-runs the pure reference evaluator against the selected fixture. It does not call a zome or mutate Identity state."
                        </p>
                    </section>

                    {move || {
                        let Some(case) = detail_cases.get(selected.get()).cloned() else {
                            return view! {
                                <section class="org-auth-panel">
                                    <p>"No authority cases are available in this fixture."</p>
                                </section>
                            }.into_view();
                        };
                        let actual = evaluate_case(&case).disposition;
                        let expected = case.expected.disposition;
                        let matched = actual == expected;
                        let direct = case.request.actor_did == case.grant.actor_did
                            && case.request.actor_key_id == case.grant.actor_key_id;
                        let actions = case.grant.actions.join(" / ");
                        let scope = display_scope(&case.grant.scope);
                        let requested_scope = format!(
                            "{} / {} / {} / {} / {}",
                            case.request.scope.programme_id,
                            case.request.scope.task_scope_id,
                            case.request.scope.qualification_route_id,
                            case.request.scope.site_id,
                            case.request.scope.region,
                        );
                        let membership = case.membership.clone();
                        let organization = case.organization.clone();
                        let grant = case.grant.clone();
                        let request = case.request.clone();
                        let replay = case.replay.clone();
                        let prior_receipt_bindings = replay.prior_receipts.iter().map(|receipt| {
                            format!(
                                "{} / {} / {} / {} / programme={} / task={} / route={} / site={} / region={} / seq={}",
                                receipt.idempotency_key,
                                receipt.actor_did,
                                receipt.actor_key_id,
                                receipt.action,
                                receipt.scope.programme_id,
                                receipt.scope.task_scope_id,
                                receipt.scope.qualification_route_id,
                                receipt.scope.site_id,
                                receipt.scope.region,
                                receipt.sequence,
                            )
                        }).collect::<Vec<_>>().join(" | ");
                        let source_status = case.source_status;
                        let as_of = case.as_of.clone();
                        let delegation = case.delegation.clone();
                        let delegated_membership = case.delegated_membership.clone();
                        let duplicate_count = case.duplicate_grants.len();
                        let authority_epoch_matches =
                            grant.issuer_control_proof.authority_epoch == organization.authority_epoch;
                        let expected_reason = case.expected.reason.clone();
                        let case_id = case.case_id.clone();
                        let (remediation_title, remediation_route, remediation_detail) =
                            remediation_guidance(&case_id, actual);

                        view! {
                            <div class="org-auth-detail">
                                <section class="org-auth-result-panel">
                                    <div class="org-auth-result-top">
                                        <div>
                                            <span class="eyebrow">REFERENCE DECISION / {case_id}</span>
                                            <h2>{disposition_label(actual)}</h2>
                                        </div>
                                        <span class={disposition_class(actual)}>
                                            {if matched { "Matches frozen expectation" } else { "DIFFERS FROM EXPECTATION" }}
                                        </span>
                                    </div>
                                    <div class="org-auth-result-grid">
                                        <div>
                                            <span class="org-auth-label">"Expected"</span>
                                            <strong>{disposition_label(expected)}</strong>
                                        </div>
                                        <div>
                                            <span class="org-auth-label">"Actual reference result"</span>
                                            <strong>{disposition_label(actual)}</strong>
                                        </div>
                                        <div class="org-auth-result-reason">
                                            <span class="org-auth-label">"Fixture rationale"</span>
                                            <p>{expected_reason}</p>
                                        </div>
                                    </div>
                                </section>

                                <section class="org-auth-remediation-panel" aria-label="Remediation and access request boundary">
                                    <div class="org-auth-remediation-heading">
                                        <div>
                                            <span class="eyebrow">REMEDIATION CLASSIFICATION</span>
                                            <h2>"An indeterminate result is not an approval request"</h2>
                                        </div>
                                        <span class="org-auth-mini-state">{remediation_route}</span>
                                    </div>
                                    <strong class="org-auth-remediation-title">{remediation_title}</strong>
                                    <p>{remediation_detail}</p>
                                    <div class="org-auth-remediation-rule">
                                        <strong>"AuthZEN ARAP boundary / Working Group Draft"</strong>
                                        <p>
                                            "Only a denied AuthZEN evaluation that explicitly includes a fresh "
                                            <code>"context.access_request"</code>
                                            " signal may be submitted to an Access Request Service. The signal must carry an expiry and denial binding. An approved task result still does not grant access: the PEP must re-evaluate the same subject, resource, action and authorization-relevant context, and enforce only a fresh allow decision."
                                        </p>
                                    </div>
                                    <p class="org-auth-muted">"This page has no Access Request Service, task handle, approver inbox or live PDP. It intentionally offers no request, approve or mutation control."</p>
                                </section>

                                <div class="org-auth-two-column">
                                    <section class="org-auth-panel">
                                        <div class="org-auth-panel-heading">
                                            <div><span class="eyebrow">PRINCIPAL CONTROL</span><h2>"Organization"</h2></div>
                                            <span class="org-auth-mini-state">{format!("{:?}", organization.control_status)}</span>
                                        </div>
                                        <dl class="org-auth-facts">
                                            <dt>"Organization ID"</dt><dd>{organization.organization_id}</dd>
                                            <dt>"Control policy"</dt><dd>{organization.control_policy_id} / {organization.control_policy_revision}</dd>
                                            <dt>"Current authority epoch"</dt><dd>{organization.authority_epoch}</dd>
                                            <dt>"Control proof"</dt><dd>{format!("{:?}", organization.control_proof_status)} / {organization.control_proof_ref}</dd>
                                            <dt>"Controller key"</dt><dd>{organization.control_key_id}</dd>
                                            <dt>"Key state"</dt><dd>{format!("{:?}", organization.control_key_status)}</dd>
                                            <dt>"Validity"</dt><dd>{organization.control_valid_from} to {organization.control_valid_until}</dd>
                                        </dl>
                                    </section>

                                    <section class="org-auth-panel">
                                        <div class="org-auth-panel-heading">
                                            <div><span class="eyebrow">CURRENT MEMBERSHIP</span><h2>"Actor and role"</h2></div>
                                            <span class="org-auth-mini-state">{format!("{:?}", membership.status)}</span>
                                        </div>
                                        <dl class="org-auth-facts">
                                            <dt>"Membership"</dt><dd>{membership.membership_id}</dd>
                                            <dt>"Actor DID"</dt><dd>{membership.actor_did}</dd>
                                            <dt>"Actor key"</dt><dd>{membership.actor_key_id}</dd>
                                            <dt>"Organization"</dt><dd>{membership.organization_id}</dd>
                                            <dt>"Role"</dt><dd>{membership.role_id}</dd>
                                            <dt>"Actor key state"</dt><dd>{format!("{:?}", membership.actor_key_status)}</dd>
                                            <dt>"Evidence / validity"</dt><dd>{format!("{:?}", membership.evidence_status)} / {membership.valid_from} to {membership.valid_until}</dd>
                                        </dl>
                                    </section>
                                </div>

                                <section class="org-auth-panel">
                                    <div class="org-auth-panel-heading">
                                        <div><span class="eyebrow">ACTION AUTHORITY</span><h2>"Organization grant"</h2></div>
                                        <span class="org-auth-mini-state">{format!("{:?}", grant.status)}</span>
                                    </div>
                                    <dl class="org-auth-facts org-auth-facts-wide">
                                        <dt>"Grant / revision"</dt><dd>{grant.grant_id} / {grant.revision}</dd>
                                        <dt>"Bound membership"</dt><dd>{grant.membership_id}</dd>
                                        <dt>"Bound actor / role"</dt><dd>{grant.actor_did} / {grant.role_id}</dd>
                                        <dt>"Allowed actions"</dt><dd>{actions}</dd>
                                        <dt>"Resource scope"</dt><dd>{scope}</dd>
                                        <dt>"Grant validity"</dt><dd>{grant.valid_from} to {grant.valid_until}</dd>
                                        <dt>"Issuer proof"</dt><dd>{format!("{:?}", grant.issuer_control_proof.status)} / {grant.issuer_control_proof.proof_ref}</dd>
                                        <dt>"Issuer proof authority epoch"</dt><dd>{grant.issuer_control_proof.authority_epoch}</dd>
                                        <dt>"Epoch binding"</dt><dd>{if authority_epoch_matches { "Matches current organization epoch" } else { "STALE / MISMATCH" }}</dd>
                                        <dt>"Grant key / signature"</dt><dd>{format!("{:?}", grant.key_status)} / {format!("{:?}", grant.signature_status)}</dd>
                                        <dt>"Reported grant signer key"</dt><dd>{grant.signature_signer_key_id}</dd>
                                        <dt>"Authorized organization issuer key"</dt><dd>{grant.issuer_control_proof.issuer_key_id}</dd>
                                        <dt>"Organization sequence"</dt><dd>{grant.sequence}</dd>
                                        <dt>"Duplicate grant records"</dt><dd>{duplicate_count}</dd>
                                    </dl>
                                </section>

                                <div class="org-auth-two-column">
                                    <section class="org-auth-panel">
                                        <div class="org-auth-panel-heading">
                                            <div><span class="eyebrow">DELEGATION</span><h2>"Authority narrowing"</h2></div>
                                        </div>
                                        {match delegation {
                                            None => view! { <p class="org-auth-muted">"No delegation is supplied for this case. Direct-actor evaluation applies."</p> }.into_view(),
                                            Some(delegation) => view! {
                                                <dl class="org-auth-facts">
                                                    <dt>"Delegation ID"</dt><dd>{delegation.delegation_id}</dd>
                                                    <dt>"Parent grant"</dt><dd>{delegation.parent_grant_id}</dd>
                                                    <dt>"Delegator"</dt><dd>{delegation.delegator_did}</dd>
                                                    <dt>"Delegatee"</dt><dd>{delegation.delegatee_did}</dd>
                                                    <dt>"Status / signature"</dt><dd>{format!("{:?}", delegation.status)} / {format!("{:?}", delegation.signature_status)}</dd>
                                                    <dt>"Reported delegation signer key"</dt><dd>{delegation.signature_signer_key_id}</dd>
                                                    <dt>"Required delegator key"</dt><dd>{delegation.delegator_key_id}</dd>
                                                    <dt>"Actions"</dt><dd>{delegation.actions.join(" / ")}</dd>
                                                    <dt>"Validity"</dt><dd>{delegation.valid_from} to {delegation.valid_until}</dd>
                                                    <dt>"Scope"</dt><dd>{display_scope(&delegation.scope)}</dd>
                                                </dl>
                                            }.into_view(),
                                        }}
                                        {match delegated_membership {
                                            None => view! { <p class="org-auth-muted">"No delegatee membership evidence supplied."</p> }.into_view(),
                                            Some(member) => view! {
                                                <div class="org-auth-subrecord">
                                                    <strong>"Delegatee membership"</strong>
                                                    <span>{member.membership_id} / {member.actor_did}</span>
                                                    <span>{member.organization_id} / {member.role_id} / {member.actor_key_id}</span>
                                                    <span>{format!("{:?}", member.status)} / {format!("{:?}", member.evidence_status)}</span>
                                                    <span>Key: {format!("{:?}", member.actor_key_status)}</span>
                                                    <span>{member.valid_from} to {member.valid_until}</span>
                                                </div>
                                            }.into_view(),
                                        }}
                                    </section>

                                    <section class="org-auth-panel">
                                        <div class="org-auth-panel-heading">
                                            <div><span class="eyebrow">REQUEST / REPLAY</span><h2>"Mutation envelope"</h2></div>
                                            <span class="org-auth-mini-state">{if direct { "Direct actor" } else { "Delegated actor" }}</span>
                                        </div>
                                        <dl class="org-auth-facts">
                                            <dt>"Requested actor"</dt><dd>{request.actor_did}</dd>
                                            <dt>"Actor key"</dt><dd>{request.actor_key_id}</dd>
                                            <dt>"Action"</dt><dd>{request.action}</dd>
                                            <dt>"Requested scope"</dt><dd>{requested_scope}</dd>
                                            <dt>"Payload digest"</dt><dd>{request.payload_digest}</dd>
                                            <dt>"Idempotency key"</dt><dd>{request.idempotency_key}</dd>
                                            <dt>"Request sequence"</dt><dd>{request.sequence}</dd>
                                            <dt>"Source status"</dt><dd>{format!("{:?}", source_status)}</dd>
                                            <dt>"Evaluation instant"</dt><dd>{as_of}</dd>
                                            <dt>"Replay envelope key"</dt><dd>{replay.idempotency_key}</dd>
                                            <dt>"Replay envelope digest"</dt><dd>{replay.payload_digest}</dd>
                                            <dt>"Last accepted sequence"</dt><dd>{replay.last_accepted_sequence}</dd>
                                            <dt>"Prior receipts"</dt><dd>{replay.prior_receipts.len()}</dd>
                                            <dt>"Prior receipt bindings"</dt><dd>{if prior_receipt_bindings.is_empty() { "None in this synthetic case".to_string() } else { prior_receipt_bindings.clone() }}</dd>
                                        </dl>
                                    </section>
                                </div>
                            </div>
                        }.into_view()
                    }}
                </div>
            }.into_view()
        }
    }
}
