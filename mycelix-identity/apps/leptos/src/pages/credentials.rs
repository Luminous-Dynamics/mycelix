// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Read-only view of credentials already loaded by the Identity context.
//! Credential issuance, revocation and verification remain owned by the
//! corresponding Identity zome/coordinator and are not performed by this page.

use leptos::prelude::*;

use crate::identity_context::use_identity;
use identity_leptos_types::CredentialView;

fn credential_card(credential: CredentialView, now_secs: i64, collection: &'static str) -> impl IntoView {
    let status = credential.status_label(now_secs);
    let status_class = match status {
        "Revoked" => "credential-status revoked",
        "Expired" => "credential-status expired",
        _ => "credential-status active",
    };
    let credential_type = credential.credential_type.join(" · ");
    let credential_type = if credential_type.is_empty() {
        "Verifiable Credential".to_string()
    } else {
        credential_type
    };
    let schema = credential
        .schema_id
        .as_deref()
        .unwrap_or("No schema reference supplied")
        .to_string();
    let expires = credential
        .expires_at
        .map(|timestamp| timestamp.to_string())
        .unwrap_or_else(|| "No expiry supplied".to_string());

    view! {
        <article class="credential-card">
            <div class="credential-card-header">
                <div>
                    <span class="eyebrow">{collection}</span>
                    <h3>{credential_type}</h3>
                </div>
                <span class=status_class>{status}</span>
            </div>
            <dl class="credential-details">
                <dt>"Issuer"</dt>
                <dd>{credential.issuer_did}</dd>
                <dt>"Credential ID"</dt>
                <dd>{credential.id}</dd>
                <dt>"Issued at (Unix seconds)"</dt>
                <dd>{credential.issued_at.to_string()}</dd>
                <dt>"Expires at (Unix seconds)"</dt>
                <dd>{expires}</dd>
                <dt>"Schema"</dt>
                <dd>{schema}</dd>
            </dl>
        </article>
    }
}

#[component]
pub fn CredentialsPage() -> impl IntoView {
    let ctx = use_identity();
    let held = ctx.credentials_held;
    let issued = ctx.credentials_issued;
    let now_secs = (js_sys::Date::now() / 1_000.0) as i64;

    view! {
        <div class="page credentials-page">
            <header class="page-header">
                <span class="eyebrow">"IDENTITY · VERIFIABLE CREDENTIALS"</span>
                <h1>"Credentials"</h1>
                <p class="page-subtitle">
                    "A read-only view of credentials held by or issued from this identity. Issuance, verification and revocation remain with their authoritative Identity services."
                </p>
            </header>

            <section class="credential-boundary" role="note" aria-label="Credential display boundary">
                <strong>"Credential records are claims, not automatic proof of current authority."</strong>
                <p>
                    "This page displays the metadata currently available through IdentityContext. It does not independently verify signatures, issuer trust, current key status, subject consent, task scope or legal authority. Full claim payloads are not rendered here by default."
                </p>
            </section>

            <section class="credential-summary" aria-label="Credential counts">
                <div class="credential-summary-card">
                    <span class="credential-summary-value">{move || held.get().len()}</span>
                    <span class="credential-summary-label">"Held credentials"</span>
                </div>
                <div class="credential-summary-card">
                    <span class="credential-summary-value">{move || issued.get().len()}</span>
                    <span class="credential-summary-label">"Issued credentials"</span>
                </div>
            </section>

            <section class="credential-section">
                <div class="section-heading">
                    <div>
                        <span class="eyebrow">"PRESENTED TO THIS IDENTITY"</span>
                        <h2>"Held credentials"</h2>
                    </div>
                </div>
                {move || {
                    let records = held.get();
                    if records.is_empty() {
                        view! {
                            <div class="empty-state">
                                <h3>"No held credentials available"</h3>
                                <p>"No credential records are currently present in the Identity context. This may mean none have been loaded or the connected source has not supplied any records."</p>
                            </div>
                        }.into_view()
                    } else {
                        records.into_iter()
                            .map(|record| credential_card(record, now_secs, "HELD"))
                            .collect_view()
                    }
                }}
            </section>

            <section class="credential-section">
                <div class="section-heading">
                    <div>
                        <span class="eyebrow">"ISSUED BY THIS IDENTITY"</span>
                        <h2>"Issued credentials"</h2>
                    </div>
                </div>
                {move || {
                    let records = issued.get();
                    if records.is_empty() {
                        view! {
                            <div class="empty-state">
                                <h3>"No issued credentials available"</h3>
                                <p>"No issued credential records are currently present in the Identity context. The page does not infer issuance from held credentials."</p>
                            </div>
                        }.into_view()
                    } else {
                        records.into_iter()
                            .map(|record| credential_card(record, now_secs, "ISSUED"))
                            .collect_view()
                    }
                }}
            </section>
        </div>
    }
}
