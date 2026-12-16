// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Timebank Integrity Zome
//! Defines entry types and validation for service offers, requests, exchanges, and time credits.

use hdi::prelude::*;
use mycelix_bridge_entry_types::{check_author_match, check_link_author_match};

/// Anchor entry for deterministic link bases
#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct Anchor(pub String);

/// Categories of care services available in the timebank
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum ServiceCategory {
    Childcare,
    Eldercare,
    PetCare,
    Cooking,
    Cleaning,
    Gardening,
    Tutoring,
    TechSupport,
    Transportation,
    Companionship,
    HealthSupport,
    HomeRepair,
    LegalAdvice,
    Counseling,
    ArtMusic,
    LanguageHelp,
    Administrative,
    Other(String),
}

impl ServiceCategory {
    /// Return a canonical string key for anchor-based discovery
    pub fn anchor_key(&self) -> String {
        match self {
            ServiceCategory::Childcare => "childcare".to_string(),
            ServiceCategory::Eldercare => "eldercare".to_string(),
            ServiceCategory::PetCare => "petcare".to_string(),
            ServiceCategory::Cooking => "cooking".to_string(),
            ServiceCategory::Cleaning => "cleaning".to_string(),
            ServiceCategory::Gardening => "gardening".to_string(),
            ServiceCategory::Tutoring => "tutoring".to_string(),
            ServiceCategory::TechSupport => "techsupport".to_string(),
            ServiceCategory::Transportation => "transportation".to_string(),
            ServiceCategory::Companionship => "companionship".to_string(),
            ServiceCategory::HealthSupport => "healthsupport".to_string(),
            ServiceCategory::HomeRepair => "homerepair".to_string(),
            ServiceCategory::LegalAdvice => "legaladvice".to_string(),
            ServiceCategory::Counseling => "counseling".to_string(),
            ServiceCategory::ArtMusic => "artmusic".to_string(),
            ServiceCategory::LanguageHelp => "languagehelp".to_string(),
            ServiceCategory::Administrative => "administrative".to_string(),
            ServiceCategory::Other(s) => format!("other_{}", s.to_lowercase().replace(' ', "_")),
        }
    }
}

/// Urgency level for service requests
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum UrgencyLevel {
    Low,
    Medium,
    High,
    Critical,
}

/// A service offer posted by a provider
#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct ServiceOffer {
    /// The agent offering the service
    pub provider: AgentPubKey,
    /// Category of service
    pub category: ServiceCategory,
    /// Short title for the offer
    pub title: String,
    /// Detailed description of what is offered
    pub description: String,
    /// Maximum hours available per week
    pub hours_available: f32,
    /// Availability description (e.g. "weekday mornings", "flexible")
    pub availability: String,
    /// Location or area served
    pub location: String,
    /// Skills or qualifications relevant to this offer
    pub skills_required: Vec<String>,
    /// Whether this offer is currently active
    pub active: bool,
    /// When the offer was created
    pub created_at: Timestamp,
    /// When the offer was last updated
    pub updated_at: Timestamp,
}

/// A service request posted by someone needing help
#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct ServiceRequest {
    /// The agent requesting help
    pub requester: AgentPubKey,
    /// Category of service needed
    pub category: ServiceCategory,
    /// Short title for the request
    pub title: String,
    /// Detailed description of what is needed
    pub description: String,
    /// Estimated hours needed
    pub hours_needed: f32,
    /// Preferred schedule
    pub preferred_schedule: String,
    /// Location where service is needed
    pub location: String,
    /// How urgent the request is
    pub urgency: UrgencyLevel,
    /// Whether this request is still open
    pub open: bool,
    /// When the request was created
    pub created_at: Timestamp,
    /// When the request was last updated
    pub updated_at: Timestamp,
}

/// A completed exchange of service between two agents
#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct TimeExchange {
    /// The service offer that was fulfilled
    pub offer_id: ActionHash,
    /// The service request that was fulfilled
    pub request_id: ActionHash,
    /// The provider who gave the service
    pub provider: AgentPubKey,
    /// The recipient who received the service
    pub recipient: AgentPubKey,
    /// Number of hours exchanged
    pub hours: f32,
    /// Category of service exchanged
    pub category: ServiceCategory,
    /// When the exchange was completed
    pub completed_at: Timestamp,
    /// Provider's rating of the recipient (1-5)
    pub rating_provider: Option<u8>,
    /// Recipient's rating of the provider (1-5)
    pub rating_recipient: Option<u8>,
    /// Optional notes about the exchange
    pub notes: String,
}

/// Immutable proposed terms for a two-party service exchange.
/// The ActionHash of this entry is the proposal digest accepted by both parties.
#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct ExchangeProposal {
    pub offer_id: ActionHash,
    pub request_id: ActionHash,
    pub provider: AgentPubKey,
    pub recipient: AgentPubKey,
    pub hours: f32,
    pub category: ServiceCategory,
    /// UTC service window; structured timestamps replace free-text schedule matching.
    pub service_start: Timestamp,
    pub service_end: Timestamp,
    /// The proposal must be accepted before this timestamp and before service_start.
    pub expires_at: Timestamp,
    /// Client-computed SHA-256 digest of any external terms artifact shown to both parties.
    /// The proposal ActionHash binds all in-record terms; this opaque digest is length-checked here.
    pub terms_digest: Vec<u8>,
}

/// A party's immutable acceptance of one exact proposal ActionHash.
/// There is deliberately no mutable "both accepted" boolean.
#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct ExchangeAcceptance {
    pub proposal_hash: ActionHash,
    pub party: AgentPubKey,
}

/// Time credit balance for an agent
#[hdk_entry_helper]
#[derive(Clone, PartialEq)]
pub struct TimeCredit {
    /// The agent this credit belongs to
    pub agent: AgentPubKey,
    /// Current balance in hours
    pub balance: f64,
    /// Total hours earned through providing services
    pub total_earned: f64,
    /// Total hours spent receiving services
    pub total_spent: f64,
    /// Last updated timestamp
    pub updated_at: Timestamp,
}

#[hdk_entry_types]
#[unit_enum(UnitEntryTypes)]
pub enum EntryTypes {
    Anchor(Anchor),
    ServiceOffer(ServiceOffer),
    ServiceRequest(ServiceRequest),
    TimeExchange(TimeExchange),
    ExchangeProposal(ExchangeProposal),
    ExchangeAcceptance(ExchangeAcceptance),
    TimeCredit(TimeCredit),
}

#[hdk_link_types]
pub enum LinkTypes {
    /// Agent to their service offers
    AgentToOffer,
    /// Agent to their service requests
    AgentToRequest,
    /// Category anchor to offers in that category
    CategoryToOffer,
    /// Category anchor to requests in that category
    CategoryToRequest,
    /// All active offers anchor
    AllActiveOffers,
    /// All open requests anchor
    AllOpenRequests,
    /// Agent to their completed exchanges
    AgentToExchange,
    /// Agent to their time credit record
    AgentToCredit,
    /// Offer to exchanges that fulfilled it
    OfferToExchange,
    /// Request to exchanges that fulfilled it
    RequestToExchange,
    /// A proposal to its immutable party acceptance receipts
    ProposalToAcceptance,
}

/// Genesis self-check
#[hdk_extern]
pub fn genesis_self_check(_data: GenesisSelfCheckData) -> ExternResult<ValidateCallbackResult> {
    Ok(ValidateCallbackResult::Valid)
}

/// HDI 0.7 single validation callback using FlatOp pattern
#[hdk_extern]
pub fn validate(op: Op) -> ExternResult<ValidateCallbackResult> {
    match op.flattened::<EntryTypes, LinkTypes>()? {
        FlatOp::StoreEntry(store_entry) => match store_entry {
            OpEntry::CreateEntry { app_entry, action } => match app_entry {
                EntryTypes::Anchor(_) => Ok(ValidateCallbackResult::Valid),
                EntryTypes::ServiceOffer(offer) => validate_create_offer(action, offer),
                EntryTypes::ServiceRequest(request) => validate_create_request(action, request),
                EntryTypes::TimeExchange(exchange) => validate_create_exchange(action, exchange),
                EntryTypes::ExchangeProposal(proposal) => {
                    validate_create_exchange_proposal(action, proposal)
                }
                EntryTypes::ExchangeAcceptance(acceptance) => {
                    validate_create_exchange_acceptance(action, acceptance)
                }
                EntryTypes::TimeCredit(credit) => validate_create_credit(action, credit),
            },
            OpEntry::UpdateEntry {
                app_entry,
                action,
                original_action_hash,
                original_entry_hash: _,
            } => match app_entry {
                EntryTypes::Anchor(_) => Ok(ValidateCallbackResult::Valid),
                EntryTypes::ServiceOffer(_) => Ok(ValidateCallbackResult::Invalid(
                    "Service offers are immutable (re-post to change details)".into(),
                )),
                EntryTypes::ServiceRequest(_) => Ok(ValidateCallbackResult::Invalid(
                    "Service requests are immutable (re-post to change details)".into(),
                )),
                EntryTypes::TimeExchange(exchange) => {
                    validate_update_exchange(action, exchange, original_action_hash)
                }
                EntryTypes::ExchangeProposal(_) | EntryTypes::ExchangeAcceptance(_) => {
                    Ok(ValidateCallbackResult::Invalid(
                        "Exchange proposals and acceptance receipts are immutable".into(),
                    ))
                }
                EntryTypes::TimeCredit(credit) => {
                    validate_update_credit(action, credit, original_action_hash)
                }
            },
            _ => Ok(ValidateCallbackResult::Valid),
        },
        FlatOp::RegisterCreateLink {
            link_type,
            base_address,
            target_address,
            tag,
            action,
        } => match link_type {
            LinkTypes::AgentToOffer => validate_offer_index_link(
                OfferIndexRule::Agent,
                base_address,
                target_address,
                tag,
                action,
            ),
            LinkTypes::CategoryToOffer => validate_offer_index_link(
                OfferIndexRule::Category,
                base_address,
                target_address,
                tag,
                action,
            ),
            LinkTypes::AllActiveOffers => validate_offer_index_link(
                OfferIndexRule::Active,
                base_address,
                target_address,
                tag,
                action,
            ),
            LinkTypes::AgentToRequest => validate_request_index_link(
                RequestIndexRule::Agent,
                base_address,
                target_address,
                tag,
                action,
            ),
            LinkTypes::CategoryToRequest => validate_request_index_link(
                RequestIndexRule::Category,
                base_address,
                target_address,
                tag,
                action,
            ),
            LinkTypes::AllOpenRequests => validate_request_index_link(
                RequestIndexRule::Open,
                base_address,
                target_address,
                tag,
                action,
            ),
            LinkTypes::AgentToExchange => validate_exchange_index_link(
                ExchangeIndexRule::Agent,
                base_address,
                target_address,
                tag,
                action,
            ),
            LinkTypes::OfferToExchange => validate_exchange_index_link(
                ExchangeIndexRule::Offer,
                base_address,
                target_address,
                tag,
                action,
            ),
            LinkTypes::RequestToExchange => validate_exchange_index_link(
                ExchangeIndexRule::Request,
                base_address,
                target_address,
                tag,
                action,
            ),
            LinkTypes::AgentToCredit => {
                validate_credit_index_link(base_address, target_address, tag)
            }
            LinkTypes::ProposalToAcceptance => {
                validate_proposal_acceptance_link(base_address, target_address, tag, action)
            }
        },
        FlatOp::RegisterDeleteLink { action, .. } => {
            let original_action = must_get_action(action.link_add_address.clone())?;
            Ok(check_link_author_match(
                original_action.action().author(),
                &action.author,
            ))
        }
        FlatOp::StoreRecord(_) => Ok(ValidateCallbackResult::Valid),
        FlatOp::RegisterAgentActivity(_) => Ok(ValidateCallbackResult::Valid),
        FlatOp::RegisterUpdate(update) => {
            let action = match &update {
                OpUpdate::Entry { action, .. }
                | OpUpdate::PrivateEntry { action, .. }
                | OpUpdate::Agent { action, .. }
                | OpUpdate::CapClaim { action, .. }
                | OpUpdate::CapGrant { action, .. } => action,
            };
            let original = must_get_action(action.original_action_address.clone())?;
            Ok(check_author_match(
                original.action().author(),
                &action.author,
                "update",
            ))
        }
        FlatOp::RegisterDelete(OpDelete { action, .. }) => {
            let original = must_get_action(action.deletes_address.clone())?;
            Ok(check_author_match(
                original.action().author(),
                &action.author,
                "delete",
            ))
        }
    }
}

/// Acceptance links are merely an index; integrity still proves the target
/// receipt references this exact proposal and was authored by that party.
fn validate_proposal_acceptance_link(
    base_address: AnyLinkableHash,
    target_address: AnyLinkableHash,
    tag: LinkTag,
    action: CreateLink,
) -> ExternResult<ValidateCallbackResult> {
    if tag.0.len() > 256 {
        return Ok(ValidateCallbackResult::Invalid(
            "ProposalToAcceptance tag too long (max 256 bytes)".into(),
        ));
    }
    let proposal_hash = match base_address.into_action_hash() {
        Some(hash) => hash,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "ProposalToAcceptance base must be a proposal ActionHash".into(),
            ));
        }
    };
    let acceptance_hash = match target_address.into_action_hash() {
        Some(hash) => hash,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "ProposalToAcceptance target must be an acceptance ActionHash".into(),
            ));
        }
    };
    let acceptance_record = must_get_valid_record(acceptance_hash)?;
    let acceptance: ExchangeAcceptance = match acceptance_record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(acceptance) => acceptance,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "ProposalToAcceptance target must be ExchangeAcceptance".into(),
            ));
        }
    };
    Ok(validate_proposal_acceptance_link_fields(
        &proposal_hash,
        &acceptance,
        &action.author,
    ))
}

fn validate_proposal_acceptance_link_fields(
    proposal_hash: &ActionHash,
    acceptance: &ExchangeAcceptance,
    link_author: &AgentPubKey,
) -> ValidateCallbackResult {
    if acceptance.proposal_hash != *proposal_hash {
        return ValidateCallbackResult::Invalid(
            "ProposalToAcceptance base must equal acceptance.proposal_hash".into(),
        );
    }
    if *link_author != acceptance.party {
        return ValidateCallbackResult::Invalid(
            "ProposalToAcceptance link author must match accepting party".into(),
        );
    }
    ValidateCallbackResult::Valid
}

#[derive(Clone, Copy)]
enum ExchangeIndexRule {
    Agent,
    Offer,
    Request,
}

fn validate_exchange_link_fields(
    label: &str,
    supplied_base: &AnyLinkableHash,
    expected_bases: &[AnyLinkableHash],
    link_author: &AgentPubKey,
    provider: &AgentPubKey,
    recipient: &AgentPubKey,
) -> ValidateCallbackResult {
    if !expected_bases
        .iter()
        .any(|expected| expected == supplied_base)
    {
        return ValidateCallbackResult::Invalid(format!(
            "{label} link base does not match the TimeExchange relationship"
        ));
    }
    if link_author != provider && link_author != recipient {
        return ValidateCallbackResult::Invalid(format!(
            "{label} link author must be the exchange provider or recipient"
        ));
    }
    ValidateCallbackResult::Valid
}

/// Bind exchange-history links to the immutable TimeExchange target.
/// The action author may be either party because complete_exchange creates
/// history links for both parties in one coordinator operation.
fn validate_exchange_index_link(
    rule: ExchangeIndexRule,
    base_address: AnyLinkableHash,
    target_address: AnyLinkableHash,
    tag: LinkTag,
    action: CreateLink,
) -> ExternResult<ValidateCallbackResult> {
    let label = match rule {
        ExchangeIndexRule::Agent => "AgentToExchange",
        ExchangeIndexRule::Offer => "OfferToExchange",
        ExchangeIndexRule::Request => "RequestToExchange",
    };
    if tag.0.len() > 256 {
        return Ok(ValidateCallbackResult::Invalid(format!(
            "{label} link tag too long (max 256 bytes)"
        )));
    }
    let target_hash = match target_address.into_action_hash() {
        Some(hash) => hash,
        None => {
            return Ok(ValidateCallbackResult::Invalid(format!(
                "{label} target must be an ActionHash"
            )));
        }
    };
    let record = must_get_valid_record(target_hash)?;
    let exchange: TimeExchange = match record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(exchange) => exchange,
        None => {
            return Ok(ValidateCallbackResult::Invalid(format!(
                "{label} target is not a TimeExchange"
            )));
        }
    };

    let expected_anchors = match rule {
        ExchangeIndexRule::Agent => vec![
            format!("agent_exchanges:{}", exchange.provider),
            format!("agent_exchanges:{}", exchange.recipient),
        ],
        ExchangeIndexRule::Offer => vec![format!("offer_exchanges:{}", exchange.offer_id)],
        ExchangeIndexRule::Request => vec![format!("request_exchanges:{}", exchange.request_id)],
    };
    let mut expected_bases = Vec::with_capacity(expected_anchors.len());
    for key in expected_anchors {
        let hash = hash_entry(&EntryTypes::Anchor(Anchor(key)))?;
        let base: AnyLinkableHash = hash.into();
        expected_bases.push(base);
    }

    Ok(validate_exchange_link_fields(
        label,
        &base_address,
        &expected_bases,
        &action.author,
        &exchange.provider,
        &exchange.recipient,
    ))
}

fn validate_credit_index_fields(
    supplied_base: &AnyLinkableHash,
    expected_base: &AnyLinkableHash,
) -> ValidateCallbackResult {
    if supplied_base != expected_base {
        return ValidateCallbackResult::Invalid(
            "AgentToCredit link base does not match the TimeCredit agent".into(),
        );
    }
    ValidateCallbackResult::Valid
}

/// A credit link may be created by the other party while complete_exchange
/// initializes or updates both accounts. Bind the target to its own account
/// anchor; do not incorrectly require the link author to equal the account owner.
fn validate_credit_index_link(
    base_address: AnyLinkableHash,
    target_address: AnyLinkableHash,
    tag: LinkTag,
) -> ExternResult<ValidateCallbackResult> {
    if tag.0.len() > 256 {
        return Ok(ValidateCallbackResult::Invalid(
            "AgentToCredit link tag too long (max 256 bytes)".into(),
        ));
    }
    let target_hash = match target_address.into_action_hash() {
        Some(hash) => hash,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "AgentToCredit target must be an ActionHash".into(),
            ));
        }
    };
    let record = must_get_valid_record(target_hash)?;
    let credit: TimeCredit = match record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(credit) => credit,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "AgentToCredit target is not a TimeCredit".into(),
            ));
        }
    };
    let anchor = format!("agent_credit:{}", credit.agent);
    let expected_hash = hash_entry(&EntryTypes::Anchor(Anchor(anchor)))?;
    let expected_base: AnyLinkableHash = expected_hash.into();
    Ok(validate_credit_index_fields(&base_address, &expected_base))
}

#[derive(Clone, Copy)]
enum OfferIndexRule {
    Agent,
    Category,
    Active,
}

#[derive(Clone, Copy)]
enum RequestIndexRule {
    Agent,
    Category,
    Open,
}

/// Validate both index provenance and target semantics. Link actions are not
/// trusted merely because their tag is small: any agent can publish a link
/// unless the base, target owner and lifecycle flag are checked.
fn validate_listing_link_fields(
    label: &str,
    supplied_base: &AnyLinkableHash,
    expected_base: &AnyLinkableHash,
    link_author: &AgentPubKey,
    listing_owner: &AgentPubKey,
    require_visible: bool,
    listing_visible: bool,
) -> ValidateCallbackResult {
    if supplied_base != expected_base {
        return ValidateCallbackResult::Invalid(format!(
            "{label} link base does not match the target listing"
        ));
    }
    if link_author != listing_owner {
        return ValidateCallbackResult::Invalid(format!(
            "{label} link author must match the listing owner"
        ));
    }
    if require_visible && !listing_visible {
        return ValidateCallbackResult::Invalid(format!(
            "{label} index cannot contain an inactive or closed listing"
        ));
    }
    ValidateCallbackResult::Valid
}

fn validate_offer_index_link(
    rule: OfferIndexRule,
    base_address: AnyLinkableHash,
    target_address: AnyLinkableHash,
    tag: LinkTag,
    action: CreateLink,
) -> ExternResult<ValidateCallbackResult> {
    let (label, max_tag_bytes) = match rule {
        OfferIndexRule::Agent => ("AgentToOffer", 256),
        OfferIndexRule::Category => ("CategoryToOffer", 512),
        OfferIndexRule::Active => ("AllActiveOffers", 256),
    };
    if tag.0.len() > max_tag_bytes {
        return Ok(ValidateCallbackResult::Invalid(format!(
            "{label} link tag too long (max {max_tag_bytes} bytes)"
        )));
    }
    let target_hash = match target_address.into_action_hash() {
        Some(hash) => hash,
        None => {
            return Ok(ValidateCallbackResult::Invalid(format!(
                "{label} target must be an ActionHash"
            )));
        }
    };
    let record = must_get_valid_record(target_hash)?;
    let offer: ServiceOffer = match record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(offer) => offer,
        None => {
            return Ok(ValidateCallbackResult::Invalid(format!(
                "{label} target is not a ServiceOffer"
            )));
        }
    };

    let (anchor, require_active) = match rule {
        OfferIndexRule::Agent => (format!("agent_offers:{}", offer.provider), false),
        OfferIndexRule::Category => (format!("cat_offers:{}", offer.category.anchor_key()), false),
        OfferIndexRule::Active => ("all_active_offers".to_string(), true),
    };
    let expected_hash = hash_entry(&EntryTypes::Anchor(Anchor(anchor)))?;
    let expected_base: AnyLinkableHash = expected_hash.into();
    Ok(validate_listing_link_fields(
        label,
        &base_address,
        &expected_base,
        &action.author,
        &offer.provider,
        require_active,
        offer.active,
    ))
}

fn validate_request_index_link(
    rule: RequestIndexRule,
    base_address: AnyLinkableHash,
    target_address: AnyLinkableHash,
    tag: LinkTag,
    action: CreateLink,
) -> ExternResult<ValidateCallbackResult> {
    let (label, max_tag_bytes) = match rule {
        RequestIndexRule::Agent => ("AgentToRequest", 256),
        RequestIndexRule::Category => ("CategoryToRequest", 512),
        RequestIndexRule::Open => ("AllOpenRequests", 256),
    };
    if tag.0.len() > max_tag_bytes {
        return Ok(ValidateCallbackResult::Invalid(format!(
            "{label} link tag too long (max {max_tag_bytes} bytes)"
        )));
    }
    let target_hash = match target_address.into_action_hash() {
        Some(hash) => hash,
        None => {
            return Ok(ValidateCallbackResult::Invalid(format!(
                "{label} target must be an ActionHash"
            )));
        }
    };
    let record = must_get_valid_record(target_hash)?;
    let request: ServiceRequest = match record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(request) => request,
        None => {
            return Ok(ValidateCallbackResult::Invalid(format!(
                "{label} target is not a ServiceRequest"
            )));
        }
    };

    let (anchor, require_open) = match rule {
        RequestIndexRule::Agent => (format!("agent_requests:{}", request.requester), false),
        RequestIndexRule::Category => (
            format!("cat_requests:{}", request.category.anchor_key()),
            false,
        ),
        RequestIndexRule::Open => ("all_open_requests".to_string(), true),
    };
    let expected_hash = hash_entry(&EntryTypes::Anchor(Anchor(anchor)))?;
    let expected_base: AnyLinkableHash = expected_hash.into();
    Ok(validate_listing_link_fields(
        label,
        &base_address,
        &expected_base,
        &action.author,
        &request.requester,
        require_open,
        request.open,
    ))
}

fn validate_service_category_other(category: &ServiceCategory) -> Result<(), String> {
    if let ServiceCategory::Other(s) = category {
        if s.trim().is_empty() {
            return Err("Custom service category label cannot be empty".to_string());
        }
        if s.len() > 128 {
            return Err(
                "Custom service category label must be 128 characters or fewer".to_string(),
            );
        }
    }
    Ok(())
}

fn validate_create_offer(
    action: Create,
    offer: ServiceOffer,
) -> ExternResult<ValidateCallbackResult> {
    if offer.provider != action.author {
        return Ok(ValidateCallbackResult::Invalid(
            "Service offer provider must match the committing agent".into(),
        ));
    }
    if offer.title.trim().is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "Offer title cannot be empty".into(),
        ));
    }
    if offer.title.len() > 256 {
        return Ok(ValidateCallbackResult::Invalid(
            "Offer title must be 256 characters or fewer".into(),
        ));
    }
    if offer.description.trim().is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "Offer description cannot be empty".into(),
        ));
    }
    if offer.description.len() > 4096 {
        return Ok(ValidateCallbackResult::Invalid(
            "Offer description must be 4096 characters or fewer".into(),
        ));
    }
    if !offer.hours_available.is_finite() {
        return Ok(ValidateCallbackResult::Invalid(
            "Hours available must be a finite number".into(),
        ));
    }
    if offer.hours_available <= 0.0 {
        return Ok(ValidateCallbackResult::Invalid(
            "Hours available must be positive".into(),
        ));
    }
    if offer.hours_available > 168.0 {
        return Ok(ValidateCallbackResult::Invalid(
            "Hours available cannot exceed 168 per week".into(),
        ));
    }
    if offer.location.trim().is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "Location cannot be empty".into(),
        ));
    }
    if offer.location.len() > 512 {
        return Ok(ValidateCallbackResult::Invalid(
            "Location must be 512 characters or fewer".into(),
        ));
    }
    if offer.availability.len() > 512 {
        return Ok(ValidateCallbackResult::Invalid(
            "Availability must be 512 characters or fewer".into(),
        ));
    }
    if offer.skills_required.len() > 20 {
        return Ok(ValidateCallbackResult::Invalid(
            "Cannot list more than 20 skills".into(),
        ));
    }
    for skill in &offer.skills_required {
        if skill.trim().is_empty() {
            return Ok(ValidateCallbackResult::Invalid(
                "Skill name cannot be empty".into(),
            ));
        }
        if skill.len() > 128 {
            return Ok(ValidateCallbackResult::Invalid(
                "Each skill must be 128 characters or fewer".into(),
            ));
        }
    }
    if let Err(msg) = validate_service_category_other(&offer.category) {
        return Ok(ValidateCallbackResult::Invalid(msg));
    }
    Ok(ValidateCallbackResult::Valid)
}

fn validate_create_request(
    action: Create,
    request: ServiceRequest,
) -> ExternResult<ValidateCallbackResult> {
    if request.requester != action.author {
        return Ok(ValidateCallbackResult::Invalid(
            "Service request requester must match the committing agent".into(),
        ));
    }
    if request.title.trim().is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "Request title cannot be empty".into(),
        ));
    }
    if request.title.len() > 256 {
        return Ok(ValidateCallbackResult::Invalid(
            "Request title must be 256 characters or fewer".into(),
        ));
    }
    if request.description.trim().is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "Request description cannot be empty".into(),
        ));
    }
    if request.description.len() > 4096 {
        return Ok(ValidateCallbackResult::Invalid(
            "Request description must be 4096 characters or fewer".into(),
        ));
    }
    if !request.hours_needed.is_finite() {
        return Ok(ValidateCallbackResult::Invalid(
            "Hours needed must be a finite number".into(),
        ));
    }
    if request.hours_needed <= 0.0 {
        return Ok(ValidateCallbackResult::Invalid(
            "Hours needed must be positive".into(),
        ));
    }
    if request.hours_needed > 168.0 {
        return Ok(ValidateCallbackResult::Invalid(
            "Hours needed cannot exceed 168".into(),
        ));
    }
    if request.location.trim().is_empty() {
        return Ok(ValidateCallbackResult::Invalid(
            "Location cannot be empty".into(),
        ));
    }
    if request.location.len() > 512 {
        return Ok(ValidateCallbackResult::Invalid(
            "Location must be 512 characters or fewer".into(),
        ));
    }
    if request.preferred_schedule.len() > 512 {
        return Ok(ValidateCallbackResult::Invalid(
            "Preferred schedule must be 512 characters or fewer".into(),
        ));
    }
    if let Err(msg) = validate_service_category_other(&request.category) {
        return Ok(ValidateCallbackResult::Invalid(msg));
    }
    Ok(ValidateCallbackResult::Valid)
}

/// Validate a proposal against both immutable listings. Its own ActionHash
/// becomes the digest that each party must accept.
fn validate_create_exchange_proposal(
    action: Create,
    proposal: ExchangeProposal,
) -> ExternResult<ValidateCallbackResult> {
    let fields = validate_exchange_proposal_fields(&action.author, &proposal, action.timestamp);
    if fields != ValidateCallbackResult::Valid {
        return Ok(fields);
    }

    let offer_record = must_get_valid_record(proposal.offer_id.clone())?;
    let offer: ServiceOffer = match offer_record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(offer) => offer,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "ExchangeProposal offer_id must reference a ServiceOffer".into(),
            ));
        }
    };

    let request_record = must_get_valid_record(proposal.request_id.clone())?;
    let request: ServiceRequest = match request_record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(request) => request,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "ExchangeProposal request_id must reference a ServiceRequest".into(),
            ));
        }
    };

    Ok(validate_exchange_proposal_listing_binding(
        &proposal, &offer, &request,
    ))
}

/// Pure field rules for an immutable proposal.
fn validate_exchange_proposal_fields(
    author: &AgentPubKey,
    proposal: &ExchangeProposal,
    action_timestamp: Timestamp,
) -> ValidateCallbackResult {
    if author != &proposal.provider && author != &proposal.recipient {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal must be authored by one of its two parties".into(),
        );
    }
    if proposal.provider == proposal.recipient {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal provider and recipient must differ".into(),
        );
    }
    if !proposal.hours.is_finite() || proposal.hours <= 0.0 || proposal.hours > 168.0 {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal hours must be finite, positive and at most 168".into(),
        );
    }
    if proposal.service_start >= proposal.service_end {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal service_start must precede service_end".into(),
        );
    }
    if proposal.expires_at <= action_timestamp {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal must expire after its creation action".into(),
        );
    }
    if proposal.expires_at > proposal.service_start {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal must expire no later than service_start".into(),
        );
    }
    if proposal.terms_digest.len() != 32 {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal terms_digest must contain exactly 32 bytes".into(),
        );
    }
    if let Err(msg) = validate_service_category_other(&proposal.category) {
        return ValidateCallbackResult::Invalid(msg);
    }
    ValidateCallbackResult::Valid
}

/// A proposal is a two-sided offer only when its terms match both listings.
fn validate_exchange_proposal_listing_binding(
    proposal: &ExchangeProposal,
    offer: &ServiceOffer,
    request: &ServiceRequest,
) -> ValidateCallbackResult {
    if proposal.provider != offer.provider {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal provider must match ServiceOffer provider".into(),
        );
    }
    if proposal.recipient != request.requester {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal recipient must match ServiceRequest requester".into(),
        );
    }
    if proposal.category != offer.category || proposal.category != request.category {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal category must match both referenced listings".into(),
        );
    }
    if !offer.active {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal cannot reference an inactive ServiceOffer".into(),
        );
    }
    if !request.open {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal cannot reference a closed ServiceRequest".into(),
        );
    }
    if proposal.hours > offer.hours_available {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal hours cannot exceed ServiceOffer capacity".into(),
        );
    }
    if proposal.hours > request.hours_needed {
        return ValidateCallbackResult::Invalid(
            "ExchangeProposal hours cannot exceed ServiceRequest scope".into(),
        );
    }
    ValidateCallbackResult::Valid
}

/// Each acceptance is authored by the participant named in the receipt and
/// references one immutable proposal. Silence is not acceptance.
fn validate_create_exchange_acceptance(
    action: Create,
    acceptance: ExchangeAcceptance,
) -> ExternResult<ValidateCallbackResult> {
    if action.author != acceptance.party {
        return Ok(ValidateCallbackResult::Invalid(
            "ExchangeAcceptance author must match its party".into(),
        ));
    }
    let proposal_record = must_get_valid_record(acceptance.proposal_hash.clone())?;
    let proposal: ExchangeProposal = match proposal_record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(proposal) => proposal,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "ExchangeAcceptance proposal_hash must reference an ExchangeProposal".into(),
            ));
        }
    };
    Ok(validate_exchange_acceptance_fields(
        &acceptance,
        &proposal,
        action.timestamp,
    ))
}

/// Pure party/proposal/expiry binding for an acceptance receipt.
fn validate_exchange_acceptance_fields(
    acceptance: &ExchangeAcceptance,
    proposal: &ExchangeProposal,
    action_timestamp: Timestamp,
) -> ValidateCallbackResult {
    if acceptance.party != proposal.provider && acceptance.party != proposal.recipient {
        return ValidateCallbackResult::Invalid(
            "ExchangeAcceptance party must be a proposal participant".into(),
        );
    }
    if action_timestamp > proposal.expires_at {
        return ValidateCallbackResult::Invalid(
            "ExchangeAcceptance cannot be created after proposal expiry".into(),
        );
    }
    if action_timestamp >= proposal.service_start {
        return ValidateCallbackResult::Invalid(
            "ExchangeAcceptance must precede the service window".into(),
        );
    }
    ValidateCallbackResult::Valid
}

/// Validate that the exchange references real, correctly-owned listings.
/// Missing dependencies defer validation; wrong entry types and inconsistent
/// listing relationships are rejected.
fn validate_create_exchange(
    action: Create,
    exchange: TimeExchange,
) -> ExternResult<ValidateCallbackResult> {
    let fields_result = validate_create_exchange_fields(action.clone(), exchange.clone())?;
    if fields_result != ValidateCallbackResult::Valid {
        return Ok(fields_result);
    }
    let time_result = validate_exchange_action_time(&exchange, action.timestamp);
    if time_result != ValidateCallbackResult::Valid {
        return Ok(time_result);
    }

    let offer_record = must_get_valid_record(exchange.offer_id.clone())?;
    let offer: ServiceOffer = match offer_record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(offer) => offer,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "TimeExchange offer_id must reference a ServiceOffer".into(),
            ));
        }
    };

    let request_record = must_get_valid_record(exchange.request_id.clone())?;
    let request: ServiceRequest = match request_record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(WasmErrorInner::Guest(e.to_string())))?
    {
        Some(request) => request,
        None => {
            return Ok(ValidateCallbackResult::Invalid(
                "TimeExchange request_id must reference a ServiceRequest".into(),
            ));
        }
    };

    Ok(validate_exchange_listing_binding(
        &exchange, &offer, &request,
    ))
}

/// A caller cannot claim that a completed service happened in the future
/// relative to the Holochain action that records it.
fn validate_exchange_action_time(
    exchange: &TimeExchange,
    action_timestamp: Timestamp,
) -> ValidateCallbackResult {
    if exchange.completed_at > action_timestamp {
        return ValidateCallbackResult::Invalid(
            "TimeExchange completion cannot be later than its creation action".into(),
        );
    }
    ValidateCallbackResult::Valid
}

/// Pure cross-record invariants for an exchange and its immutable listings.
/// This is unit-tested independently of HDI dependency lookup.
fn validate_exchange_listing_binding(
    exchange: &TimeExchange,
    offer: &ServiceOffer,
    request: &ServiceRequest,
) -> ValidateCallbackResult {
    if exchange.provider != offer.provider {
        return ValidateCallbackResult::Invalid(
            "TimeExchange provider must match ServiceOffer provider".into(),
        );
    }
    if exchange.recipient != request.requester {
        return ValidateCallbackResult::Invalid(
            "TimeExchange recipient must match ServiceRequest requester".into(),
        );
    }
    if exchange.category != offer.category || exchange.category != request.category {
        return ValidateCallbackResult::Invalid(
            "TimeExchange category must match both referenced listings".into(),
        );
    }
    if !offer.active {
        return ValidateCallbackResult::Invalid(
            "TimeExchange cannot reference an inactive ServiceOffer".into(),
        );
    }
    if !request.open {
        return ValidateCallbackResult::Invalid(
            "TimeExchange cannot reference a closed ServiceRequest".into(),
        );
    }
    if exchange.hours > offer.hours_available {
        return ValidateCallbackResult::Invalid(
            "TimeExchange hours cannot exceed ServiceOffer capacity".into(),
        );
    }
    if exchange.hours > request.hours_needed {
        return ValidateCallbackResult::Invalid(
            "TimeExchange hours cannot exceed ServiceRequest scope".into(),
        );
    }
    if exchange.completed_at < offer.created_at || exchange.completed_at < request.created_at {
        return ValidateCallbackResult::Invalid(
            "TimeExchange completion cannot predate either referenced listing".into(),
        );
    }
    ValidateCallbackResult::Valid
}

fn validate_create_exchange_fields(
    action: Create,
    exchange: TimeExchange,
) -> ExternResult<ValidateCallbackResult> {
    if exchange.provider != action.author && exchange.recipient != action.author {
        return Ok(ValidateCallbackResult::Invalid(
            "Exchange must be committed by the provider or recipient".into(),
        ));
    }
    if exchange.rating_provider.is_some() || exchange.rating_recipient.is_some() {
        return Ok(ValidateCallbackResult::Invalid(
            "New exchanges cannot have ratings set".into(),
        ));
    }
    if !exchange.hours.is_finite() {
        return Ok(ValidateCallbackResult::Invalid(
            "Hours must be a finite number".into(),
        ));
    }
    if exchange.hours <= 0.0 {
        return Ok(ValidateCallbackResult::Invalid(
            "Exchange hours must be positive".into(),
        ));
    }
    if exchange.hours > 168.0 {
        return Ok(ValidateCallbackResult::Invalid(
            "Exchange hours cannot exceed 168".into(),
        ));
    }
    if exchange.provider == exchange.recipient {
        return Ok(ValidateCallbackResult::Invalid(
            "Provider and recipient cannot be the same agent".into(),
        ));
    }
    if let Some(rating) = exchange.rating_provider {
        if !(1..=5).contains(&rating) {
            return Ok(ValidateCallbackResult::Invalid(
                "Provider rating must be 1-5".into(),
            ));
        }
    }
    if let Some(rating) = exchange.rating_recipient {
        if !(1..=5).contains(&rating) {
            return Ok(ValidateCallbackResult::Invalid(
                "Recipient rating must be 1-5".into(),
            ));
        }
    }
    if exchange.notes.len() > 4096 {
        return Ok(ValidateCallbackResult::Invalid(
            "Notes must be 4096 characters or fewer".into(),
        ));
    }
    if let Err(msg) = validate_service_category_other(&exchange.category) {
        return Ok(ValidateCallbackResult::Invalid(msg));
    }
    Ok(ValidateCallbackResult::Valid)
}

fn validate_create_credit(
    _action: Create,
    credit: TimeCredit,
) -> ExternResult<ValidateCallbackResult> {
    if !credit.balance.is_finite() {
        return Ok(ValidateCallbackResult::Invalid(
            "Balance must be a finite number".into(),
        ));
    }
    if !credit.total_earned.is_finite() {
        return Ok(ValidateCallbackResult::Invalid(
            "Total earned must be a finite number".into(),
        ));
    }
    if credit.total_earned < 0.0 {
        return Ok(ValidateCallbackResult::Invalid(
            "Total earned cannot be negative".into(),
        ));
    }
    if !credit.total_spent.is_finite() {
        return Ok(ValidateCallbackResult::Invalid(
            "Total spent must be a finite number".into(),
        ));
    }
    if credit.total_spent < 0.0 {
        return Ok(ValidateCallbackResult::Invalid(
            "Total spent cannot be negative".into(),
        ));
    }
    // The coordinator's get_or_create_credit only ever creates a fresh
    // record with a one-time 5.0-hour starter bonus and zero history.
    if credit.total_earned != 0.0 || credit.total_spent != 0.0 || credit.balance != 5.0 {
        return Ok(ValidateCallbackResult::Invalid(
            "New credit records must start at the 5.0-hour starter balance with zero history"
                .into(),
        ));
    }
    Ok(ValidateCallbackResult::Valid)
}

/// Pure logic for a `TimeExchange` update, factored out of
/// [`validate_update_exchange`] so it can be unit-tested without a live HDI
/// (`must_get_valid_record` has no test mock in this codebase). The
/// coordinator's `rate_exchange` lets the provider set `rating_provider` or
/// the recipient set `rating_recipient` -- nothing else may change.
fn validate_exchange_transition(
    original: &TimeExchange,
    exchange: &TimeExchange,
    author: &AgentPubKey,
) -> ValidateCallbackResult {
    if let Some(rating) = exchange.rating_provider
        && !(1..=5).contains(&rating)
    {
        return ValidateCallbackResult::Invalid("Provider rating must be 1-5".into());
    }
    if let Some(rating) = exchange.rating_recipient
        && !(1..=5).contains(&rating)
    {
        return ValidateCallbackResult::Invalid("Recipient rating must be 1-5".into());
    }
    if exchange.offer_id != original.offer_id
        || exchange.request_id != original.request_id
        || exchange.provider != original.provider
        || exchange.recipient != original.recipient
        || exchange.hours != original.hours
        || exchange.category != original.category
        || exchange.completed_at != original.completed_at
        || exchange.notes != original.notes
    {
        return ValidateCallbackResult::Invalid(
            "Only rating_provider/rating_recipient can change on an exchange update".into(),
        );
    }
    if *author == exchange.provider {
        if exchange.rating_recipient != original.rating_recipient {
            return ValidateCallbackResult::Invalid(
                "Only the provider's own rating can be set by the provider".into(),
            );
        }
    } else if *author == exchange.recipient {
        if exchange.rating_provider != original.rating_provider {
            return ValidateCallbackResult::Invalid(
                "Only the recipient's own rating can be set by the recipient".into(),
            );
        }
    } else {
        return ValidateCallbackResult::Invalid(
            "Only the provider or recipient can rate an exchange".into(),
        );
    }
    ValidateCallbackResult::Valid
}

fn validate_update_exchange(
    action: Update,
    exchange: TimeExchange,
    original_action_hash: ActionHash,
) -> ExternResult<ValidateCallbackResult> {
    let original_record = must_get_valid_record(original_action_hash)?;
    let original: TimeExchange = original_record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(e))?
        .ok_or(wasm_error!(WasmErrorInner::Guest(
            "Original TimeExchange entry not found".to_string()
        )))?;
    Ok(validate_exchange_transition(
        &original,
        &exchange,
        &action.author,
    ))
}

/// Pure logic for a `TimeCredit` update, factored out of
/// [`validate_update_credit`] so it can be unit-tested without a live HDI.
/// No author requirement: TimeCredit legitimately gets updated by whichever
/// of the two exchange participants called `complete_exchange` (already
/// restricted to the provider or recipient at `validate_create_exchange`).
/// Content integrity is enforced instead.
fn validate_credit_transition(
    original: &TimeCredit,
    credit: &TimeCredit,
) -> ValidateCallbackResult {
    if credit.total_earned < 0.0 || credit.total_spent < 0.0 {
        return ValidateCallbackResult::Invalid("Total earned/spent cannot be negative".into());
    }
    if credit.agent != original.agent {
        return ValidateCallbackResult::Invalid("Credit agent cannot be changed".into());
    }
    if credit.updated_at <= original.updated_at {
        return ValidateCallbackResult::Invalid("Credit updated_at must advance".into());
    }
    if credit.total_earned < original.total_earned || credit.total_spent < original.total_spent {
        return ValidateCallbackResult::Invalid(
            "Credit total_earned/total_spent cannot decrease".into(),
        );
    }
    let original_offset = original.balance - original.total_earned + original.total_spent;
    let new_offset = credit.balance - credit.total_earned + credit.total_spent;
    if (new_offset - original_offset).abs() > f64::EPSILON {
        return ValidateCallbackResult::Invalid(
            "Credit balance must move in lockstep with total_earned/total_spent".into(),
        );
    }
    ValidateCallbackResult::Valid
}

fn validate_update_credit(
    _action: Update,
    credit: TimeCredit,
    original_action_hash: ActionHash,
) -> ExternResult<ValidateCallbackResult> {
    let original_record = must_get_valid_record(original_action_hash)?;
    let original: TimeCredit = original_record
        .entry()
        .to_app_option()
        .map_err(|e| wasm_error!(e))?
        .ok_or(wasm_error!(WasmErrorInner::Guest(
            "Original TimeCredit entry not found".to_string()
        )))?;
    Ok(validate_credit_transition(&original, &credit))
}

#[cfg(test)]
mod tests {
    use super::*;

    // ── Helpers ──────────────────────────────────────────────────────────

    fn fake_create() -> Create {
        Create {
            author: agent_a(),
            timestamp: Timestamp::from_micros(0),
            action_seq: 0,
            prev_action: ActionHash::from_raw_36(vec![0u8; 36]),
            entry_type: EntryType::App(AppEntryDef::new(
                EntryDefIndex(0),
                ZomeIndex(0),
                EntryVisibility::Public,
            )),
            entry_hash: EntryHash::from_raw_36(vec![0u8; 36]),
            weight: EntryRateWeight::default(),
        }
    }

    fn agent_a() -> AgentPubKey {
        AgentPubKey::from_raw_36(vec![1u8; 36])
    }

    fn agent_b() -> AgentPubKey {
        AgentPubKey::from_raw_36(vec![2u8; 36])
    }

    fn fake_action_hash() -> ActionHash {
        ActionHash::from_raw_36(vec![0u8; 36])
    }

    fn fake_action_hash_b() -> ActionHash {
        ActionHash::from_raw_36(vec![10u8; 36])
    }

    fn valid_offer() -> ServiceOffer {
        ServiceOffer {
            provider: agent_a(),
            category: ServiceCategory::Childcare,
            title: "Babysitting".to_string(),
            description: "I can watch your kids.".to_string(),
            hours_available: 10.0,
            availability: "Weekday mornings".to_string(),
            location: "Downtown".to_string(),
            skills_required: vec!["CPR certified".to_string()],
            active: true,
            created_at: Timestamp::from_micros(0),
            updated_at: Timestamp::from_micros(0),
        }
    }

    fn valid_request() -> ServiceRequest {
        ServiceRequest {
            requester: agent_a(),
            category: ServiceCategory::Eldercare,
            title: "Need help with grandma".to_string(),
            description: "Looking for afternoon companionship.".to_string(),
            hours_needed: 4.0,
            preferred_schedule: "Afternoons".to_string(),
            location: "East side".to_string(),
            urgency: UrgencyLevel::Medium,
            open: true,
            created_at: Timestamp::from_micros(0),
            updated_at: Timestamp::from_micros(0),
        }
    }

    fn valid_exchange() -> TimeExchange {
        // No ratings by default: this represents both the create-time shape
        // (ratings must be unset on create) and the "original" baseline for
        // update-transition tests (rate_exchange sets exactly one rating).
        TimeExchange {
            offer_id: ActionHash::from_raw_36(vec![10u8; 36]),
            request_id: ActionHash::from_raw_36(vec![11u8; 36]),
            provider: agent_a(),
            recipient: agent_b(),
            hours: 2.0,
            category: ServiceCategory::Tutoring,
            completed_at: Timestamp::from_micros(1000),
            rating_provider: None,
            rating_recipient: None,
            notes: "Great session".to_string(),
        }
    }

    fn valid_credit() -> TimeCredit {
        TimeCredit {
            agent: agent_a(),
            balance: 10.0,
            total_earned: 12.0,
            total_spent: 2.0,
            updated_at: Timestamp::from_micros(0),
        }
    }

    fn assert_valid(result: ExternResult<ValidateCallbackResult>) {
        match result {
            Ok(ValidateCallbackResult::Valid) => {}
            Ok(ValidateCallbackResult::Invalid(msg)) => {
                panic!("Expected Valid, got Invalid: {msg}")
            }
            other => panic!("Expected Valid, got {other:?}"),
        }
    }

    fn assert_invalid(result: ExternResult<ValidateCallbackResult>, expected_substr: &str) {
        match result {
            Ok(ValidateCallbackResult::Invalid(msg)) => {
                assert!(
                    msg.contains(expected_substr),
                    "Expected Invalid message containing '{expected_substr}', got: '{msg}'"
                );
            }
            Ok(ValidateCallbackResult::Valid) => {
                panic!("Expected Invalid containing '{expected_substr}', got Valid")
            }
            other => panic!("Expected Invalid, got {other:?}"),
        }
    }

    // ── Serde roundtrip tests ───────────────────────────────────────────

    #[test]
    fn serde_roundtrip_service_category() {
        let cats = vec![
            ServiceCategory::Childcare,
            ServiceCategory::Eldercare,
            ServiceCategory::PetCare,
            ServiceCategory::Cooking,
            ServiceCategory::Cleaning,
            ServiceCategory::Gardening,
            ServiceCategory::Tutoring,
            ServiceCategory::TechSupport,
            ServiceCategory::Transportation,
            ServiceCategory::Companionship,
            ServiceCategory::HealthSupport,
            ServiceCategory::HomeRepair,
            ServiceCategory::LegalAdvice,
            ServiceCategory::Counseling,
            ServiceCategory::ArtMusic,
            ServiceCategory::LanguageHelp,
            ServiceCategory::Administrative,
            ServiceCategory::Other("Custom Thing".to_string()),
        ];
        for cat in &cats {
            let json = serde_json::to_string(cat).unwrap();
            let back: ServiceCategory = serde_json::from_str(&json).unwrap();
            assert_eq!(&back, cat);
        }
    }

    #[test]
    fn serde_roundtrip_urgency_level() {
        let levels = vec![
            UrgencyLevel::Low,
            UrgencyLevel::Medium,
            UrgencyLevel::High,
            UrgencyLevel::Critical,
        ];
        for level in &levels {
            let json = serde_json::to_string(level).unwrap();
            let back: UrgencyLevel = serde_json::from_str(&json).unwrap();
            assert_eq!(&back, level);
        }
    }

    #[test]
    fn serde_roundtrip_service_offer() {
        let offer = valid_offer();
        let json = serde_json::to_string(&offer).unwrap();
        let back: ServiceOffer = serde_json::from_str(&json).unwrap();
        assert_eq!(back, offer);
    }

    #[test]
    fn serde_roundtrip_service_request() {
        let req = valid_request();
        let json = serde_json::to_string(&req).unwrap();
        let back: ServiceRequest = serde_json::from_str(&json).unwrap();
        assert_eq!(back, req);
    }

    #[test]
    fn serde_roundtrip_time_exchange() {
        let ex = valid_exchange();
        let json = serde_json::to_string(&ex).unwrap();
        let back: TimeExchange = serde_json::from_str(&json).unwrap();
        assert_eq!(back, ex);
    }

    #[test]
    fn serde_roundtrip_time_credit() {
        let credit = valid_credit();
        let json = serde_json::to_string(&credit).unwrap();
        let back: TimeCredit = serde_json::from_str(&json).unwrap();
        assert_eq!(back, credit);
    }

    // ── ServiceCategory::anchor_key tests ───────────────────────────────

    #[test]
    fn anchor_key_known_categories() {
        assert_eq!(ServiceCategory::Childcare.anchor_key(), "childcare");
        assert_eq!(ServiceCategory::Eldercare.anchor_key(), "eldercare");
        assert_eq!(ServiceCategory::PetCare.anchor_key(), "petcare");
        assert_eq!(ServiceCategory::Cooking.anchor_key(), "cooking");
        assert_eq!(ServiceCategory::Cleaning.anchor_key(), "cleaning");
        assert_eq!(ServiceCategory::Gardening.anchor_key(), "gardening");
        assert_eq!(ServiceCategory::Tutoring.anchor_key(), "tutoring");
        assert_eq!(ServiceCategory::TechSupport.anchor_key(), "techsupport");
        assert_eq!(
            ServiceCategory::Transportation.anchor_key(),
            "transportation"
        );
        assert_eq!(ServiceCategory::Companionship.anchor_key(), "companionship");
        assert_eq!(ServiceCategory::HealthSupport.anchor_key(), "healthsupport");
        assert_eq!(ServiceCategory::HomeRepair.anchor_key(), "homerepair");
        assert_eq!(ServiceCategory::LegalAdvice.anchor_key(), "legaladvice");
        assert_eq!(ServiceCategory::Counseling.anchor_key(), "counseling");
        assert_eq!(ServiceCategory::ArtMusic.anchor_key(), "artmusic");
        assert_eq!(ServiceCategory::LanguageHelp.anchor_key(), "languagehelp");
        assert_eq!(
            ServiceCategory::Administrative.anchor_key(),
            "administrative"
        );
    }

    #[test]
    fn anchor_key_other_lowercases_and_replaces_spaces() {
        let cat = ServiceCategory::Other("Dog Walking Service".to_string());
        assert_eq!(cat.anchor_key(), "other_dog_walking_service");
    }

    #[test]
    fn anchor_key_other_empty_string() {
        let cat = ServiceCategory::Other(String::new());
        assert_eq!(cat.anchor_key(), "other_");
    }

    // ── validate_create_offer tests ─────────────────────────────────────

    #[test]
    fn create_offer_valid() {
        assert_valid(validate_create_offer(fake_create(), valid_offer()));
    }

    #[test]
    fn create_offer_empty_title() {
        let mut o = valid_offer();
        o.title = String::new();
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Offer title cannot be empty",
        );
    }

    #[test]
    fn create_offer_title_too_long() {
        let mut o = valid_offer();
        o.title = "a".repeat(257);
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Offer title must be 256 characters or fewer",
        );
    }

    #[test]
    fn create_offer_title_at_boundary() {
        let mut o = valid_offer();
        o.title = "a".repeat(256);
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_empty_description() {
        let mut o = valid_offer();
        o.description = String::new();
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Offer description cannot be empty",
        );
    }

    #[test]
    fn create_offer_description_too_long() {
        let mut o = valid_offer();
        o.description = "b".repeat(4097);
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Offer description must be 4096 characters or fewer",
        );
    }

    #[test]
    fn create_offer_description_at_boundary() {
        let mut o = valid_offer();
        o.description = "b".repeat(4096);
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_zero_hours() {
        let mut o = valid_offer();
        o.hours_available = 0.0;
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Hours available must be positive",
        );
    }

    #[test]
    fn create_offer_negative_hours() {
        let mut o = valid_offer();
        o.hours_available = -1.0;
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Hours available must be positive",
        );
    }

    #[test]
    fn create_offer_hours_exceed_week() {
        let mut o = valid_offer();
        o.hours_available = 168.1;
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Hours available cannot exceed 168 per week",
        );
    }

    #[test]
    fn create_offer_hours_at_max_boundary() {
        let mut o = valid_offer();
        o.hours_available = 168.0;
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_hours_just_above_zero() {
        let mut o = valid_offer();
        o.hours_available = 0.01;
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_empty_location() {
        let mut o = valid_offer();
        o.location = String::new();
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Location cannot be empty",
        );
    }

    #[test]
    fn create_offer_location_too_long() {
        let mut o = valid_offer();
        o.location = "x".repeat(513);
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Location must be 512 characters or fewer",
        );
    }

    #[test]
    fn create_offer_location_at_boundary() {
        let mut o = valid_offer();
        o.location = "x".repeat(512);
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_availability_too_long() {
        let mut o = valid_offer();
        o.availability = "y".repeat(513);
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Availability must be 512 characters or fewer",
        );
    }

    #[test]
    fn create_offer_availability_at_boundary() {
        let mut o = valid_offer();
        o.availability = "y".repeat(512);
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_too_many_skills() {
        let mut o = valid_offer();
        o.skills_required = (0..21).map(|i| format!("skill_{i}")).collect();
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Cannot list more than 20 skills",
        );
    }

    #[test]
    fn create_offer_skills_at_max_count() {
        let mut o = valid_offer();
        o.skills_required = (0..20).map(|i| format!("skill_{i}")).collect();
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_skill_too_long() {
        let mut o = valid_offer();
        o.skills_required = vec!["z".repeat(129)];
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Each skill must be 128 characters or fewer",
        );
    }

    #[test]
    fn create_offer_skill_at_boundary() {
        let mut o = valid_offer();
        o.skills_required = vec!["z".repeat(128)];
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_empty_skills_list() {
        let mut o = valid_offer();
        o.skills_required = vec![];
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_empty_availability_ok() {
        let mut o = valid_offer();
        o.availability = String::new();
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_with_other_category() {
        let mut o = valid_offer();
        o.category = ServiceCategory::Other("Custom".to_string());
        assert_valid(validate_create_offer(fake_create(), o));
    }

    // ── validate_create_request tests ───────────────────────────────────

    #[test]
    fn create_request_valid() {
        assert_valid(validate_create_request(fake_create(), valid_request()));
    }

    #[test]
    fn create_request_empty_title() {
        let mut r = valid_request();
        r.title = String::new();
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Request title cannot be empty",
        );
    }

    #[test]
    fn create_request_title_too_long() {
        let mut r = valid_request();
        r.title = "t".repeat(257);
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Request title must be 256 characters or fewer",
        );
    }

    #[test]
    fn create_request_title_at_boundary() {
        let mut r = valid_request();
        r.title = "t".repeat(256);
        assert_valid(validate_create_request(fake_create(), r));
    }

    #[test]
    fn create_request_empty_description() {
        let mut r = valid_request();
        r.description = String::new();
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Request description cannot be empty",
        );
    }

    #[test]
    fn create_request_description_too_long() {
        let mut r = valid_request();
        r.description = "d".repeat(4097);
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Request description must be 4096 characters or fewer",
        );
    }

    #[test]
    fn create_request_description_at_boundary() {
        let mut r = valid_request();
        r.description = "d".repeat(4096);
        assert_valid(validate_create_request(fake_create(), r));
    }

    #[test]
    fn create_request_zero_hours() {
        let mut r = valid_request();
        r.hours_needed = 0.0;
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Hours needed must be positive",
        );
    }

    #[test]
    fn create_request_negative_hours() {
        let mut r = valid_request();
        r.hours_needed = -5.0;
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Hours needed must be positive",
        );
    }

    #[test]
    fn create_request_hours_exceed_168() {
        let mut r = valid_request();
        r.hours_needed = 169.0;
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Hours needed cannot exceed 168",
        );
    }

    #[test]
    fn create_request_hours_at_max_boundary() {
        let mut r = valid_request();
        r.hours_needed = 168.0;
        assert_valid(validate_create_request(fake_create(), r));
    }

    #[test]
    fn create_request_hours_just_above_zero() {
        let mut r = valid_request();
        r.hours_needed = 0.001;
        assert_valid(validate_create_request(fake_create(), r));
    }

    #[test]
    fn create_request_empty_location() {
        let mut r = valid_request();
        r.location = String::new();
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Location cannot be empty",
        );
    }

    #[test]
    fn create_request_all_urgency_levels_valid() {
        for urgency in [
            UrgencyLevel::Low,
            UrgencyLevel::Medium,
            UrgencyLevel::High,
            UrgencyLevel::Critical,
        ] {
            let mut r = valid_request();
            r.urgency = urgency;
            assert_valid(validate_create_request(fake_create(), r));
        }
    }

    fn valid_exchange_proposal() -> ExchangeProposal {
        ExchangeProposal {
            offer_id: fake_action_hash(),
            request_id: fake_action_hash_b(),
            provider: agent_a(),
            recipient: agent_b(),
            hours: 2.0,
            category: ServiceCategory::Tutoring,
            service_start: Timestamp::from_micros(3_000),
            service_end: Timestamp::from_micros(4_000),
            expires_at: Timestamp::from_micros(2_000),
            terms_digest: vec![7u8; 32],
        }
    }

    #[test]
    fn exchange_proposal_fields_accept_valid_two_party_terms() {
        let proposal = valid_exchange_proposal();
        assert_valid(Ok(validate_exchange_proposal_fields(
            &agent_a(),
            &proposal,
            Timestamp::from_micros(1_000),
        )));
        assert_valid(Ok(validate_exchange_proposal_fields(
            &agent_b(),
            &proposal,
            Timestamp::from_micros(1_000),
        )));
    }

    #[test]
    fn exchange_proposal_rejects_non_party_author_and_same_party_pair() {
        let proposal = valid_exchange_proposal();
        assert_invalid(
            Ok(validate_exchange_proposal_fields(
                &AgentPubKey::from_raw_36(vec![9u8; 36]),
                &proposal,
                Timestamp::from_micros(1_000),
            )),
            "authored by one of its two parties",
        );
        let mut same_party = proposal;
        same_party.recipient = same_party.provider.clone();
        assert_invalid(
            Ok(validate_exchange_proposal_fields(
                &agent_a(),
                &same_party,
                Timestamp::from_micros(1_000),
            )),
            "provider and recipient must differ",
        );
    }

    #[test]
    fn exchange_proposal_rejects_non_finite_or_out_of_bounds_hours() {
        let mut proposal = valid_exchange_proposal();
        proposal.hours = f32::NAN;
        assert_invalid(
            Ok(validate_exchange_proposal_fields(
                &agent_a(),
                &proposal,
                Timestamp::from_micros(1_000),
            )),
            "hours must be finite, positive and at most 168",
        );
        proposal.hours = 169.0;
        assert_invalid(
            Ok(validate_exchange_proposal_fields(
                &agent_a(),
                &proposal,
                Timestamp::from_micros(1_000),
            )),
            "hours must be finite, positive and at most 168",
        );
    }

    #[test]
    fn exchange_proposal_rejects_invalid_service_window() {
        let mut proposal = valid_exchange_proposal();
        proposal.service_end = proposal.service_start;
        assert_invalid(
            Ok(validate_exchange_proposal_fields(
                &agent_a(),
                &proposal,
                Timestamp::from_micros(1_000),
            )),
            "service_start must precede service_end",
        );
    }

    #[test]
    fn exchange_proposal_must_expire_after_creation_and_before_service() {
        let mut proposal = valid_exchange_proposal();
        proposal.expires_at = Timestamp::from_micros(1_000);
        assert_invalid(
            Ok(validate_exchange_proposal_fields(
                &agent_a(),
                &proposal,
                Timestamp::from_micros(1_000),
            )),
            "expire after its creation action",
        );
        proposal.expires_at = Timestamp::from_micros(3_001);
        assert_invalid(
            Ok(validate_exchange_proposal_fields(
                &agent_a(),
                &proposal,
                Timestamp::from_micros(1_000),
            )),
            "expire no later than service_start",
        );
    }

    #[test]
    fn exchange_proposal_requires_sha256_terms_digest_length() {
        let mut proposal = valid_exchange_proposal();
        proposal.terms_digest.pop();
        assert_invalid(
            Ok(validate_exchange_proposal_fields(
                &agent_a(),
                &proposal,
                Timestamp::from_micros(1_000),
            )),
            "terms_digest must contain exactly 32 bytes",
        );
    }

    #[test]
    fn exchange_proposal_binding_matches_both_parties_and_listings() {
        let proposal = valid_exchange_proposal();
        // The listing fixtures are adjusted to the proposal's category and hashes.
        let mut offer = matching_exchange_offer();
        offer.created_at = Timestamp::from_micros(0);
        let mut request = matching_exchange_request();
        request.created_at = Timestamp::from_micros(0);
        assert_valid(Ok(validate_exchange_proposal_listing_binding(
            &proposal, &offer, &request,
        )));
        offer.provider = AgentPubKey::from_raw_36(vec![9u8; 36]);
        assert_invalid(
            Ok(validate_exchange_proposal_listing_binding(
                &proposal, &offer, &request,
            )),
            "provider must match ServiceOffer provider",
        );
    }

    #[test]
    fn exchange_proposal_binding_rejects_wrong_recipient_category_inactive_and_closed() {
        let proposal = valid_exchange_proposal();
        let mut offer = matching_exchange_offer();
        offer.created_at = Timestamp::from_micros(0);
        let mut request = matching_exchange_request();
        request.created_at = Timestamp::from_micros(0);

        request.requester = AgentPubKey::from_raw_36(vec![9u8; 36]);
        assert_invalid(
            Ok(validate_exchange_proposal_listing_binding(
                &proposal, &offer, &request,
            )),
            "recipient must match ServiceRequest requester",
        );

        request.requester = agent_b();
        request.category = ServiceCategory::Childcare;
        assert_invalid(
            Ok(validate_exchange_proposal_listing_binding(
                &proposal, &offer, &request,
            )),
            "category must match both referenced listings",
        );

        request.category = ServiceCategory::Tutoring;
        offer.active = false;
        assert_invalid(
            Ok(validate_exchange_proposal_listing_binding(
                &proposal, &offer, &request,
            )),
            "inactive ServiceOffer",
        );

        offer.active = true;
        request.open = false;
        assert_invalid(
            Ok(validate_exchange_proposal_listing_binding(
                &proposal, &offer, &request,
            )),
            "closed ServiceRequest",
        );
    }

    #[test]
    fn exchange_proposal_binding_rejects_capacity_and_request_overstatement() {
        let proposal = valid_exchange_proposal();
        let mut offer = matching_exchange_offer();
        let mut request = matching_exchange_request();
        offer.created_at = Timestamp::from_micros(0);
        request.created_at = Timestamp::from_micros(0);
        offer.hours_available = 1.0;
        assert_invalid(
            Ok(validate_exchange_proposal_listing_binding(
                &proposal, &offer, &request,
            )),
            "exceed ServiceOffer capacity",
        );

        offer.hours_available = 8.0;
        request.hours_needed = 1.0;
        assert_invalid(
            Ok(validate_exchange_proposal_listing_binding(
                &proposal, &offer, &request,
            )),
            "exceed ServiceRequest scope",
        );
    }

    #[test]
    fn exchange_acceptance_requires_a_named_party_and_unexpired_proposal() {
        let proposal = valid_exchange_proposal();
        let provider_acceptance = ExchangeAcceptance {
            proposal_hash: fake_action_hash_b(),
            party: agent_a(),
        };
        assert_valid(Ok(validate_exchange_acceptance_fields(
            &provider_acceptance,
            &proposal,
            Timestamp::from_micros(1_500),
        )));
        let recipient_acceptance = ExchangeAcceptance {
            proposal_hash: fake_action_hash_b(),
            party: agent_b(),
        };
        assert_valid(Ok(validate_exchange_acceptance_fields(
            &recipient_acceptance,
            &proposal,
            Timestamp::from_micros(1_500),
        )));
        let outsider_acceptance = ExchangeAcceptance {
            proposal_hash: fake_action_hash_b(),
            party: AgentPubKey::from_raw_36(vec![9u8; 36]),
        };
        assert_invalid(
            Ok(validate_exchange_acceptance_fields(
                &outsider_acceptance,
                &proposal,
                Timestamp::from_micros(1_500),
            )),
            "party must be a proposal participant",
        );
    }

    #[test]
    fn exchange_acceptance_rejects_expired_or_started_service_window() {
        let proposal = valid_exchange_proposal();
        let acceptance = ExchangeAcceptance {
            proposal_hash: fake_action_hash_b(),
            party: agent_a(),
        };
        assert_invalid(
            Ok(validate_exchange_acceptance_fields(
                &acceptance,
                &proposal,
                Timestamp::from_micros(2_001),
            )),
            "after proposal expiry",
        );
        // Expiry may equal service_start, so this timestamp isolates the
        // service-window guard rather than failing the earlier expiry check.
        let mut service_started_proposal = proposal;
        service_started_proposal.expires_at = service_started_proposal.service_start;
        assert_invalid(
            Ok(validate_exchange_acceptance_fields(
                &acceptance,
                &service_started_proposal,
                Timestamp::from_micros(3_000),
            )),
            "must precede the service window",
        );
    }

    #[test]
    fn exchange_acceptance_link_binds_exact_proposal_and_author() {
        let proposal_hash = fake_action_hash();
        let acceptance = ExchangeAcceptance {
            proposal_hash: proposal_hash.clone(),
            party: agent_a(),
        };
        assert_valid(Ok(validate_proposal_acceptance_link_fields(
            &proposal_hash,
            &acceptance,
            &agent_a(),
        )));
        assert_invalid(
            Ok(validate_proposal_acceptance_link_fields(
                &fake_action_hash_b(),
                &acceptance,
                &agent_a(),
            )),
            "base must equal acceptance.proposal_hash",
        );
        assert_invalid(
            Ok(validate_proposal_acceptance_link_fields(
                &proposal_hash,
                &acceptance,
                &agent_b(),
            )),
            "link author must match accepting party",
        );
    }

    fn matching_exchange_offer() -> ServiceOffer {
        ServiceOffer {
            provider: agent_a(),
            category: ServiceCategory::Tutoring,
            title: "Tutoring offer".to_string(),
            description: "Offer details".to_string(),
            hours_available: 8.0,
            availability: "Weekdays".to_string(),
            location: "North".to_string(),
            skills_required: vec![],
            active: true,
            created_at: Timestamp::from_micros(100),
            updated_at: Timestamp::from_micros(100),
        }
    }

    fn matching_exchange_request() -> ServiceRequest {
        ServiceRequest {
            requester: agent_b(),
            category: ServiceCategory::Tutoring,
            title: "Tutoring request".to_string(),
            description: "Request details".to_string(),
            hours_needed: 6.0,
            preferred_schedule: "Weekdays".to_string(),
            location: "North".to_string(),
            urgency: UrgencyLevel::Medium,
            open: true,
            created_at: Timestamp::from_micros(200),
            updated_at: Timestamp::from_micros(200),
        }
    }

    #[test]
    fn exchange_completion_cannot_be_future_of_authoring_action() {
        let mut exchange = valid_exchange();
        exchange.completed_at = Timestamp::from_micros(2_000);
        assert_invalid(
            Ok(validate_exchange_action_time(
                &exchange,
                Timestamp::from_micros(1_999),
            )),
            "cannot be later than its creation action",
        );
        assert_valid(Ok(validate_exchange_action_time(
            &exchange,
            Timestamp::from_micros(2_000),
        )));
    }

    #[test]
    fn exchange_listing_binding_accepts_matching_parties_category_and_scope() {
        assert_valid(Ok(validate_exchange_listing_binding(
            &valid_exchange(),
            &matching_exchange_offer(),
            &matching_exchange_request(),
        )));
    }

    #[test]
    fn exchange_listing_binding_rejects_wrong_offer_provider() {
        let mut offer = matching_exchange_offer();
        offer.provider = AgentPubKey::from_raw_36(vec![3u8; 36]);
        assert_invalid(
            Ok(validate_exchange_listing_binding(
                &valid_exchange(),
                &offer,
                &matching_exchange_request(),
            )),
            "provider must match ServiceOffer provider",
        );
    }

    #[test]
    fn exchange_listing_binding_rejects_wrong_request_recipient() {
        let mut request = matching_exchange_request();
        request.requester = AgentPubKey::from_raw_36(vec![3u8; 36]);
        assert_invalid(
            Ok(validate_exchange_listing_binding(
                &valid_exchange(),
                &matching_exchange_offer(),
                &request,
            )),
            "recipient must match ServiceRequest requester",
        );
    }

    #[test]
    fn exchange_listing_binding_rejects_category_mismatch() {
        let mut request = matching_exchange_request();
        request.category = ServiceCategory::Childcare;
        assert_invalid(
            Ok(validate_exchange_listing_binding(
                &valid_exchange(),
                &matching_exchange_offer(),
                &request,
            )),
            "category must match both referenced listings",
        );
    }

    #[test]
    fn exchange_listing_binding_rejects_inactive_or_closed_listings() {
        let mut offer = matching_exchange_offer();
        offer.active = false;
        assert_invalid(
            Ok(validate_exchange_listing_binding(
                &valid_exchange(),
                &offer,
                &matching_exchange_request(),
            )),
            "inactive ServiceOffer",
        );

        let mut request = matching_exchange_request();
        request.open = false;
        assert_invalid(
            Ok(validate_exchange_listing_binding(
                &valid_exchange(),
                &matching_exchange_offer(),
                &request,
            )),
            "closed ServiceRequest",
        );
    }

    #[test]
    fn exchange_listing_binding_rejects_hours_beyond_offer_or_request() {
        let mut exchange = valid_exchange();
        exchange.hours = 9.0;
        assert_invalid(
            Ok(validate_exchange_listing_binding(
                &exchange,
                &matching_exchange_offer(),
                &matching_exchange_request(),
            )),
            "exceed ServiceOffer capacity",
        );

        exchange.hours = 7.0;
        assert_invalid(
            Ok(validate_exchange_listing_binding(
                &exchange,
                &matching_exchange_offer(),
                &matching_exchange_request(),
            )),
            "exceed ServiceRequest scope",
        );
    }

    #[test]
    fn exchange_listing_binding_rejects_completion_before_listing_creation() {
        let mut exchange = valid_exchange();
        exchange.completed_at = Timestamp::from_micros(150);
        assert_invalid(
            Ok(validate_exchange_listing_binding(
                &exchange,
                &matching_exchange_offer(),
                &matching_exchange_request(),
            )),
            "cannot predate either referenced listing",
        );
    }

    // ── validate_create_exchange tests ──────────────────────────────────

    #[test]
    fn create_exchange_valid() {
        assert_valid(validate_create_exchange_fields(
            fake_create(),
            valid_exchange(),
        ));
    }

    #[test]
    fn create_exchange_valid_no_ratings() {
        let mut e = valid_exchange();
        e.rating_provider = None;
        e.rating_recipient = None;
        assert_valid(validate_create_exchange_fields(fake_create(), e));
    }

    #[test]
    fn create_exchange_zero_hours() {
        let mut e = valid_exchange();
        e.hours = 0.0;
        assert_invalid(
            validate_create_exchange_fields(fake_create(), e),
            "Exchange hours must be positive",
        );
    }

    #[test]
    fn create_exchange_negative_hours() {
        let mut e = valid_exchange();
        e.hours = -2.0;
        assert_invalid(
            validate_create_exchange_fields(fake_create(), e),
            "Exchange hours must be positive",
        );
    }

    #[test]
    fn create_exchange_hours_exceed_168() {
        let mut e = valid_exchange();
        e.hours = 168.5;
        assert_invalid(
            validate_create_exchange_fields(fake_create(), e),
            "Exchange hours cannot exceed 168",
        );
    }

    #[test]
    fn create_exchange_hours_at_max_boundary() {
        let mut e = valid_exchange();
        e.hours = 168.0;
        assert_valid(validate_create_exchange_fields(fake_create(), e));
    }

    #[test]
    fn create_exchange_same_provider_and_recipient() {
        let mut e = valid_exchange();
        e.recipient = e.provider.clone();
        assert_invalid(
            validate_create_exchange_fields(fake_create(), e),
            "Provider and recipient cannot be the same agent",
        );
    }

    #[test]
    fn create_exchange_with_provider_rating_rejected() {
        // Ratings can only be set later via rate_exchange (an update), never on create.
        let mut e = valid_exchange();
        e.rating_provider = Some(3);
        assert_invalid(
            validate_create_exchange_fields(fake_create(), e),
            "New exchanges cannot have ratings set",
        );
    }

    #[test]
    fn create_exchange_with_recipient_rating_rejected() {
        let mut e = valid_exchange();
        e.rating_recipient = Some(3);
        assert_invalid(
            validate_create_exchange_fields(fake_create(), e),
            "New exchanges cannot have ratings set",
        );
    }

    #[test]
    fn create_exchange_empty_notes_ok() {
        let mut e = valid_exchange();
        e.notes = String::new();
        assert_valid(validate_create_exchange_fields(fake_create(), e));
    }

    // ── validate_create_credit tests ────────────────────────────────────

    #[test]
    fn create_credit_zero_balances_rejected() {
        // No longer matches the required 5.0-hour starter shape.
        let c = TimeCredit {
            agent: agent_a(),
            balance: 0.0,
            total_earned: 0.0,
            total_spent: 0.0,
            updated_at: Timestamp::from_micros(0),
        };
        assert_invalid(
            validate_create_credit(fake_create(), c),
            "must start at the 5.0-hour starter balance",
        );
    }

    #[test]
    fn create_credit_starter_shape_valid() {
        let c = TimeCredit {
            agent: agent_a(),
            balance: 5.0,
            total_earned: 0.0,
            total_spent: 0.0,
            updated_at: Timestamp::from_micros(0),
        };
        assert_valid(validate_create_credit(fake_create(), c));
    }

    #[test]
    fn create_credit_non_starter_balance_rejected() {
        // valid_credit() represents an already-established credit record
        // (post-update), not the create-time starter shape.
        assert_invalid(
            validate_create_credit(fake_create(), valid_credit()),
            "must start at the 5.0-hour starter balance",
        );
    }

    #[test]
    fn create_credit_negative_earned() {
        let mut c = valid_credit();
        c.total_earned = -0.01;
        assert_invalid(
            validate_create_credit(fake_create(), c),
            "Total earned cannot be negative",
        );
    }

    #[test]
    fn create_credit_negative_spent() {
        let mut c = valid_credit();
        c.total_spent = -1.0;
        assert_invalid(
            validate_create_credit(fake_create(), c),
            "Total spent cannot be negative",
        );
    }

    // ── validate_credit_transition (pure update logic) tests ───────────

    #[test]
    fn update_credit_lockstep_valid() {
        let original = TimeCredit {
            agent: agent_a(),
            balance: 5.0,
            total_earned: 0.0,
            total_spent: 0.0,
            updated_at: Timestamp::from_micros(0),
        };
        let mut credit = original.clone();
        credit.balance = 10.0;
        credit.total_earned = 5.0;
        credit.updated_at = Timestamp::from_micros(1);
        let result = validate_credit_transition(&original, &credit);
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    #[test]
    fn update_credit_agent_change_rejected() {
        let original = valid_credit();
        let mut credit = original.clone();
        credit.agent = agent_b();
        credit.updated_at = Timestamp::from_micros(1);
        let result = validate_credit_transition(&original, &credit);
        assert_invalid(Ok(result), "Credit agent cannot be changed");
    }

    #[test]
    fn update_credit_stale_timestamp_rejected() {
        let original = valid_credit();
        let credit = original.clone();
        let result = validate_credit_transition(&original, &credit);
        assert_invalid(Ok(result), "Credit updated_at must advance");
    }

    #[test]
    fn update_credit_decrease_rejected() {
        let original = valid_credit();
        let mut credit = original.clone();
        credit.total_earned -= 1.0;
        credit.updated_at = Timestamp::from_micros(1);
        let result = validate_credit_transition(&original, &credit);
        assert_invalid(Ok(result), "cannot decrease");
    }

    #[test]
    fn update_credit_offset_drift_rejected() {
        let original = valid_credit();
        let mut credit = original.clone();
        credit.balance += 100.0; // total_earned/total_spent unchanged
        credit.updated_at = Timestamp::from_micros(1);
        let result = validate_credit_transition(&original, &credit);
        assert_invalid(Ok(result), "must move in lockstep");
    }

    // ── validate_exchange_transition (pure update logic) tests ─────────

    #[test]
    fn update_exchange_provider_sets_own_rating_valid() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.rating_provider = Some(5);
        let result = validate_exchange_transition(&original, &exchange, &agent_a());
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    #[test]
    fn update_exchange_recipient_sets_own_rating_valid() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.rating_recipient = Some(4);
        let result = validate_exchange_transition(&original, &exchange, &agent_b());
        assert_eq!(result, ValidateCallbackResult::Valid);
    }

    #[test]
    fn update_exchange_provider_rating_zero_rejected() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.rating_provider = Some(0);
        let result = validate_exchange_transition(&original, &exchange, &agent_a());
        assert_invalid(Ok(result), "Provider rating must be 1-5");
    }

    #[test]
    fn update_exchange_provider_rating_six_rejected() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.rating_provider = Some(6);
        let result = validate_exchange_transition(&original, &exchange, &agent_a());
        assert_invalid(Ok(result), "Provider rating must be 1-5");
    }

    #[test]
    fn update_exchange_recipient_rating_zero_rejected() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.rating_recipient = Some(0);
        let result = validate_exchange_transition(&original, &exchange, &agent_b());
        assert_invalid(Ok(result), "Recipient rating must be 1-5");
    }

    #[test]
    fn update_exchange_provider_cannot_set_recipient_rating() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.rating_recipient = Some(3);
        let result = validate_exchange_transition(&original, &exchange, &agent_a());
        assert_invalid(Ok(result), "Only the provider's own rating");
    }

    #[test]
    fn update_exchange_recipient_cannot_set_provider_rating() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.rating_provider = Some(3);
        let result = validate_exchange_transition(&original, &exchange, &agent_b());
        assert_invalid(Ok(result), "Only the recipient's own rating");
    }

    #[test]
    fn update_exchange_non_participant_rejected() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.rating_provider = Some(5);
        let forger = AgentPubKey::from_raw_36(vec![0xef; 36]);
        let result = validate_exchange_transition(&original, &exchange, &forger);
        assert_invalid(Ok(result), "Only the provider or recipient");
    }

    #[test]
    fn update_exchange_rejects_hours_change() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.hours = 99.0;
        let result = validate_exchange_transition(&original, &exchange, &agent_a());
        assert_invalid(
            Ok(result),
            "Only rating_provider/rating_recipient can change",
        );
    }

    #[test]
    fn update_exchange_rejects_provider_change() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.provider = agent_b();
        let result = validate_exchange_transition(&original, &exchange, &agent_a());
        assert_invalid(
            Ok(result),
            "Only rating_provider/rating_recipient can change",
        );
    }

    #[test]
    fn update_exchange_rejects_notes_change() {
        let original = valid_exchange();
        let mut exchange = original.clone();
        exchange.notes = "changed".to_string();
        let result = validate_exchange_transition(&original, &exchange, &agent_a());
        assert_invalid(
            Ok(result),
            "Only rating_provider/rating_recipient can change",
        );
    }

    // ── Create request max-length boundary tests ──────────────────────

    #[test]
    fn create_request_location_at_max_length() {
        let mut r = valid_request();
        r.location = "x".repeat(512);
        assert_valid(validate_create_request(fake_create(), r));
    }

    #[test]
    fn create_request_location_over_max_length() {
        let mut r = valid_request();
        r.location = "x".repeat(513);
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Location must be 512 characters or fewer",
        );
    }

    #[test]
    fn create_request_preferred_schedule_at_max_length() {
        let mut r = valid_request();
        r.preferred_schedule = "s".repeat(512);
        assert_valid(validate_create_request(fake_create(), r));
    }

    #[test]
    fn create_request_preferred_schedule_over_max_length() {
        let mut r = valid_request();
        r.preferred_schedule = "s".repeat(513);
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Preferred schedule must be 512 characters or fewer",
        );
    }

    // ── Create exchange max-length boundary tests ─────────────────────

    #[test]
    fn create_exchange_notes_at_max_length() {
        let mut e = valid_exchange();
        e.notes = "n".repeat(4096);
        assert_valid(validate_create_exchange_fields(fake_create(), e));
    }

    #[test]
    fn create_exchange_notes_over_max_length() {
        let mut e = valid_exchange();
        e.notes = "n".repeat(4097);
        assert_invalid(
            validate_create_exchange_fields(fake_create(), e),
            "Notes must be 4096 characters or fewer",
        );
    }

    // ============================================================================
    // Link Tag Validation Tests
    // ============================================================================

    fn validate_create_link_tag(
        link_type: LinkTypes,
        tag_bytes: Vec<u8>,
    ) -> ExternResult<ValidateCallbackResult> {
        let tag = LinkTag(tag_bytes);
        match link_type {
            LinkTypes::AgentToOffer
            | LinkTypes::AgentToRequest
            | LinkTypes::AllActiveOffers
            | LinkTypes::AllOpenRequests
            | LinkTypes::AgentToExchange
            | LinkTypes::AgentToCredit
            | LinkTypes::OfferToExchange
            | LinkTypes::RequestToExchange
            | LinkTypes::ProposalToAcceptance => {
                if tag.0.len() > 256 {
                    return Ok(ValidateCallbackResult::Invalid(format!(
                        "{:?} link tag too long (max 256 bytes)",
                        link_type
                    )));
                }
                Ok(ValidateCallbackResult::Valid)
            }
            LinkTypes::CategoryToOffer | LinkTypes::CategoryToRequest => {
                if tag.0.len() > 512 {
                    return Ok(ValidateCallbackResult::Invalid(format!(
                        "{:?} link tag too long (max 512 bytes)",
                        link_type
                    )));
                }
                Ok(ValidateCallbackResult::Valid)
            }
        }
    }

    #[test]
    fn link_tag_agent_to_offer_at_limit() {
        assert_valid(validate_create_link_tag(
            LinkTypes::AgentToOffer,
            vec![0u8; 256],
        ));
    }

    #[test]
    fn link_tag_agent_to_offer_over_limit() {
        let result = validate_create_link_tag(LinkTypes::AgentToOffer, vec![0u8; 257]).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn link_tag_category_to_offer_at_limit() {
        assert_valid(validate_create_link_tag(
            LinkTypes::CategoryToOffer,
            vec![0u8; 512],
        ));
    }

    #[test]
    fn link_tag_category_to_offer_over_limit() {
        let result = validate_create_link_tag(LinkTypes::CategoryToOffer, vec![0u8; 513]).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn link_tag_category_to_request_at_limit() {
        assert_valid(validate_create_link_tag(
            LinkTypes::CategoryToRequest,
            vec![0u8; 512],
        ));
    }

    #[test]
    fn link_tag_category_to_request_over_limit() {
        let result =
            validate_create_link_tag(LinkTypes::CategoryToRequest, vec![0u8; 513]).unwrap();
        assert!(matches!(result, ValidateCallbackResult::Invalid(_)));
    }

    #[test]
    fn link_tag_empty_tag_valid() {
        assert_valid(validate_create_link_tag(LinkTypes::AgentToOffer, vec![]));
    }

    // ── ServiceCategory::Other string length validation tests ─────────

    #[test]
    fn create_offer_other_category_at_limit() {
        let mut o = valid_offer();
        o.category = ServiceCategory::Other("a".repeat(128));
        assert_valid(validate_create_offer(fake_create(), o));
    }

    #[test]
    fn create_offer_other_category_too_long() {
        let mut o = valid_offer();
        o.category = ServiceCategory::Other("a".repeat(129));
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Custom service category label must be 128 characters or fewer",
        );
    }

    #[test]
    fn create_offer_other_category_empty() {
        let mut o = valid_offer();
        o.category = ServiceCategory::Other("".to_string());
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Custom service category label cannot be empty",
        );
    }

    #[test]
    fn create_offer_other_category_whitespace_only() {
        let mut o = valid_offer();
        o.category = ServiceCategory::Other("   ".to_string());
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Custom service category label cannot be empty",
        );
    }

    #[test]
    fn create_request_other_category_at_limit() {
        let mut r = valid_request();
        r.category = ServiceCategory::Other("a".repeat(128));
        assert_valid(validate_create_request(fake_create(), r));
    }

    #[test]
    fn create_request_other_category_too_long() {
        let mut r = valid_request();
        r.category = ServiceCategory::Other("a".repeat(129));
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Custom service category label must be 128 characters or fewer",
        );
    }

    #[test]
    fn create_request_other_category_empty() {
        let mut r = valid_request();
        r.category = ServiceCategory::Other("".to_string());
        assert_invalid(
            validate_create_request(fake_create(), r),
            "Custom service category label cannot be empty",
        );
    }

    #[test]
    fn create_exchange_other_category_at_limit() {
        let mut e = valid_exchange();
        e.category = ServiceCategory::Other("a".repeat(128));
        assert_valid(validate_create_exchange_fields(fake_create(), e));
    }

    #[test]
    fn create_exchange_other_category_too_long() {
        let mut e = valid_exchange();
        e.category = ServiceCategory::Other("a".repeat(129));
        assert_invalid(
            validate_create_exchange_fields(fake_create(), e),
            "Custom service category label must be 128 characters or fewer",
        );
    }

    #[test]
    fn create_exchange_other_category_empty() {
        let mut e = valid_exchange();
        e.category = ServiceCategory::Other("".to_string());
        assert_invalid(
            validate_create_exchange_fields(fake_create(), e),
            "Custom service category label cannot be empty",
        );
    }

    // ── Empty skill validation tests ─────────────────────────────────

    #[test]
    fn create_offer_empty_skill_name() {
        let mut o = valid_offer();
        o.skills_required = vec!["".to_string()];
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Skill name cannot be empty",
        );
    }

    #[test]
    fn create_offer_whitespace_skill_name() {
        let mut o = valid_offer();
        o.skills_required = vec!["   ".to_string()];
        assert_invalid(
            validate_create_offer(fake_create(), o),
            "Skill name cannot be empty",
        );
    }

    fn anchor_base(key: &str) -> AnyLinkableHash {
        hash_entry(&EntryTypes::Anchor(Anchor(key.to_string())))
            .unwrap()
            .into()
    }

    #[test]
    fn agent_exchange_link_accepts_either_named_party() {
        let provider_base = anchor_base(&format!("agent_exchanges:{}", agent_a()));
        let recipient_base = anchor_base(&format!("agent_exchanges:{}", agent_b()));
        let expected = vec![provider_base.clone(), recipient_base.clone()];
        assert_valid(Ok(validate_exchange_link_fields(
            "AgentToExchange",
            &provider_base,
            &expected,
            &agent_a(),
            &agent_a(),
            &agent_b(),
        )));
        assert_valid(Ok(validate_exchange_link_fields(
            "AgentToExchange",
            &recipient_base,
            &expected,
            &agent_a(),
            &agent_a(),
            &agent_b(),
        )));
    }

    #[test]
    fn exchange_link_rejects_non_party_author() {
        let base = anchor_base(&format!("agent_exchanges:{}", agent_a()));
        let expected = vec![base.clone()];
        assert_invalid(
            Ok(validate_exchange_link_fields(
                "AgentToExchange",
                &base,
                &expected,
                &AgentPubKey::from_raw_36(vec![3u8; 36]),
                &agent_a(),
                &agent_b(),
            )),
            "link author must be the exchange provider or recipient",
        );
    }

    #[test]
    fn exchange_offer_link_rejects_wrong_offer_anchor() {
        let expected = vec![anchor_base("offer_exchanges:offer-1")];
        let supplied = anchor_base("offer_exchanges:offer-2");
        assert_invalid(
            Ok(validate_exchange_link_fields(
                "OfferToExchange",
                &supplied,
                &expected,
                &agent_a(),
                &agent_a(),
                &agent_b(),
            )),
            "base does not match the TimeExchange relationship",
        );
    }

    #[test]
    fn exchange_request_link_rejects_wrong_request_anchor() {
        let expected = vec![anchor_base("request_exchanges:request-1")];
        let supplied = anchor_base("request_exchanges:request-2");
        assert_invalid(
            Ok(validate_exchange_link_fields(
                "RequestToExchange",
                &supplied,
                &expected,
                &agent_a(),
                &agent_a(),
                &agent_b(),
            )),
            "base does not match the TimeExchange relationship",
        );
    }

    #[test]
    fn credit_link_requires_account_anchor_to_match_credit_agent() {
        let expected = anchor_base(&format!("agent_credit:{}", agent_a()));
        let forged = anchor_base(&format!("agent_credit:{}", agent_b()));
        assert_invalid(
            Ok(validate_credit_index_fields(&forged, &expected)),
            "AgentToCredit link base does not match the TimeCredit agent",
        );
    }

    #[test]
    fn listing_link_accepts_owner_bound_matching_index() {
        let expected: AnyLinkableHash = hash_entry(&EntryTypes::Anchor(Anchor(format!(
            "agent_offers:{}",
            agent_a()
        ))))
        .unwrap()
        .into();
        assert_valid(Ok(validate_listing_link_fields(
            "AgentToOffer",
            &expected,
            &expected,
            &agent_a(),
            &agent_a(),
            false,
            true,
        )));
    }

    #[test]
    fn listing_link_rejects_foreign_link_author() {
        let expected: AnyLinkableHash = hash_entry(&EntryTypes::Anchor(Anchor(format!(
            "agent_offers:{}",
            agent_a()
        ))))
        .unwrap()
        .into();
        assert_invalid(
            Ok(validate_listing_link_fields(
                "AgentToOffer",
                &expected,
                &expected,
                &agent_b(),
                &agent_a(),
                false,
                true,
            )),
            "AgentToOffer link author must match the listing owner",
        );
    }

    #[test]
    fn listing_link_rejects_forged_category_anchor() {
        let expected: AnyLinkableHash = hash_entry(&EntryTypes::Anchor(Anchor(
            "cat_offers:childcare".to_string(),
        )))
        .unwrap()
        .into();
        let forged: AnyLinkableHash = hash_entry(&EntryTypes::Anchor(Anchor(
            "cat_offers:cooking".to_string(),
        )))
        .unwrap()
        .into();
        assert_invalid(
            Ok(validate_listing_link_fields(
                "CategoryToOffer",
                &forged,
                &expected,
                &agent_a(),
                &agent_a(),
                false,
                true,
            )),
            "CategoryToOffer link base does not match the target listing",
        );
    }

    #[test]
    fn active_and_open_indexes_reject_inactive_or_closed_targets() {
        let expected: AnyLinkableHash =
            hash_entry(&EntryTypes::Anchor(Anchor("all_active_offers".to_string())))
                .unwrap()
                .into();
        assert_invalid(
            Ok(validate_listing_link_fields(
                "AllActiveOffers",
                &expected,
                &expected,
                &agent_a(),
                &agent_a(),
                true,
                false,
            )),
            "AllActiveOffers index cannot contain an inactive or closed listing",
        );
    }

    #[test]
    fn category_indexes_may_retain_inactive_listing_history() {
        let expected: AnyLinkableHash = hash_entry(&EntryTypes::Anchor(Anchor(
            "cat_offers:childcare".to_string(),
        )))
        .unwrap()
        .into();
        assert_valid(Ok(validate_listing_link_fields(
            "CategoryToOffer",
            &expected,
            &expected,
            &agent_a(),
            &agent_a(),
            false,
            false,
        )));
    }

    #[test]
    fn request_open_index_rejects_closed_listing() {
        let expected: AnyLinkableHash =
            hash_entry(&EntryTypes::Anchor(Anchor("all_open_requests".to_string())))
                .unwrap()
                .into();
        assert_invalid(
            Ok(validate_listing_link_fields(
                "AllOpenRequests",
                &expected,
                &expected,
                &agent_a(),
                &agent_a(),
                true,
                false,
            )),
            "AllOpenRequests index cannot contain an inactive or closed listing",
        );
    }

    // validate_update_offer/validate_update_request no longer exist: the
    // dispatcher now rejects all ServiceOffer/ServiceRequest updates
    // outright (immutable; re-post to change details), matching the
    // standalone mycelix-care/zomes/timebank fix -- confirmed no live
    // coordinator update flow exists for either entry type.
}
