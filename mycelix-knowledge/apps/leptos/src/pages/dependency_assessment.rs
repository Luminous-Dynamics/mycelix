// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Interactive ORSE-18 typed evidence dependency assessment.
//!
//! This page invokes the same host-independent evaluator used by the SDK.
//! Its graph, policy and OIRB receipts are synthetic fixture inputs: the page
//! does not verify signatures, resolve issuers, fetch evidence or prove truth.

use leptos::prelude::*;
use serde::Deserialize;
use mycelix_orse18_core::{
    assess_typed_dependencies, EvidenceIndependenceProfile, TypedDependencyAssessment,
    TypedDependencyDecision, TypedDependencyGraph, TypedDependencyPolicy,
};

const GRAPH_FIXTURE: &str = include_str!(
    "../../../../../research/orse18/fixtures/shared-availability-gateway.v0.1.json"
);
const OIRB_FIXTURE: &str = include_str!(
    "../../../../../research/orse18/fixtures/shared-availability-gateway.oirb-profile.v0.1.json"
);
const STATIC_POLICY_FIXTURE: &str = include_str!(
    "../../../../../research/orse18/fixtures/policies/static-measurement.v0.1.json"
);
const AVAILABILITY_POLICY_FIXTURE: &str = include_str!(
    "../../../../../research/orse18/fixtures/policies/availability-resilience.v0.1.json"
);
const EXPECTED_FIXTURE: &str = include_str!(
    "../../../../../research/orse18/fixtures/shared-availability-gateway.expected.v0.1.json"
);

#[derive(Clone, Debug, Deserialize)]
struct ExpectedFixture {
    cases: Vec<ExpectedCase>,
}

#[derive(Clone, Debug, Deserialize)]
struct ExpectedCase {
    policy_ref: String,
    policy_file: String,
    required_failure_modes: Vec<String>,
    expected_decision: String,
    expected_independent_origin_count_lower_bound: usize,
    expected_possible_independent_origin_count_upper_bound: Option<usize>,
    #[serde(default)]
    explanation: String,
}

struct WorkbenchInputs {
    base: EvidenceIndependenceProfile,
    graph: TypedDependencyGraph,
    static_policy: TypedDependencyPolicy,
    availability_policy: TypedDependencyPolicy,
    expected: ExpectedFixture,
}

fn parse<T: for<'de> Deserialize<'de>>(raw: &str, label: &str) -> Result<T, String> {
    serde_json::from_str(raw).map_err(|error| format!("{label}: {error}"))
}

fn load_inputs() -> Result<WorkbenchInputs, String> {
    Ok(WorkbenchInputs {
        base: parse(OIRB_FIXTURE, "OIRB base profile")?,
        graph: parse(GRAPH_FIXTURE, "Typed dependency graph")?,
        static_policy: parse(STATIC_POLICY_FIXTURE, "Static measurement policy")?,
        availability_policy: parse(AVAILABILITY_POLICY_FIXTURE, "Availability resilience policy")?,
        expected: parse(EXPECTED_FIXTURE, "Expected fixture outcomes")?,
    })
}

fn decision_label(decision: TypedDependencyDecision) -> &'static str {
    match decision {
        TypedDependencyDecision::Sufficient => "Sufficient independent origins",
        TypedDependencyDecision::Insufficient => "Insufficient independent origins",
        TypedDependencyDecision::Indeterminate => "Indeterminate — evidence is unresolved",
    }
}

fn decision_class(decision: TypedDependencyDecision) -> &'static str {
    match decision {
        TypedDependencyDecision::Sufficient => "orse-decision orse-decision-sufficient",
        TypedDependencyDecision::Insufficient => "orse-decision orse-decision-insufficient",
        TypedDependencyDecision::Indeterminate => "orse-decision orse-decision-indeterminate",
    }
}

fn decision_slug(decision: TypedDependencyDecision) -> &'static str {
    match decision {
        TypedDependencyDecision::Sufficient => "sufficient",
        TypedDependencyDecision::Insufficient => "insufficient",
        TypedDependencyDecision::Indeterminate => "indeterminate",
    }
}

fn format_optional<T: std::fmt::Display>(value: Option<T>) -> String {
    value.map(|number| number.to_string()).unwrap_or_else(|| "No authenticated finite upper bound".to_string())
}

fn format_modes<I>(modes: I) -> String
where
    I: IntoIterator<Item = String>,
{
    let values: Vec<String> = modes.into_iter().collect();
    if values.is_empty() { "No failure dimensions declared".to_string() } else { values.join(", ") }
}

#[component]
pub fn DependencyAssessmentPage() -> impl IntoView {
    let inputs = match load_inputs() {
        Ok(inputs) => inputs,
        Err(error) => {
            return view! {
                <div class="page orse-page">
                    <div class="orse-header">
                        <span class="eyebrow">KNOWLEDGE · ORSE-18</span>
                        <h1>"Evidence Dependency Workbench"</h1>
                        <p class="orse-error">{error}</p>
                    </div>
                </div>
            }.into_view();
        }
    };

    let base = inputs.base;
    let graph = inputs.graph;
    let static_policy = inputs.static_policy;
    let availability_policy = inputs.availability_policy;
    let expected = inputs.expected;

    let (selected_policy, set_selected_policy) = signal(String::from("static-measurement"));
    let graph_for_view = graph.clone();
    let expected_for_view = expected.clone();
    let base_for_assessment = base.clone();
    let graph_for_assessment = graph.clone();

    let assess = move || {
        let (policy, policy_file) = if selected_policy.get() == "availability-resilience" {
            (availability_policy.clone(), "availability-resilience.v0.1.json")
        } else {
            (static_policy.clone(), "static-measurement.v0.1.json")
        };
        let expected_case = expected.cases.iter()
            .find(|case| case.policy_file == policy_file)
            .cloned()
            .ok_or_else(|| format!("No expected outcome exists for {policy_file}"))?;
        let result = assess_typed_dependencies(&base_for_assessment, &graph_for_assessment, &policy)
            .map_err(|error| format!("ORSE-18 evaluator rejected the fixture: {error}"))?;
        Ok::<(TypedDependencyAssessment, ExpectedCase), String>((result, expected_case))
    };

    let initial_node_count = graph_for_view.nodes.len();
    let initial_edge_count = graph_for_view.edges.len();
    let fixture_id = "shared-availability-gateway.v0.1";
    let claim_digest = graph_for_view.claim_digest.clone();
    let graph_ref = graph_for_view.graph_ref.clone();
    let verifier_ref = graph_for_view.verifier_profile_ref.clone();
    let supporting_ids = base.canonical_supporting_origin_ids.join(", ");
    let evaluation_instant = graph_for_view.evaluated_at;
    let base_threshold = base.minimum_supporting_origins;
    let base_upper_bound = format_optional(base.possible_supporting_origins_upper_bound);

    view! {
        <div class="page orse-page">
            <div class="orse-header">
                <span class="eyebrow">KNOWLEDGE · ORSE-18 · TYPED DEPENDENCY ASSESSMENT</span>
                <h1>"Evidence Dependency Workbench"</h1>
                <p class="page-subtitle">
                    "Assess claim-relevant failure dependencies across evidence origins. Switch the claim profile to see how the same provenance graph can support one claim while limiting another."
                </p>
            </div>

            <section class="orse-boundary" role="note" aria-label="Synthetic evidence boundary">
                <span class="orse-boundary-mark">"i"</span>
                <div>
                    <strong>"Synthetic reference evaluation — not evidence authentication or truth verification"</strong>
                    <p>
                        "This page deserializes the frozen graph, OIRB profile and claim-policy fixtures, then calls the host-independent "
                        <code>"mycelix-orse18-core::assess_typed_dependencies"</code>
                        ". Fixture verification statuses are input observations. The evaluator does not verify signatures, resolve issuers, fetch source bytes, prove physical lineage or establish whether the claim is true. Provenance independence is not statistical independence."
                    </p>
                </div>
            </section>

            <section class="orse-base-summary" aria-label="Base OIRB profile">
                <div class="orse-base-heading">
                    <div>
                        <span class="eyebrow">UPSTREAM OIRB BASE PROFILE</span>
                        <h2>{fixture_id}</h2>
                    </div>
                    <span class="orse-fixture-tag">"Synthetic fixture"</span>
                </div>
                <div class="orse-base-grid">
                    <div><span>"Claim digest"</span><strong>{claim_digest}</strong></div>
                    <div><span>"Graph reference"</span><strong>{graph_ref}</strong></div>
                    <div><span>"Verifier profile"</span><strong>{verifier_ref}</strong></div>
                    <div><span>"Evaluation instant"</span><strong>{evaluation_instant}</strong></div>
                    <div><span>"Supporting origins"</span><strong>{supporting_ids}</strong></div>
                    <div><span>"OIRB minimum"</span><strong>{base_threshold}</strong></div>
                    <div><span>"Authenticated support upper bound"</span><strong>{base_upper_bound}</strong></div>
                    <div><span>"Graph"</span><strong>{format!("{initial_node_count} nodes · {initial_edge_count} edges")}</strong></div>
                </div>
            </section>

            <section class="orse-selector-panel">
                <div class="orse-panel-heading">
                    <div>
                        <span class="eyebrow">CLAIM-SPECIFIC DEPENDENCY POLICY</span>
                        <h2>"Select the claim class"</h2>
                    </div>
                    <span class="orse-fixture-tag">"Same graph · different policy"</span>
                </div>
                <label class="orse-label" for="orse-policy">"Evaluation profile"</label>
                <select
                    id="orse-policy"
                    class="form-select orse-policy-select"
                    prop:value=move || selected_policy.get()
                    on:change=move |event| set_selected_policy.set(event_target_value(&event))
                >
                    <option value="static-measurement">"Static pump temperature measurement · measurement_value"</option>
                    <option value="availability-resilience">"Pump observability and availability resilience · measurement_value + availability"</option>
                </select>
                <p class="orse-selector-note">
                    "The policy defines which failure dimensions matter for this claim. The graph is not rewritten when the profile changes."
                </p>
            </section>

            {move || match assess() {
                Err(error) => view! {
                    <section class="orse-error-panel" role="alert">
                        <span class="eyebrow">EVALUATOR ERROR</span>
                        <h2>"No assessment produced"</h2>
                        <p>{error}</p>
                        <p>"The workbench fails closed: invalid or mismatched fixture inputs are not interpreted as independence."</p>
                    </section>
                }.into_view(),
                Ok((assessment, expected_case)) => {
                    let matches_expected =
                        decision_slug(assessment.decision) == expected_case.expected_decision
                        && assessment.independent_origin_count_lower_bound == expected_case.expected_independent_origin_count_lower_bound
                        && assessment.possible_independent_origin_count_upper_bound == expected_case.expected_possible_independent_origin_count_upper_bound;
                    let exactness = if assessment.independent_set.exact {
                        "Exact maximum independent set completed"
                    } else {
                        "Verified conflict-free lower bound only — maximum not proven"
                    };
                    let selected_origins = assessment.independent_set.selected_origin_ids.join(", ");
                    let unresolved_origins = if assessment.unresolved_origin_ids.is_empty() {
                        "None".to_string()
                    } else {
                        assessment.unresolved_origin_ids.join(", ")
                    };
                    let required_modes = format_modes(
                        assessment.required_failure_modes.iter().map(|mode| format!("{mode:?}"))
                    );
                    let per_mode = assessment.per_mode_independent_origin_lower_bounds.iter().map(|(mode, count)| {
                        format!("{mode:?}: {count}")
                    }).collect::<Vec<_>>().join(" · ");
                    let conflict_rows = assessment.conflict_pairs.iter().map(|pair| {
                        format!(
                            "{} ↔ {} · modes [{}] · shared nodes [{}]",
                            pair.left_origin_id,
                            pair.right_origin_id,
                            pair.shared_failure_modes.iter().map(|mode| format!("{mode:?}")).collect::<Vec<_>>().join(", "),
                            pair.shared_dependency_node_ids.iter().cloned().collect::<Vec<_>>().join(", "),
                        )
                    }).collect::<Vec<_>>();
                    let shared_rows = assessment.shared_dependencies.iter().map(|dependency| {
                        format!(
                            "{:?} via {} · origins [{}]",
                            dependency.failure_mode,
                            dependency.dependency_node_id,
                            dependency.canonical_origin_ids.join(", "),
                        )
                    }).collect::<Vec<_>>();
                    let assessment_title = decision_label(assessment.decision);
                    let assessment_class = decision_class(assessment.decision);
                    let decision_matches = if matches_expected { "Matches the frozen expected outcome" } else { "DIFFERS FROM FROZEN EXPECTATION" };
                    let expected_reason = expected_case.explanation.clone();
                    let expected_decision = expected_case.expected_decision.clone();
                    let expected_lower = expected_case.expected_independent_origin_count_lower_bound;
                    let expected_upper = format_optional(expected_case.expected_possible_independent_origin_count_upper_bound);
                    let selected_profile = assessment.claim_profile_id.clone();
                    let claim_class = assessment.claim_class.clone();

                    view! {
                        <section class="orse-result-panel" aria-live="polite">
                            <div class="orse-result-heading">
                                <div>
                                    <span class="eyebrow">ACTUAL SDK REFERENCE EVALUATION</span>
                                    <h2>{assessment_title}</h2>
                                    <span class="orse-profile-ref">{selected_profile} · {claim_class}</span>
                                </div>
                                <span class="orse-fixture-match">{decision_matches}</span>
                            </div>

                            <div class="orse-metric-grid">
                                <div><span>"Supporting origins"</span><strong>{assessment.supporting_origin_count}</strong></div>
                                <div><span>"Independent lower bound"</span><strong>{assessment.independent_origin_count_lower_bound}</strong></div>
                                <div><span>"Possible upper bound"</span><strong>{format_optional(assessment.possible_independent_origin_count_upper_bound)}</strong></div>
                                <div><span>"Minimum required"</span><strong>{assessment.minimum_independent_origins}</strong></div>
                            </div>

                            <div class="orse-result-grid">
                                <div>
                                    <span class="orse-label">"Required failure dimensions"</span>
                                    <strong>{required_modes}</strong>
                                </div>
                                <div>
                                    <span class="orse-label">"Independent-set search"</span>
                                    <strong>{exactness}</strong>
                                    <small>{format!("{} search nodes explored", assessment.independent_set.explored_nodes)}</small>
                                </div>
                                <div>
                                    <span class="orse-label">"Selected conflict-free origins"</span>
                                    <strong>{selected_origins}</strong>
                                </div>
                                <div>
                                    <span class="orse-label">"Unresolved origins"</span>
                                    <strong>{unresolved_origins}</strong>
                                </div>
                                <div>
                                    <span class="orse-label">"Per-dimension lower bounds"</span>
                                    <strong>{if per_mode.is_empty() { "No per-mode bounds".to_string() } else { per_mode }}</strong>
                                </div>
                                <div>
                                    <span class="orse-label">"Verifier/attestation counts"</span>
                                    <strong>{format!("verified edges {} · unverified {} · out-of-scope {} · partial {}", assessment.verified_edge_count, assessment.unverified_edge_count, assessment.out_of_scope_edge_count, assessment.partially_resolved_edge_count)}</strong>
                                </div>
                            </div>

                            <section class="orse-subpanel">
                                <span class="eyebrow">PAIRWISE CONFLICT GRAPH</span>
                                <h3>"Conflicting origin pairs"</h3>
                                {if conflict_rows.is_empty() {
                                    view! { <p class="orse-empty">"No pairwise conflict exists for the selected claim profile."</p> }.into_view()
                                } else {
                                    view! { <ul class="orse-list">{conflict_rows.iter().map(|row| view! { <li>{row.clone()}</li> }).collect_view()}</ul> }.into_view()
                                }}
                            </section>

                            <section class="orse-subpanel">
                                <span class="eyebrow">SHARED FAILURE DEPENDENCIES</span>
                                <h3>"Dependency witnesses"</h3>
                                {if shared_rows.is_empty() {
                                    view! { <p class="orse-empty">"No shared in-scope dependency witness exists."</p> }.into_view()
                                } else {
                                    view! { <ul class="orse-list">{shared_rows.iter().map(|row| view! { <li>{row.clone()}</li> }).collect_view()}</ul> }.into_view()
                                }}
                            </section>

                            <section class="orse-expectation">
                                <span class="eyebrow">FROZEN REFERENCE EXPECTATION</span>
                                <div class="orse-expectation-grid">
                                    <div><span>"Expected decision"</span><strong>{expected_decision}</strong></div>
                                    <div><span>"Expected lower bound"</span><strong>{expected_lower}</strong></div>
                                    <div><span>"Expected upper bound"</span><strong>{expected_upper}</strong></div>
                                </div>
                                <p>{expected_reason}</p>
                            </section>
                        </section>
                    }.into_view()
                }
            }}

            <section class="orse-graph-panel">
                <div class="orse-panel-heading">
                    <div>
                        <span class="eyebrow">TYPED PROVENANCE GRAPH</span>
                        <h2>"Declared graph relationships"</h2>
                    </div>
                    <span class="orse-fixture-tag">"Graph fixture v0.1"</span>
                </div>
                <div class="orse-node-list">
                    {graph_for_view.nodes.iter().map(|node| view! {
                        <div class="orse-node">
                            <code>{node.node_id.clone()}</code>
                            <span>{format!("{:?}", node.kind)}</span>
                        </div>
                    }).collect_view()}
                </div>
                <div class="orse-edge-list">
                    {graph_for_view.edges.iter().map(|edge| {
                        let modes = format_modes(edge.failure_modes.iter().map(|mode| format!("{mode:?}")));
                        let context_only = edge.failure_modes.is_empty();
                        view! {
                            <div class="orse-edge">
                                <span>{format!("{} → {}", edge.from_node_id, edge.to_node_id)}</span>
                                <strong>{format!("{:?}", edge.relation)}</strong>
                                <small>{if context_only { "Context relationship only · no failure-mode dependency".to_string() } else { modes }}</small>
                            </div>
                        }
                    }).collect_view()}
                </div>
            </section>

            <section class="orse-principles-panel">
                <h2>"Interpretation guardrails"</h2>
                <ul>
                    <li>"A unique origin count is not an independence assessment."</li>
                    <li>"Only shared failure modes required by the selected claim profile create a conflict."</li>
                    <li>"independently_replicated_under with no failure mode is preserved as context, not treated as a dependency."</li>
                    <li>"Unverified or incomplete lineage is unresolved; it must not be counted as independent."</li>
                    <li>"An exact result is labeled exact; an approximate result is only a verified lower bound."</li>
                    <li>"Independence is not truth, probability, legal compliance, authorization or physical measurement."</li>
                </ul>
            </section>
        </div>
    }
}


#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn static_measurement_ignores_out_of_scope_availability_gateway() {
        let inputs = load_inputs().expect("synthetic workbench fixtures must deserialize");
        let result = assess_typed_dependencies(&inputs.base, &inputs.graph, &inputs.static_policy)
            .expect("static measurement graph/policy should validate");

        assert_eq!(result.decision, TypedDependencyDecision::Sufficient);
        assert_eq!(result.independent_origin_count_lower_bound, 2);
        assert_eq!(result.possible_independent_origin_count_upper_bound, Some(2));
        assert!(result.conflict_pairs.is_empty());
        assert!(result.independent_set.exact);
    }

    #[test]
    fn availability_policy_exposes_shared_gateway_conflict() {
        let inputs = load_inputs().expect("synthetic workbench fixtures must deserialize");
        let result = assess_typed_dependencies(&inputs.base, &inputs.graph, &inputs.availability_policy)
            .expect("availability graph/policy should validate");

        assert_eq!(result.decision, TypedDependencyDecision::Insufficient);
        assert_eq!(result.independent_origin_count_lower_bound, 1);
        assert_eq!(result.possible_independent_origin_count_upper_bound, Some(1));
        assert_eq!(result.conflict_pairs.len(), 1);
        assert!(result.independent_set.exact);
    }

    #[test]
    fn only_claim_relevant_failure_modes_create_conflicts() {
        let inputs = load_inputs().expect("synthetic workbench fixtures must deserialize");
        let static_result = assess_typed_dependencies(&inputs.base, &inputs.graph, &inputs.static_policy).unwrap();
        let availability_result = assess_typed_dependencies(&inputs.base, &inputs.graph, &inputs.availability_policy).unwrap();

        assert!(static_result.conflict_pairs.is_empty());
        assert_eq!(availability_result.conflict_pairs.len(), 1);
        let pair = &availability_result.conflict_pairs[0];
        assert!(pair.shared_failure_modes.iter().any(|mode| format!("{mode:?}") == "Availability"));
        assert!(pair.shared_dependency_node_ids.contains("shared-gateway"));
        assert!(!pair.shared_dependency_node_ids.contains("shared-protocol"));
    }

    #[test]
    fn context_only_replication_edges_remain_context_not_dependencies() {
        let inputs = load_inputs().expect("synthetic workbench fixtures must deserialize");
        let result = assess_typed_dependencies(&inputs.base, &inputs.graph, &inputs.availability_policy).unwrap();

        assert!(result.shared_dependencies.iter().all(|dependency| dependency.dependency_node_id != "shared-protocol"));
    }

    #[test]
    fn base_profile_and_graph_are_bound_to_same_claim_and_verifier() {
        let inputs = load_inputs().expect("synthetic workbench fixtures must deserialize");
        assert_eq!(inputs.base.claim_digest, inputs.graph.claim_digest);
        assert_eq!(inputs.base.verifier_profile_ref.as_deref(), Some(inputs.graph.verifier_profile_ref.as_str()));
        assert_eq!(inputs.base.minimum_supporting_origins as usize, inputs.static_policy.minimum_independent_origins);
    }
}
