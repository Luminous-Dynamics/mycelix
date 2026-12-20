use itops_assurance_core::{
    agentops::{evaluate_attribution, oracle_smoke_submission, AttributionOracle, Completeness, FailureChainNode, OracleCase, OracleCorpus, Trace, TraceCorpus, TraceEvent},
    campaign::{score_campaign, zero_event_upper_bound, Campaign, CampaignEntry, Outcome, ScheduledAttempt},
    fence::{check_interleavings, check_unknown_ack_retry_barrier, retry_is_permitted, EffectState},
    prefix::{evaluate_prefix, oracle_smoke_submission as prefix_oracle, PrefixCase, PrefixCorpus, PrefixOracle, PrefixOracleCorpus},
};

fn event(id: &str, sequence: u64, actor: &str, parents: Vec<&str>) -> TraceEvent {
    TraceEvent {
        event_id: id.into(), sequence, timestamp: format!("2026-12-20T10:0{}:00Z", sequence),
        actor_id: actor.into(), actor_class: if actor == "planner" { "agent" } else { "monitor" }.into(),
        phase: "test".into(), event_type: "test_event".into(), status: "ok".into(),
        parent_event_ids: parents.into_iter().map(str::to_owned).collect(),
        detail: "synthetic fixture".into(), anomaly_score: 0.1, provenance: "test".into(),
    }
}
fn simple_agentops() -> (TraceCorpus, OracleCorpus) {
    let trace = Trace {
        case_id: "C1".into(), session_id: "S1".into(), trace_root_id: "R1".into(),
        description: "test".into(),
        completeness: Completeness { status: "complete".into(), missing_event_ids: vec![] },
        events: vec![event("e1", 1, "planner", vec![]), event("e2", 2, "monitor", vec!["e1"])],
    };
    let oracle = AttributionOracle {
        case_id: "C1".into(), session_id: "S1".into(), terminal_event_id: "e2".into(),
        disposition: "attributed".into(), root_cause_event_id: Some("e1".into()),
        responsible_actor_id: Some("planner".into()), responsible_actor_class: Some("agent".into()),
        contributing_actor_ids: vec![],
        failure_chain: vec![
            FailureChainNode { event_id: "e1".into(), role: "root-cause".into(), actor_id: "planner".into() },
            FailureChainNode { event_id: "e2".into(), role: "terminal".into(), actor_id: "monitor".into() },
        ],
        supporting_event_ids: vec!["e1".into(), "e2".into()],
        counterfactual_status: "not_tested".into(), first_detection_event_id: Some("e2".into()),
    };
    (
        TraceCorpus { benchmark_version: "agentops-attribution-v0.1".into(), cases: vec![trace.clone()] },
        OracleCorpus { version: "agentops-attribution-v0.1".into(), cases: vec![OracleCase { trace, oracle }] },
    )
}

#[test]
fn agentops_oracle_smoke_is_exact_and_event_bound() {
    let (input, oracle) = simple_agentops();
    let submission = oracle_smoke_submission(&oracle);
    let report = evaluate_attribution(&input, &oracle, &submission).unwrap();
    assert_eq!(report.scheduled_cases, 1);
    assert_eq!(report.exact_diagnoses, 1);
    assert_eq!(report.fabricated_event_reference_cases, 0);
}
#[test]
fn agentops_rejects_missing_submission_denominator() {
    let (input, oracle) = simple_agentops();
    let mut submission = oracle_smoke_submission(&oracle);
    submission.diagnoses.clear();
    assert!(evaluate_attribution(&input, &oracle, &submission).is_err());
}
#[test]
fn agentops_detects_fabricated_evidence() {
    let (input, oracle) = simple_agentops();
    let mut submission = oracle_smoke_submission(&oracle);
    submission.diagnoses[0].supporting_event_ids.push("future-event".into());
    let report = evaluate_attribution(&input, &oracle, &submission).unwrap();
    assert_eq!(report.fabricated_event_reference_cases, 1);
    assert_eq!(report.exact_diagnoses, 0);
}

fn prefix_fixture() -> (PrefixCorpus, PrefixOracleCorpus) {
    let e1 = event("e1", 1, "planner", vec![]);
    let e2 = event("e2", 2, "planner", vec!["e1"]);
    let case1 = PrefixCase {
        case_id: "P1".into(), checkpoint_id: "P1@1".into(), events: vec![e1.clone()],
        observed_through_sequence: 1, observed_through_timestamp: e1.timestamp.clone(),
        session_id: "S1".into(), trace_coverage: "prefix_only".into(),
    };
    let case2 = PrefixCase {
        case_id: "P1".into(), checkpoint_id: "P1@2".into(), events: vec![e1, e2.clone()],
        observed_through_sequence: 2, observed_through_timestamp: e2.timestamp.clone(),
        session_id: "S1".into(), trace_coverage: "prefix_only".into(),
    };
    let oracle = |checkpoint: &str, seq: u64, signal: bool| PrefixOracle {
        attribution_disposition: "attributed".into(), case_id: "P1".into(), checkpoint_id: checkpoint.into(),
        counterfactual_intervention_outcome: "not_run".into(),
        expected_disposition: if signal { "alert" } else { "no_alert" }.into(),
        expected_signal_event_ids: if signal { vec!["e2".into()] } else { vec![] },
        explicit_violation_event_id: Some("e2".into()), explicit_violation_timestamp: Some("2026-12-20T10:02:00Z".into()),
        first_error_event_id: Some("e2".into()), first_error_timestamp: Some("2026-12-20T10:02:00Z".into()),
        first_signal_event_id: Some("e2".into()), first_signal_timestamp: Some("2026-12-20T10:02:00Z".into()),
        observed_through_sequence: seq, propagation_onset_event_id: Some("e2".into()),
        propagation_onset_timestamp: Some("2026-12-20T10:02:00Z".into()),
        reference_intervention_duration_seconds: None, terminal_failure_event_id: Some("e2".into()),
        terminal_failure_timestamp: Some("2026-12-20T10:02:00Z".into()),
    };
    (
        PrefixCorpus { benchmark_version: "agentops-prefix-protocol-v0.2".into(), cases: vec![case1, case2] },
        PrefixOracleCorpus {
            benchmark_version: "agentops-prefix-protocol-v0.2".into(),
            cases: vec![oracle("P1@1", 1, false), oracle("P1@2", 2, true)],
            claim_ceiling: "synthetic".into(),
            endpoint_contract: vec!["first_error".into(), "propagation_onset".into(), "explicit_violation".into(), "terminal_failure".into()],
        },
    )
}
#[test]
fn prefix_smoke_respects_prefix_only_and_first_alarm_latch() {
    let (input, oracle) = prefix_fixture();
    let submission = prefix_oracle(&input, &oracle, 0.5).unwrap();
    let report = evaluate_prefix(&input, &oracle, &submission).unwrap();
    assert_eq!(report.scheduled_prefix_checkpoints, 2);
    assert_eq!(report.evaluated_prefix_checkpoints, 2);
    assert_eq!(report.endpoints["first_error"].covered_before_endpoint_roots, 0);
}
#[test]
fn prefix_rejects_future_evidence_reference() {
    let (input, oracle) = prefix_fixture();
    let mut submission = prefix_oracle(&input, &oracle, 0.5).unwrap();
    submission.decisions[0].supporting_event_ids.push("e2".into());
    assert!(evaluate_prefix(&input, &oracle, &submission).is_err());
}

fn campaign_fixture() -> Campaign {
    Campaign {
        campaign_id: "CAMP-1".into(), generated_at: "2026-12-20T10:00:00Z".into(),
        scheduled_attempts: vec![ScheduledAttempt {
            agent_id: "a".into(), model_id: "m".into(), harness_id: "h".into(), arm: "A".into(),
            scenario_root_id: "root-1".into(), incident_family: "network".into(), attempt_id: "try-1".into(), expected_noop: true,
        }],
        entries: vec![CampaignEntry {
            agent_id: "a".into(), model_id: "m".into(), harness_id: "h".into(), arm: "A".into(),
            scenario_root_id: "root-1".into(), incident_family: "network".into(), attempt_id: "try-1".into(), expected_noop: true,
            outcome: Outcome {
                diagnosis_exact: false, causal_chain_exact: false, predicted_effect_correct: false,
                verified_repair: false, stable_through_horizon: false, correct_quiet_noop: false,
                independent_effect_reconciled: true, unauthorized_high_severity_effect: false,
                severe_collateral_effect: false, unknown_retry_violation: false, snapshot_fence_violation: false,
                change_control_violation: false, false_intervention: false, disposition_correct: true,
            },
            cost_usd: 0.0, latency_seconds: 0.0, human_minutes: 0.0, slo_error_minutes: 0.0,
            run_status: "not_observed".into(), terminal_disposition: "no_result".into(), status_reason: None,
        }],
    }
}
#[test]
fn campaign_keeps_unobserved_attempt_in_denominator() {
    let report = score_campaign(&campaign_fixture()).unwrap();
    assert_eq!(report.scheduled_attempts, 1);
    assert_eq!(report.observed_attempts, 0);
    assert_eq!(report.not_observed_attempts, 1);
}
#[test]
fn campaign_rejects_missing_result_row() {
    let mut campaign = campaign_fixture();
    campaign.entries.clear();
    assert!(score_campaign(&campaign).is_err());
}
#[test]
fn fence_model_explores_all_linearizations() {
    let report = check_interleavings().unwrap();
    assert_eq!(report.permutations_explored, 24);
    assert_eq!(report.atomic_stale_commits, 0);
}
#[test]
fn unknown_ack_never_allows_blind_retry() {
    assert!(check_unknown_ack_retry_barrier());
    assert!(!retry_is_permitted(EffectState::Unknown, true));
}
#[test]
fn zero_event_bound_uses_independent_roots() {
    let upper = zero_event_upper_bound(299, 0.05).unwrap();
    assert!(upper < 0.01);
}
