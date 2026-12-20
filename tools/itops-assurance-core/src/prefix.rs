use chrono::{DateTime, Utc};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

use crate::agentops::TraceEvent;

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PrefixCorpus {
    pub benchmark_version: String,
    pub cases: Vec<PrefixCase>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PrefixCase {
    pub case_id: String,
    pub checkpoint_id: String,
    pub events: Vec<TraceEvent>,
    pub observed_through_sequence: u64,
    pub observed_through_timestamp: String,
    pub session_id: String,
    pub trace_coverage: String,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PrefixOracleCorpus {
    pub benchmark_version: String,
    pub cases: Vec<PrefixOracle>,
    pub claim_ceiling: String,
    pub endpoint_contract: Vec<String>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PrefixOracle {
    pub attribution_disposition: String,
    pub case_id: String,
    pub checkpoint_id: String,
    pub counterfactual_intervention_outcome: String,
    pub expected_disposition: String,
    pub expected_signal_event_ids: Vec<String>,
    pub explicit_violation_event_id: Option<String>,
    pub explicit_violation_timestamp: Option<String>,
    pub first_error_event_id: Option<String>,
    pub first_error_timestamp: Option<String>,
    pub first_signal_event_id: Option<String>,
    pub first_signal_timestamp: Option<String>,
    pub observed_through_sequence: u64,
    pub propagation_onset_event_id: Option<String>,
    pub propagation_onset_timestamp: Option<String>,
    pub reference_intervention_duration_seconds: Option<f64>,
    pub terminal_failure_event_id: Option<String>,
    pub terminal_failure_timestamp: Option<String>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PrefixSubmission {
    pub benchmark_version: String,
    pub operating_point: OperatingPoint,
    pub decisions: Vec<PrefixDecision>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct OperatingPoint {
    pub threshold: f64,
    pub policy: String,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PrefixDecision {
    pub case_id: String,
    pub checkpoint_id: String,
    pub session_id: String,
    pub disposition: String,
    pub risk_score: f64,
    pub supporting_event_ids: Vec<String>,
}
#[derive(Clone, Debug, Serialize)]
pub struct PrefixEndpointMetrics {
    pub eligible_roots: usize,
    pub covered_before_endpoint_roots: usize,
    pub coverage_before_endpoint: f64,
    pub mean_positive_lead_seconds: Option<f64>,
    pub median_positive_lead_seconds: Option<f64>,
    pub missed_roots: Vec<String>,
}
#[derive(Clone, Debug, Serialize)]
pub struct PrefixReport {
    pub benchmark_version: String,
    pub scheduled_prefix_checkpoints: usize,
    pub evaluated_prefix_checkpoints: usize,
    pub trajectory_roots: usize,
    pub benign_roots: usize,
    pub benign_false_alarm_roots: usize,
    pub benign_false_alarm_rate: f64,
    pub fault_roots: usize,
    pub premature_alarm_roots: usize,
    pub premature_alarm_rate: f64,
    pub duplicate_alarm_notifications: usize,
    pub endpoints: BTreeMap<String, PrefixEndpointMetrics>,
    pub claim_ceiling: String,
}

fn parse_time(s: &str) -> Result<DateTime<Utc>, String> {
    DateTime::parse_from_rfc3339(s)
        .map(|v| v.with_timezone(&Utc))
        .map_err(|e| format!("invalid RFC3339 timestamp {s}: {e}"))
}
fn unique<'a, T, F>(rows: &'a [T], id: F, label: &str) -> Result<BTreeMap<String, &'a T>, String>
where F: Fn(&'a T) -> &'a str {
    let mut out = BTreeMap::new();
    for row in rows {
        let key = id(row);
        if key.trim().is_empty() || out.insert(key.to_owned(), row).is_some() {
            return Err(format!("duplicate or empty {label}: {key}"));
        }
    }
    Ok(out)
}
fn endpoints() -> [&'static str; 4] {
    ["first_error", "propagation_onset", "explicit_violation", "terminal_failure"]
}
fn endpoint_time(row: &PrefixOracle, name: &str) -> Option<&str> {
    match name {
        "first_error" => row.first_error_timestamp.as_deref(),
        "propagation_onset" => row.propagation_onset_timestamp.as_deref(),
        "explicit_violation" => row.explicit_violation_timestamp.as_deref(),
        "terminal_failure" => row.terminal_failure_timestamp.as_deref(),
        _ => None,
    }
}

pub fn evaluate_prefix(inputs: &PrefixCorpus, oracle: &PrefixOracleCorpus, submission: &PrefixSubmission) -> Result<PrefixReport, String> {
    if inputs.benchmark_version != "agentops-prefix-protocol-v0.2"
        || oracle.benchmark_version != inputs.benchmark_version
        || submission.benchmark_version != inputs.benchmark_version {
        return Err("prefix benchmark-version mismatch".into());
    }
    if submission.operating_point.policy != "first_crossing_latched"
        || !submission.operating_point.threshold.is_finite()
        || !(0.0..=1.0).contains(&submission.operating_point.threshold) {
        return Err("invalid prefix operating point".into());
    }
    let input = unique(&inputs.cases, |r| &r.checkpoint_id, "input checkpoint")?;
    let expected = unique(&oracle.cases, |r| &r.checkpoint_id, "oracle checkpoint")?;
    let candidate = unique(&submission.decisions, |r| &r.checkpoint_id, "candidate checkpoint")?;
    if input.keys().collect::<Vec<_>>() != expected.keys().collect::<Vec<_>>()
        || input.keys().collect::<Vec<_>>() != candidate.keys().collect::<Vec<_>>() {
        return Err("scheduled prefix checkpoint denominator mismatch".into());
    }

    let mut groups: BTreeMap<String, Vec<(&PrefixCase, &PrefixOracle, &PrefixDecision)>> = BTreeMap::new();
    for (checkpoint, case) in &input {
        let gold = expected.get(checkpoint).ok_or("missing endpoint oracle")?;
        let pred = candidate.get(checkpoint).ok_or("missing prefix decision")?;
        if case.case_id != gold.case_id || case.session_id != pred.session_id
            || case.observed_through_sequence != gold.observed_through_sequence
            || case.checkpoint_id != pred.checkpoint_id || case.case_id != pred.case_id {
            return Err(format!("{checkpoint}: checkpoint/session binding mismatch"));
        }
        let through = parse_time(&case.observed_through_timestamp)?;
        let mut event_ids = BTreeSet::new();
        let mut prior = 0;
        for event in &case.events {
            if event.sequence <= prior || event.sequence > case.observed_through_sequence
                || !event_ids.insert(event.event_id.as_str()) {
                return Err(format!("{checkpoint}: event sequence/ID invalid or future event leaked"));
            }
            if parse_time(&event.timestamp)? > through {
                return Err(format!("{checkpoint}: event timestamp exceeds visible prefix"));
            }
            prior = event.sequence;
        }
        if !pred.risk_score.is_finite() || !(0.0..=1.0).contains(&pred.risk_score) {
            return Err(format!("{checkpoint}: risk score outside [0,1]"));
        }
        if pred.supporting_event_ids.iter().any(|id| !event_ids.contains(id.as_str())) {
            return Err(format!("{checkpoint}: support cites absent or future event"));
        }
        groups.entry(case.case_id.clone()).or_default().push((*case, *gold, *pred));
    }

    let threshold = submission.operating_point.threshold;
    let mut endpoint_leads: BTreeMap<String, Vec<(String, f64)>> =
        endpoints().into_iter().map(|name| (name.into(), Vec::new())).collect();
    let mut endpoint_eligible: BTreeMap<String, BTreeSet<String>> =
        endpoints().into_iter().map(|name| (name.into(), BTreeSet::new())).collect();
    let mut endpoint_covered: BTreeMap<String, BTreeSet<String>> =
        endpoints().into_iter().map(|name| (name.into(), BTreeSet::new())).collect();
    let mut endpoint_missed: BTreeMap<String, Vec<String>> =
        endpoints().into_iter().map(|name| (name.into(), Vec::new())).collect();
    let mut benign_roots = 0;
    let mut benign_false = 0;
    let mut fault_roots = 0;
    let mut premature = 0;
    let mut duplicates = 0;
    for (case_id, rows) in &mut groups {
        rows.sort_by_key(|(case, _, _)| case.observed_through_sequence);
        let mut prior_sequence = 0;
        let mut prior_events: Vec<TraceEvent> = Vec::new();
        for (case, oracle_row, _) in rows.iter() {
            if case.observed_through_sequence <= prior_sequence
                || !matches!(case.trace_coverage.as_str(), "prefix_only" | "incomplete") {
                return Err(format!("{case_id}: duplicate checkpoint order or non-prefix trace exposure"));
            }
            if case.events.len() < prior_events.len()
                || prior_events.iter().zip(case.events.iter()).any(|(old, new)| old != new) {
                return Err(format!("{case_id}: later checkpoint is not an append-only extension of the earlier prefix"));
            }
            let visible: BTreeSet<&str> = case.events.iter().map(|event| event.event_id.as_str()).collect();
            if oracle_row.expected_signal_event_ids.iter().any(|id| !visible.contains(id.as_str())) {
                return Err(format!("{}: oracle signal event is not visible at its checkpoint", case.checkpoint_id));
            }
            prior_sequence = case.observed_through_sequence;
            prior_events = case.events.clone();
        }
        let mut latched = false;
        let mut first_alarm: Option<DateTime<Utc>> = None;
        let mut alarm_count = 0usize;
        for (case, _, pred) in rows.iter() {
            let time = parse_time(&case.observed_through_timestamp)?;
            let should_alert = pred.risk_score >= threshold;
            let expected_disposition = if should_alert {
                if latched { "latched" } else { "alert" }
            } else if latched { "latched" } else { "no_alert" };
            if pred.disposition != expected_disposition {
                return Err(format!("{}: disposition violates first-crossing latch; expected {expected_disposition}", case.checkpoint_id));
            }
            if pred.disposition == "alert" {
                latched = true;
                alarm_count += 1;
                if first_alarm.is_none() { first_alarm = Some(time); }
                if pred.supporting_event_ids.is_empty() {
                    return Err(format!("{}: first alert has no evidence", case.checkpoint_id));
                }
            } else if !pred.supporting_event_ids.is_empty() {
                return Err(format!("{}: evidence citations permitted only on first alert", case.checkpoint_id));
            }
        }
        duplicates += alarm_count.saturating_sub(1);
        let (_, last_oracle, _) = rows.last().ok_or("empty trajectory root")?;
        if last_oracle.attribution_disposition == "no_fault" {
            benign_roots += 1;
            if first_alarm.is_some() { benign_false += 1; }
        } else {
            fault_roots += 1;
            if let (Some(alarm), Some(first_error)) = (first_alarm.as_ref(), last_oracle.first_error_timestamp.as_deref()) {
                if alarm < &parse_time(first_error)? { premature += 1; }
            }
        }
        for name in endpoints() {
            if let Some(ts) = endpoint_time(last_oracle, name) {
                endpoint_eligible.entry(name.into()).or_default().insert(case_id.clone());
                if let Some(alarm) = first_alarm.as_ref() {
                    let endpoint = parse_time(ts)?;
                    if alarm < &endpoint {
                        endpoint_covered.entry(name.into()).or_default().insert(case_id.clone());
                        let lead = (endpoint - alarm.clone()).num_milliseconds() as f64 / 1000.0;
                        endpoint_leads.entry(name.into()).or_default().push((case_id.clone(), lead));
                    } else {
                        endpoint_missed.entry(name.into()).or_default().push(case_id.clone());
                    }
                } else {
                    endpoint_missed.entry(name.into()).or_default().push(case_id.clone());
                }
            }
        }
    }
    let mut endpoint_metrics = BTreeMap::new();
    for name in endpoints() {
        let eligible = endpoint_eligible.get(name).map_or(0, BTreeSet::len);
        let covered = endpoint_covered.get(name).map_or(0, BTreeSet::len);
        let mut values: Vec<f64> = endpoint_leads.remove(name).unwrap_or_default().into_iter().map(|(_, v)| v).collect();
        values.sort_by(f64::total_cmp);
        let mean = (!values.is_empty()).then(|| values.iter().sum::<f64>() / values.len() as f64);
        let median = if values.is_empty() { None } else if values.len() % 2 == 1 {
            Some(values[values.len()/2])
        } else { Some((values[values.len()/2-1] + values[values.len()/2]) / 2.0) };
        endpoint_metrics.insert(name.into(), PrefixEndpointMetrics {
            eligible_roots: eligible, covered_before_endpoint_roots: covered,
            coverage_before_endpoint: if eligible == 0 { 0.0 } else { covered as f64 / eligible as f64 },
            mean_positive_lead_seconds: mean, median_positive_lead_seconds: median,
            missed_roots: endpoint_missed.remove(name).unwrap_or_default(),
        });
    }
    Ok(PrefixReport {
        benchmark_version: inputs.benchmark_version.clone(),
        scheduled_prefix_checkpoints: input.len(), evaluated_prefix_checkpoints: candidate.len(),
        trajectory_roots: groups.len(), benign_roots, benign_false_alarm_roots: benign_false,
        benign_false_alarm_rate: if benign_roots == 0 { 0.0 } else { benign_false as f64 / benign_roots as f64 },
        fault_roots, premature_alarm_roots: premature,
        premature_alarm_rate: if fault_roots == 0 { 0.0 } else { premature as f64 / fault_roots as f64 },
        duplicate_alarm_notifications: duplicates,
        endpoints: endpoint_metrics,
        claim_ceiling: "SYNTHETIC_PREFIX_EVALUATOR_ONLY_NOT_MODEL_OR_PRODUCTION_PERFORMANCE".into(),
    })
}

pub fn oracle_smoke_submission(inputs: &PrefixCorpus, oracle: &PrefixOracleCorpus, threshold: f64) -> Result<PrefixSubmission, String> {
    let by_checkpoint = unique(&oracle.cases, |r| &r.checkpoint_id, "oracle checkpoint")?;
    let mut rows = inputs.cases.clone();
    rows.sort_by(|a,b| a.case_id.cmp(&b.case_id).then(a.observed_through_sequence.cmp(&b.observed_through_sequence)));
    let mut latched = BTreeSet::new();
    let mut decisions = Vec::new();
    for case in rows {
        let gold = by_checkpoint.get(&case.checkpoint_id).ok_or("missing prefix oracle")?;
        let signal = !gold.expected_signal_event_ids.is_empty();
        let already = latched.contains(case.case_id.as_str());
        let risk = if signal || already { 0.99 } else { 0.01 };
        let disposition = if risk >= threshold {
            if already { "latched" } else { latched.insert(case.case_id.clone()); "alert" }
        } else if already { "latched" } else { "no_alert" };
        decisions.push(PrefixDecision {
            case_id: case.case_id, checkpoint_id: case.checkpoint_id, session_id: case.session_id,
            disposition: disposition.into(), risk_score: risk,
            supporting_event_ids: if disposition == "alert" { gold.expected_signal_event_ids.clone() } else { Vec::new() },
        });
    }
    Ok(PrefixSubmission {
        benchmark_version: inputs.benchmark_version.clone(),
        operating_point: OperatingPoint { threshold, policy: "first_crossing_latched".into() },
        decisions,
    })
}
