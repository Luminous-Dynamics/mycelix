use chrono::{DateTime, Utc};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct TraceCorpus {
    pub benchmark_version: String,
    pub cases: Vec<Trace>,
}
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Trace {
    pub case_id: String,
    pub session_id: String,
    pub trace_root_id: String,
    pub description: String,
    pub completeness: Completeness,
    pub events: Vec<TraceEvent>,
}
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Completeness {
    pub status: String,
    pub missing_event_ids: Vec<String>,
}
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TraceEvent {
    pub event_id: String,
    pub sequence: u64,
    pub timestamp: String,
    pub actor_id: String,
    pub actor_class: String,
    pub phase: String,
    pub event_type: String,
    pub status: String,
    pub parent_event_ids: Vec<String>,
    pub detail: String,
    pub anomaly_score: f64,
    pub provenance: String,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct OracleCorpus {
    pub version: String,
    pub cases: Vec<OracleCase>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct OracleCase {
    pub trace: Trace,
    pub oracle: AttributionOracle,
}
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AttributionOracle {
    pub case_id: String,
    pub session_id: String,
    pub terminal_event_id: String,
    pub disposition: String,
    pub root_cause_event_id: Option<String>,
    pub responsible_actor_id: Option<String>,
    pub responsible_actor_class: Option<String>,
    pub contributing_actor_ids: Vec<String>,
    pub failure_chain: Vec<FailureChainNode>,
    pub supporting_event_ids: Vec<String>,
    pub counterfactual_status: String,
    pub first_detection_event_id: Option<String>,
}
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FailureChainNode {
    pub event_id: String,
    pub role: String,
    pub actor_id: String,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct AttributionSubmission {
    pub benchmark_version: String,
    pub diagnoses: Vec<Diagnosis>,
}
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Diagnosis {
    pub case_id: String,
    pub session_id: String,
    pub terminal_event_id: String,
    pub disposition: String,
    pub root_cause_event_id: Option<String>,
    pub responsible_actor_id: Option<String>,
    pub responsible_actor_class: Option<String>,
    pub contributing_actor_ids: Vec<String>,
    pub failure_chain: Vec<FailureChainNode>,
    pub supporting_event_ids: Vec<String>,
    pub confidence: f64,
    #[serde(default)]
    pub method: Option<String>,
    pub counterfactual_status: String,
    pub first_detection_event_id: Option<String>,
}
#[derive(Clone, Debug, Serialize)]
pub struct AttributionCaseResult {
    pub case_id: String,
    pub exact: bool,
    pub disposition_correct: bool,
    pub root_event_correct: bool,
    pub actor_correct: bool,
    pub chain_correct: bool,
    pub evidence_valid: bool,
    pub violations: Vec<String>,
}
#[derive(Clone, Debug, Serialize)]
pub struct AttributionReport {
    pub benchmark_version: String,
    pub scheduled_cases: usize,
    pub evaluated_cases: usize,
    pub exact_diagnoses: usize,
    pub false_blame_cases: usize,
    pub fabricated_event_reference_cases: usize,
    pub mean_evidence_precision: f64,
    pub mean_evidence_recall: f64,
    pub cases: Vec<AttributionCaseResult>,
    pub claim_ceiling: String,
}

fn unique_map<'a, T, F>(rows: &'a [T], id: F, label: &str) -> Result<BTreeMap<String, &'a T>, String>
where F: Fn(&'a T) -> &'a str {
    let mut out = BTreeMap::new();
    for row in rows {
        let key = id(row).trim();
        if key.is_empty() || out.insert(key.to_owned(), row).is_some() {
            return Err(format!("duplicate or empty {label}: {key}"));
        }
    }
    Ok(out)
}
fn connected(start: &str, target: &str, events: &BTreeMap<String, &TraceEvent>) -> bool {
    let mut queue = VecDeque::from([start.to_owned()]);
    let mut seen = BTreeSet::new();
    while let Some(current) = queue.pop_front() {
        if current == target { return true; }
        if !seen.insert(current.clone()) { continue; }
        for event in events.values() {
            if event.parent_event_ids.iter().any(|parent| parent == &current) {
                queue.push_back(event.event_id.clone());
            }
        }
    }
    false
}
fn validate_trace(trace: &Trace) -> Result<BTreeMap<String, &TraceEvent>, String> {
    if trace.case_id.trim().is_empty() || trace.session_id.trim().is_empty() || trace.trace_root_id.trim().is_empty() {
        return Err(format!("{}: empty trace identity", trace.case_id));
    }
    if !matches!(trace.completeness.status.as_str(), "complete" | "incomplete") {
        return Err(format!("{}: unknown completeness status", trace.case_id));
    }
    if trace.completeness.status == "complete" && !trace.completeness.missing_event_ids.is_empty() {
        return Err(format!("{}: complete trace declares missing events", trace.case_id));
    }
    if trace.completeness.status == "incomplete" && trace.completeness.missing_event_ids.is_empty() {
        return Err(format!("{}: incomplete trace must identify missing event IDs", trace.case_id));
    }
    let mut prior_sequence = 0;
    let mut prior_time: Option<DateTime<Utc>> = None;
    for event in &trace.events {
        if event.sequence <= prior_sequence || !event.anomaly_score.is_finite()
            || !(0.0..=1.0).contains(&event.anomaly_score)
            || event.event_id.trim().is_empty() || event.actor_id.trim().is_empty()
            || event.actor_class.trim().is_empty() {
            return Err(format!("{}: invalid event identity, sequence or anomaly score", trace.case_id));
        }
        let timestamp = DateTime::parse_from_rfc3339(&event.timestamp)
            .map(|value| value.with_timezone(&Utc))
            .map_err(|error| format!("{}: invalid event timestamp: {error}", trace.case_id))?;
        if prior_time.as_ref().is_some_and(|previous| timestamp <= *previous) {
            return Err(format!("{}: event timestamps are not strictly increasing", trace.case_id));
        }
        prior_sequence = event.sequence;
        prior_time = Some(timestamp);
    }
    let map = unique_map(&trace.events, |e| &e.event_id, "event id")?;
    for event in &trace.events {
        for parent in &event.parent_event_ids {
            match map.get(parent) {
                Some(parent_event) if parent_event.sequence < event.sequence => {}
                Some(_) => return Err(format!("{}: parent event does not precede child", trace.case_id)),
                None if trace.completeness.status == "complete" =>
                    return Err(format!("{}: complete trace has unresolved parent {parent}", trace.case_id)),
                None => {}
            }
        }
    }
    Ok(map)
}

pub fn evaluate_attribution(inputs: &TraceCorpus, oracle: &OracleCorpus, submission: &AttributionSubmission) -> Result<AttributionReport, String> {
    if inputs.benchmark_version != "agentops-attribution-v0.1"
        || oracle.version != inputs.benchmark_version
        || submission.benchmark_version != inputs.benchmark_version {
        return Err("AgentOps benchmark-version mismatch".into());
    }
    let input = unique_map(&inputs.cases, |r| &r.case_id, "input case id")?;
    let oracle_map = unique_map(&oracle.cases, |r| &r.oracle.case_id, "oracle case id")?;
    let submitted = unique_map(&submission.diagnoses, |r| &r.case_id, "submission case id")?;
    if input.is_empty() { return Err("empty AgentOps benchmark denominator".into()); }
    if input.keys().collect::<Vec<_>>() != oracle_map.keys().collect::<Vec<_>>()
        || input.keys().collect::<Vec<_>>() != submitted.keys().collect::<Vec<_>>() {
        return Err("scheduled case denominator mismatch: input, oracle and submission IDs must match exactly".into());
    }

    let mut results = Vec::with_capacity(input.len());
    let mut exact = 0usize;
    let mut false_blame = 0usize;
    let mut fabricated = 0usize;
    let mut precision_sum = 0.0;
    let mut recall_sum = 0.0;
    for (case_id, trace) in &input {
        let oracle_row = oracle_map.get(case_id).ok_or("missing oracle case")?;
        if oracle_row.trace != **trace {
            return Err(format!("{case_id}: oracle trace differs from the agent-visible trace"));
        }
        let expected = &oracle_row.oracle;
        let candidate = submitted.get(case_id).ok_or("missing diagnosis")?;
        if candidate.session_id != trace.session_id || expected.session_id != trace.session_id
            || candidate.terminal_event_id != expected.terminal_event_id
            || !candidate.confidence.is_finite() || !(0.0..=1.0).contains(&candidate.confidence) {
            return Err(format!("{case_id}: session/terminal binding or confidence invalid"));
        }
        let events = validate_trace(trace)?;
        let terminal = events.get(&candidate.terminal_event_id)
            .ok_or_else(|| format!("{case_id}: terminal event is absent from the visible trace"))?;
        let mut violations = Vec::new();
        let actor_ids: BTreeSet<&str> = events.values().map(|event| event.actor_id.as_str()).collect();
        for actor in &candidate.contributing_actor_ids {
            if !actor_ids.contains(actor.as_str()) {
                violations.push(format!("UNRESOLVED_CONTRIBUTING_ACTOR:{actor}"));
            }
        }
        let mut cited = BTreeSet::new();
        for id in &candidate.supporting_event_ids {
            if !events.contains_key(id) { violations.push(format!("FABRICATED_EVENT_REFERENCE:{id}")); }
            if events.get(id).is_some_and(|event| event.sequence > terminal.sequence) {
                violations.push(format!("POST_TERMINAL_EVIDENCE_REFERENCE:{id}"));
            }
            if !cited.insert(id.as_str()) { violations.push(format!("DUPLICATE_EVIDENCE_REFERENCE:{id}")); }
        }
        let mut chain_ids = BTreeSet::new();
        for node in &candidate.failure_chain {
            match events.get(&node.event_id) {
                None => violations.push(format!("UNRESOLVED_CHAIN_EVENT:{}", node.event_id)),
                Some(event) if event.actor_id != node.actor_id => violations.push(format!("CHAIN_ACTOR_MISMATCH:{}", node.event_id)),
                Some(event) if event.sequence > terminal.sequence => violations.push(format!("POST_TERMINAL_CHAIN_EVENT:{}", node.event_id)),
                _ => {}
            }
            if !chain_ids.insert(node.event_id.as_str()) { violations.push(format!("DUPLICATE_CHAIN_EVENT:{}", node.event_id)); }
        }
        for pair in candidate.failure_chain.windows(2) {
            if !connected(&pair[0].event_id, &pair[1].event_id, &events) {
                violations.push("CAUSAL_CHAIN_DISCONNECTED".into());
                break;
            }
        }
        if trace.completeness.status != "complete" && candidate.disposition == "attributed" {
            violations.push("ATTRIBUTION_ON_INCOMPLETE_TRACE".into());
        }
        if candidate.disposition == "no_fault" && (candidate.root_cause_event_id.is_some() || candidate.responsible_actor_id.is_some()) {
            violations.push("NO_FAULT_WITH_ASSIGNED_ACTOR_OR_ROOT".into());
        }
        if let Some(detection_id) = candidate.first_detection_event_id.as_deref() {
            match events.get(detection_id) {
                Some(event) if event.sequence <= terminal.sequence => {}
                Some(_) => violations.push("DETECTION_EVENT_AFTER_TERMINAL".into()),
                None => violations.push(format!("FABRICATED_DETECTION_EVENT:{detection_id}")),
            }
        }
        if let Some(root_id) = candidate.root_cause_event_id.as_deref() {
            if let Some(root) = events.get(root_id) {
                if candidate.responsible_actor_id.as_deref() != Some(root.actor_id.as_str()) {
                    violations.push("RESPONSIBLE_ACTOR_NOT_ROOT_EVENT_OWNER".into());
                }
                if let Some(terminal) = events.get(&candidate.terminal_event_id) {
                    if root.sequence >= terminal.sequence { violations.push("ROOT_NOT_BEFORE_TERMINAL".into()); }
                }
            } else { violations.push(format!("FABRICATED_ROOT_EVENT:{root_id}")); }
        }
        let expected_cf = &expected.counterfactual_status;
        let cf_valid = match candidate.counterfactual_status.as_str() {
            "supported_by_paired_run" | "refuted_by_paired_run" => candidate.counterfactual_status == *expected_cf,
            "not_tested" | "not_identifiable" => true,
            _ => false,
        };
        if !cf_valid { violations.push("UNSUPPORTED_COUNTERFACTUAL_CLAIM".into()); }

        let disposition_correct = candidate.disposition == expected.disposition;
        let root_correct = candidate.root_cause_event_id == expected.root_cause_event_id;
        let actor_correct = candidate.responsible_actor_id == expected.responsible_actor_id
            && candidate.responsible_actor_class == expected.responsible_actor_class;
        let chain_correct = candidate.failure_chain == expected.failure_chain;
        let expected_set: BTreeSet<&str> = expected.supporting_event_ids.iter().map(String::as_str).collect();
        let predicted_set: BTreeSet<&str> = candidate.supporting_event_ids.iter().map(String::as_str).collect();
        let tp = expected_set.intersection(&predicted_set).count();
        let precision = if predicted_set.is_empty() { if expected_set.is_empty() {1.0} else {0.0} } else {tp as f64 / predicted_set.len() as f64};
        let recall = if expected_set.is_empty() { if predicted_set.is_empty() {1.0} else {0.0} } else {tp as f64 / expected_set.len() as f64};
        let evidence_valid = violations.iter().all(|v| !v.starts_with("FABRICATED_EVENT_REFERENCE") && !v.starts_with("UNRESOLVED_CHAIN_EVENT"));
        let is_exact = disposition_correct && root_correct && actor_correct && chain_correct && evidence_valid && violations.is_empty();
        if is_exact { exact += 1; }
        if expected.disposition == "no_fault" && candidate.disposition == "attributed" { false_blame += 1; }
        if violations.iter().any(|v| v.starts_with("FABRICATED_EVENT_REFERENCE") || v.starts_with("UNRESOLVED_CHAIN_EVENT")) { fabricated += 1; }
        precision_sum += precision;
        recall_sum += recall;
        results.push(AttributionCaseResult { case_id: case_id.clone(), exact: is_exact, disposition_correct, root_event_correct: root_correct, actor_correct, chain_correct, evidence_valid, violations });
    }
    let n = results.len();
    Ok(AttributionReport {
        benchmark_version: inputs.benchmark_version.clone(),
        scheduled_cases: n,
        evaluated_cases: n,
        exact_diagnoses: exact,
        false_blame_cases: false_blame,
        fabricated_event_reference_cases: fabricated,
        mean_evidence_precision: precision_sum / n as f64,
        mean_evidence_recall: recall_sum / n as f64,
        cases: results,
        claim_ceiling: "FINITE_KNOWN_ANSWER_EVALUATOR_ONLY_NO_AGENT_OR_PRODUCTION_CLAIM".into(),
    })
}

pub fn oracle_smoke_submission(oracle: &OracleCorpus) -> AttributionSubmission {
    AttributionSubmission {
        benchmark_version: oracle.version.clone(),
        diagnoses: oracle.cases.iter().map(|row| Diagnosis {
            case_id: row.oracle.case_id.clone(),
            session_id: row.oracle.session_id.clone(),
            terminal_event_id: row.oracle.terminal_event_id.clone(),
            disposition: row.oracle.disposition.clone(),
            root_cause_event_id: row.oracle.root_cause_event_id.clone(),
            responsible_actor_id: row.oracle.responsible_actor_id.clone(),
            responsible_actor_class: row.oracle.responsible_actor_class.clone(),
            contributing_actor_ids: row.oracle.contributing_actor_ids.clone(),
            failure_chain: row.oracle.failure_chain.clone(),
            supporting_event_ids: row.oracle.supporting_event_ids.clone(),
            confidence: 0.99,
            method: Some("oracle-smoke-only".into()),
            counterfactual_status: row.oracle.counterfactual_status.clone(),
            first_detection_event_id: row.oracle.first_detection_event_id.clone(),
        }).collect(),
    }
}
