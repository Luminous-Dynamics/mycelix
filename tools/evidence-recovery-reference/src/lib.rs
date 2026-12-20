#![forbid(unsafe_code)]

//! Exact bounded reference solver for minimum independent evidence-recovery plans.
//!
//! This crate consumes owner-resolved proof obligations and candidate metadata.
//! It does not authenticate those inputs, acquire evidence, qualify a claim,
//! update a ledger, or authorize an external effect.

use std::collections::{BTreeMap, BTreeSet};

pub const PLAN_DISPOSITION: &str = "PLAN_ONLY_EVIDENCE_NOT_YET_QUALIFIED_NO_ACTION_AUTHORIZED";
pub const MAX_EXACT_CANDIDATES: usize = 16;

#[derive(Clone, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub struct DecisionBinding {
    pub subject_version: String,
    pub claim_predicate_digest: String,
    pub scope_digest: String,
    pub action_denominator_digest: String,
    pub frontier_digest: String,
    pub profile_digest: String,
    pub policy_epoch: u64,
    pub identity_epoch: u64,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ObligationExpr {
    Atom(String),
    All(Vec<ObligationExpr>),
    Any(Vec<ObligationExpr>),
}

impl ObligationExpr {
    fn collect_atoms(&self, out: &mut BTreeSet<String>) -> Result<(), String> {
        match self {
            Self::Atom(id) => {
                if id.trim().is_empty() {
                    return Err("obligation atom ID is empty".to_owned());
                }
                if !out.insert(id.clone()) {
                    return Err(format!("duplicate obligation atom '{id}'"));
                }
            }
            Self::All(items) | Self::Any(items) => {
                if items.is_empty() {
                    return Err("All/Any obligation expressions cannot be empty".to_owned());
                }
                for item in items {
                    item.collect_atoms(out)?;
                }
            }
        }
        Ok(())
    }

    fn satisfied_by(&self, covered: &BTreeSet<String>) -> bool {
        match self {
            Self::Atom(id) => covered.contains(id),
            Self::All(items) => items.iter().all(|item| item.satisfied_by(covered)),
            Self::Any(items) => items.iter().any(|item| item.satisfied_by(covered)),
        }
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CandidateAssessment {
    Admissible,
    Blocked(String),
    Unknown(String),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineageClosure {
    Complete,
    Incomplete,
    Unknown,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CandidateKind {
    AlreadyAvailable,
    AcquisitionTask,
}

#[derive(Clone, Debug, Default, Eq, PartialEq, Ord, PartialOrd)]
pub struct CostVector {
    pub acquisition_cost_minor: u64,
    pub delay_ms: u64,
    pub bytes: u64,
    pub verifier_cpu_ms: u64,
    pub human_review_minutes: u64,
    pub trust_root_dependencies: u64,
    pub correction_exposure: u64,
}

impl CostVector {
    fn checked_add(&self, other: &Self) -> Option<Self> {
        Some(Self {
            acquisition_cost_minor: self
                .acquisition_cost_minor
                .checked_add(other.acquisition_cost_minor)?,
            delay_ms: self.delay_ms.checked_add(other.delay_ms)?,
            bytes: self.bytes.checked_add(other.bytes)?,
            verifier_cpu_ms: self.verifier_cpu_ms.checked_add(other.verifier_cpu_ms)?,
            human_review_minutes: self
                .human_review_minutes
                .checked_add(other.human_review_minutes)?,
            trust_root_dependencies: self
                .trust_root_dependencies
                .checked_add(other.trust_root_dependencies)?,
            correction_exposure: self
                .correction_exposure
                .checked_add(other.correction_exposure)?,
        })
    }

    fn within(&self, budget: &ResourceBudget) -> bool {
        budget
            .acquisition_cost_minor
            .is_none_or(|v| self.acquisition_cost_minor <= v)
            && budget.delay_ms.is_none_or(|v| self.delay_ms <= v)
            && budget.bytes.is_none_or(|v| self.bytes <= v)
            && budget
                .verifier_cpu_ms
                .is_none_or(|v| self.verifier_cpu_ms <= v)
            && budget
                .human_review_minutes
                .is_none_or(|v| self.human_review_minutes <= v)
            && budget
                .trust_root_dependencies
                .is_none_or(|v| self.trust_root_dependencies <= v)
            && budget
                .correction_exposure
                .is_none_or(|v| self.correction_exposure <= v)
    }

    fn dominates(&self, other: &Self) -> bool {
        let le = self.acquisition_cost_minor <= other.acquisition_cost_minor
            && self.delay_ms <= other.delay_ms
            && self.bytes <= other.bytes
            && self.verifier_cpu_ms <= other.verifier_cpu_ms
            && self.human_review_minutes <= other.human_review_minutes
            && self.trust_root_dependencies <= other.trust_root_dependencies
            && self.correction_exposure <= other.correction_exposure;
        let lt = self.acquisition_cost_minor < other.acquisition_cost_minor
            || self.delay_ms < other.delay_ms
            || self.bytes < other.bytes
            || self.verifier_cpu_ms < other.verifier_cpu_ms
            || self.human_review_minutes < other.human_review_minutes
            || self.trust_root_dependencies < other.trust_root_dependencies
            || self.correction_exposure < other.correction_exposure;
        le && lt
    }
}

#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct ResourceBudget {
    pub acquisition_cost_minor: Option<u64>,
    pub delay_ms: Option<u64>,
    pub bytes: Option<u64>,
    pub verifier_cpu_ms: Option<u64>,
    pub human_review_minutes: Option<u64>,
    pub trust_root_dependencies: Option<u64>,
    pub correction_exposure: Option<u64>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Candidate {
    pub candidate_id: String,
    pub kind: CandidateKind,
    pub covers_atoms: BTreeSet<String>,
    pub binding: DecisionBinding,
    pub obligation_plan_digest: String,
    pub claim_set_digest: String,
    pub lineage_graph_digest: String,
    pub assessment: CandidateAssessment,
    pub lineage_closure: LineageClosure,
    pub source_class: String,
    pub provenance_roots: BTreeSet<String>,
    pub failure_domains: BTreeSet<String>,
    pub prerequisites: BTreeSet<String>,
    pub mutually_exclusive: BTreeSet<String>,
    pub cost: CostVector,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct IndependenceRule {
    pub atom_id: String,
    pub min_independent_sources: usize,
    pub distinct_source_classes: bool,
    pub required_source_classes: BTreeSet<String>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RecoveryInput {
    pub decision_id: String,
    pub obligation_plan_digest: String,
    pub claim_set_digest: String,
    pub binding: DecisionBinding,
    pub failure_scenario_id: String,
    pub failure_graph_digest: String,
    pub failed_domains: BTreeSet<String>,
    pub obligations: ObligationExpr,
    pub independence_rules: Vec<IndependenceRule>,
    pub candidates: Vec<Candidate>,
    pub resource_budget: ResourceBudget,
    pub max_candidates: usize,
    pub max_search_states: u64,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ScreeningDisposition {
    Selectable,
    Blocked,
    Unknown,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CandidateScreening {
    pub candidate_id: String,
    pub disposition: ScreeningDisposition,
    pub reasons: Vec<String>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RecoveryPlan {
    pub candidate_ids: Vec<String>,
    pub cost: CostVector,
    pub obligation_witnesses: BTreeMap<String, Vec<String>>,
    pub independence_witnesses: BTreeMap<String, Vec<String>>,
    pub shared_failure_domains: BTreeMap<String, Vec<String>>,
    pub shared_provenance_roots: BTreeMap<String, Vec<String>>,
    pub plan_disposition: &'static str,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RecoveryReport {
    pub decision_id: String,
    pub obligation_plan_digest: String,
    pub claim_set_digest: String,
    pub failure_scenario_id: String,
    pub failure_graph_digest: String,
    pub minimum_acquisition_cost_minor: u64,
    pub minimum_cost_sets: Vec<RecoveryPlan>,
    pub minimum_cardinality: usize,
    pub minimum_cardinality_sets: Vec<RecoveryPlan>,
    /// One representative plan per non-dominated exact cost vector.
    pub pareto_frontier: Vec<RecoveryPlan>,
    pub screened_candidates: Vec<CandidateScreening>,
    pub explored_states: u64,
    pub optimality_proven: bool,
    pub plan_disposition: &'static str,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RecoveryResult {
    Optimal(RecoveryReport),
    NoAdmissibleRecoveryPlan {
        decision_id: String,
        required_obligation_atoms: Vec<String>,
        screened_candidates: Vec<CandidateScreening>,
        reasons: Vec<String>,
        explored_states: u64,
        optimality_proven: bool,
        plan_disposition: &'static str,
    },
    SearchLimitReached {
        decision_id: String,
        screened_candidates: Vec<CandidateScreening>,
        explored_states: u64,
        max_search_states: u64,
        selectable_candidates: usize,
        reason: String,
        optimality_proven: bool,
        plan_disposition: &'static str,
    },
    InvalidInput(String),
}

#[derive(Clone, Debug)]
struct FeasibleSelection {
    indexes: Vec<usize>,
    cost: CostVector,
    coverage: BTreeMap<String, Vec<String>>,
    independence: BTreeMap<String, Vec<String>>,
    shared_domains: BTreeMap<String, Vec<String>>,
    shared_roots: BTreeMap<String, Vec<String>>,
}

#[derive(Default)]
struct SearchState {
    explored: u64,
    exceeded: bool,
    feasible: Vec<FeasibleSelection>,
}

pub fn solve(input: &RecoveryInput) -> RecoveryResult {
    if let Err(error) = validate_input(input) {
        return RecoveryResult::InvalidInput(error);
    }

    let mut screened = Vec::new();
    let mut selectable: Vec<&Candidate> = Vec::new();
    for candidate in &input.candidates {
        let result = screen_candidate(candidate, input);
        if result.disposition == ScreeningDisposition::Selectable {
            selectable.push(candidate);
        }
        screened.push(result);
    }
    screened.sort_by(|a, b| a.candidate_id.cmp(&b.candidate_id));
    selectable.sort_by(|a, b| a.candidate_id.cmp(&b.candidate_id));

    if selectable.len() > input.max_candidates || selectable.len() > MAX_EXACT_CANDIDATES {
        return RecoveryResult::SearchLimitReached {
            decision_id: input.decision_id.clone(),
            screened_candidates: screened,
            explored_states: 0,
            max_search_states: input.max_search_states,
            selectable_candidates: selectable.len(),
            reason: format!(
                "selectable candidate count {} exceeds exact cap {}",
                selectable.len(),
                input.max_candidates.min(MAX_EXACT_CANDIDATES)
            ),
            optimality_proven: false,
            plan_disposition: PLAN_DISPOSITION,
        };
    }

    let mut maximum_possible_cost = CostVector::default();
    for candidate in &selectable {
        let Some(total) = maximum_possible_cost.checked_add(&candidate.cost) else {
            return RecoveryResult::InvalidInput(
                "sum of selectable candidate cost vectors overflows u64".to_owned(),
            );
        };
        maximum_possible_cost = total;
    }

    let mut state = SearchState::default();
    let mut chosen = Vec::new();
    enumerate_subsets(0, &selectable, input, &mut chosen, &mut state);
    if state.exceeded {
        return RecoveryResult::SearchLimitReached {
            decision_id: input.decision_id.clone(),
            screened_candidates: screened,
            explored_states: state.explored,
            max_search_states: input.max_search_states,
            selectable_candidates: selectable.len(),
            reason: "search-state ceiling reached before exhaustive enumeration".to_owned(),
            optimality_proven: false,
            plan_disposition: PLAN_DISPOSITION,
        };
    }

    if state.feasible.is_empty() {
        let atoms = obligation_atoms(&input.obligations).unwrap_or_default();
        let mut reasons = Vec::new();
        reasons.push("no subset satisfies the exact original obligation expression".to_owned());
        if !input.independence_rules.is_empty() {
            reasons
                .push("no subset satisfies all declared independent-source constraints".to_owned());
        }
        if selectable.is_empty() {
            reasons.push("no candidate passed the owner-evidence admissibility screen".to_owned());
        }
        return RecoveryResult::NoAdmissibleRecoveryPlan {
            decision_id: input.decision_id.clone(),
            required_obligation_atoms: atoms.into_iter().collect(),
            screened_candidates: screened,
            reasons,
            explored_states: state.explored,
            optimality_proven: true,
            plan_disposition: PLAN_DISPOSITION,
        };
    }

    RecoveryResult::Optimal(build_report(input, screened, state))
}

fn validate_input(input: &RecoveryInput) -> Result<(), String> {
    for (name, value) in [
        ("decision_id", input.decision_id.as_str()),
        ("failure_scenario_id", input.failure_scenario_id.as_str()),
        ("subject_version", input.binding.subject_version.as_str()),
    ] {
        if value.trim().is_empty() {
            return Err(format!("{name} must be nonempty"));
        }
    }
    for (name, digest) in [
        (
            "obligation_plan_digest",
            input.obligation_plan_digest.as_str(),
        ),
        ("claim_set_digest", input.claim_set_digest.as_str()),
        ("failure_graph_digest", input.failure_graph_digest.as_str()),
        (
            "claim_predicate_digest",
            input.binding.claim_predicate_digest.as_str(),
        ),
        ("scope_digest", input.binding.scope_digest.as_str()),
        (
            "action_denominator_digest",
            input.binding.action_denominator_digest.as_str(),
        ),
        ("frontier_digest", input.binding.frontier_digest.as_str()),
        ("profile_digest", input.binding.profile_digest.as_str()),
    ] {
        if !is_sha256_hex(digest) {
            return Err(format!("{name} must be a lowercase SHA-256 digest"));
        }
    }
    if input.max_candidates == 0
        || input.max_candidates > MAX_EXACT_CANDIDATES
        || input.max_search_states == 0
    {
        return Err(format!(
            "search limits must be positive; max_candidates cannot exceed {MAX_EXACT_CANDIDATES}"
        ));
    }

    let atoms = obligation_atoms(&input.obligations)?;
    if atoms.is_empty() {
        return Err("proof-obligation expression has no atoms".to_owned());
    }
    for rule in &input.independence_rules {
        if !atoms.contains(&rule.atom_id)
            || rule.min_independent_sources == 0
            || rule
                .required_source_classes
                .iter()
                .any(|class| class.trim().is_empty())
        {
            return Err(format!(
                "invalid independence/source-class rule for atom '{}'",
                rule.atom_id
            ));
        }
    }

    let mut candidate_ids = BTreeSet::new();
    for candidate in &input.candidates {
        if candidate.candidate_id.trim().is_empty()
            || !candidate_ids.insert(candidate.candidate_id.clone())
        {
            return Err("candidate IDs must be nonempty and unique".to_owned());
        }
        if candidate.kind == CandidateKind::AlreadyAvailable
            && (candidate.cost.acquisition_cost_minor != 0 || candidate.cost.delay_ms != 0)
        {
            return Err(format!(
                "already-available candidate '{}' cannot carry acquisition cost or delay",
                candidate.candidate_id
            ));
        }
        if candidate.prerequisites.contains(&candidate.candidate_id)
            || candidate
                .mutually_exclusive
                .contains(&candidate.candidate_id)
        {
            return Err(format!(
                "candidate '{}' cannot depend on or exclude itself",
                candidate.candidate_id
            ));
        }
    }
    for candidate in &input.candidates {
        for dependency in candidate
            .prerequisites
            .iter()
            .chain(candidate.mutually_exclusive.iter())
        {
            if !candidate_ids.contains(dependency) {
                return Err(format!(
                    "candidate '{}' references unknown candidate '{}'",
                    candidate.candidate_id, dependency
                ));
            }
        }
    }
    if prerequisite_cycle_exists(&input.candidates) {
        return Err("candidate prerequisite graph contains a cycle".to_owned());
    }
    Ok(())
}

fn prerequisite_cycle_exists(candidates: &[Candidate]) -> bool {
    fn visit(
        id: &str,
        by_id: &BTreeMap<&str, &Candidate>,
        visiting: &mut BTreeSet<String>,
        visited: &mut BTreeSet<String>,
    ) -> bool {
        if visited.contains(id) {
            return false;
        }
        if !visiting.insert(id.to_owned()) {
            return true;
        }
        if let Some(candidate) = by_id.get(id) {
            for dependency in &candidate.prerequisites {
                if visit(dependency, by_id, visiting, visited) {
                    return true;
                }
            }
        }
        visiting.remove(id);
        visited.insert(id.to_owned());
        false
    }

    let by_id: BTreeMap<&str, &Candidate> = candidates
        .iter()
        .map(|candidate| (candidate.candidate_id.as_str(), candidate))
        .collect();
    let mut visiting = BTreeSet::new();
    let mut visited = BTreeSet::new();
    candidates
        .iter()
        .any(|candidate| visit(&candidate.candidate_id, &by_id, &mut visiting, &mut visited))
}

fn obligation_atoms(expression: &ObligationExpr) -> Result<BTreeSet<String>, String> {
    let mut atoms = BTreeSet::new();
    expression.collect_atoms(&mut atoms)?;
    Ok(atoms)
}

fn is_sha256_hex(value: &str) -> bool {
    value.len() == 64
        && value
            .bytes()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
}

fn screen_candidate(candidate: &Candidate, input: &RecoveryInput) -> CandidateScreening {
    let mut blocked = Vec::new();
    let mut unknown = Vec::new();
    match &candidate.assessment {
        CandidateAssessment::Admissible => {}
        CandidateAssessment::Blocked(reason) => blocked.push(reason.clone()),
        CandidateAssessment::Unknown(reason) => unknown.push(reason.clone()),
    }

    match candidate.lineage_closure {
        LineageClosure::Complete => {}
        LineageClosure::Incomplete => blocked.push("lineage closure is incomplete".to_owned()),
        LineageClosure::Unknown => unknown.push("lineage closure is unknown".to_owned()),
    }
    if candidate.binding != input.binding {
        blocked.push(
            "subject/proposition/scope/action/frontier/profile/epoch binding mismatch".to_owned(),
        );
    }
    if candidate.obligation_plan_digest != input.obligation_plan_digest
        || candidate.claim_set_digest != input.claim_set_digest
        || candidate.lineage_graph_digest != input.failure_graph_digest
    {
        blocked.push(
            "candidate proof/claim/lineage graph digest does not match the original".to_owned(),
        );
    }
    let allowed_atoms = obligation_atoms(&input.obligations).unwrap_or_default();
    if candidate
        .covers_atoms
        .iter()
        .any(|atom| !allowed_atoms.contains(atom))
    {
        blocked.push(
            "candidate includes a proposition outside the original obligation plan".to_owned(),
        );
    }
    if !candidate.failure_domains.is_disjoint(&input.failed_domains) {
        blocked.push("candidate depends on a removed failure domain".to_owned());
    }
    if candidate.provenance_roots.is_empty() {
        unknown.push("no disclosed provenance root".to_owned());
    }
    if candidate.failure_domains.is_empty() {
        unknown.push("no disclosed failure-domain closure".to_owned());
    }
    if candidate.source_class.trim().is_empty() {
        unknown.push("source class is undisclosed".to_owned());
    }
    if candidate.covers_atoms.is_empty() {
        blocked.push("candidate covers no original obligation atom".to_owned());
    }

    let (disposition, reasons) = if !blocked.is_empty() {
        (ScreeningDisposition::Blocked, blocked)
    } else if !unknown.is_empty() {
        (ScreeningDisposition::Unknown, unknown)
    } else {
        (ScreeningDisposition::Selectable, Vec::new())
    };
    CandidateScreening {
        candidate_id: candidate.candidate_id.clone(),
        disposition,
        reasons,
    }
}

fn enumerate_subsets(
    index: usize,
    candidates: &[&Candidate],
    input: &RecoveryInput,
    chosen: &mut Vec<usize>,
    state: &mut SearchState,
) {
    if state.exceeded {
        return;
    }
    if state.explored >= input.max_search_states {
        state.exceeded = true;
        return;
    }
    state.explored += 1;
    if index == candidates.len() {
        if let Some(selection) = evaluate_selection(candidates, chosen, input) {
            state.feasible.push(selection);
        }
        return;
    }

    enumerate_subsets(index + 1, candidates, input, chosen, state);
    if state.exceeded {
        return;
    }
    chosen.push(index);
    enumerate_subsets(index + 1, candidates, input, chosen, state);
    chosen.pop();
}

fn evaluate_selection(
    candidates: &[&Candidate],
    indexes: &[usize],
    input: &RecoveryInput,
) -> Option<FeasibleSelection> {
    let selected: Vec<&Candidate> = indexes.iter().map(|index| candidates[*index]).collect();
    let selected_ids: BTreeSet<String> = selected
        .iter()
        .map(|candidate| candidate.candidate_id.clone())
        .collect();

    if selected.iter().any(|candidate| {
        !candidate.prerequisites.is_subset(&selected_ids)
            || candidate
                .mutually_exclusive
                .iter()
                .any(|id| selected_ids.contains(id))
    }) {
        return None;
    }

    let mut cost = CostVector::default();
    let mut covered_atoms = BTreeSet::new();
    for candidate in &selected {
        cost = cost.checked_add(&candidate.cost)?;
        covered_atoms.extend(candidate.covers_atoms.iter().cloned());
    }
    if !cost.within(&input.resource_budget) || !input.obligations.satisfied_by(&covered_atoms) {
        return None;
    }

    let mut independence = BTreeMap::new();
    for rule in &input.independence_rules {
        let eligible: Vec<&Candidate> = selected
            .iter()
            .copied()
            .filter(|candidate| candidate.covers_atoms.contains(&rule.atom_id))
            .collect();
        let witness = maximum_independent_witness(
            &eligible,
            rule.distinct_source_classes,
            &rule.required_source_classes,
        );
        if witness.len() < rule.min_independent_sources {
            return None;
        }
        independence.insert(rule.atom_id.clone(), witness);
    }

    let mut coverage = BTreeMap::new();
    for atom in &covered_atoms {
        let ids: Vec<String> = selected
            .iter()
            .filter(|candidate| candidate.covers_atoms.contains(atom))
            .map(|candidate| candidate.candidate_id.clone())
            .collect();
        coverage.insert(atom.clone(), ids);
    }

    let shared_domains = shared_groups(&selected, true);
    let shared_roots = shared_groups(&selected, false);
    Some(FeasibleSelection {
        indexes: indexes.to_vec(),
        cost,
        coverage,
        independence,
        shared_domains,
        shared_roots,
    })
}

fn maximum_independent_witness(
    candidates: &[&Candidate],
    distinct_classes: bool,
    required_source_classes: &BTreeSet<String>,
) -> Vec<String> {
    fn compatible(candidate: &Candidate, selected: &[&Candidate], distinct_classes: bool) -> bool {
        selected.iter().all(|other| {
            candidate
                .provenance_roots
                .is_disjoint(&other.provenance_roots)
                && candidate
                    .failure_domains
                    .is_disjoint(&other.failure_domains)
                && (!distinct_classes || candidate.source_class != other.source_class)
        })
    }

    fn search<'a>(
        candidates: &[&'a Candidate],
        index: usize,
        selected: &mut Vec<&'a Candidate>,
        best: &mut Vec<String>,
        distinct_classes: bool,
        required_source_classes: &BTreeSet<String>,
    ) {
        if selected.len() + candidates.len().saturating_sub(index) < best.len() {
            return;
        }
        if index == candidates.len() {
            let mut ids: Vec<String> = selected
                .iter()
                .map(|candidate| candidate.candidate_id.clone())
                .collect();
            ids.sort();
            let classes: BTreeSet<String> = selected
                .iter()
                .map(|candidate| candidate.source_class.clone())
                .collect();
            if required_source_classes.is_subset(&classes)
                && (ids.len() > best.len() || (ids.len() == best.len() && ids < *best))
            {
                *best = ids;
            }
            return;
        }
        let candidate = candidates[index];
        if compatible(candidate, selected, distinct_classes) {
            selected.push(candidate);
            search(
                candidates,
                index + 1,
                selected,
                best,
                distinct_classes,
                required_source_classes,
            );
            selected.pop();
        }
        search(
            candidates,
            index + 1,
            selected,
            best,
            distinct_classes,
            required_source_classes,
        );
    }

    let mut ordered = candidates.to_vec();
    ordered.sort_by(|a, b| a.candidate_id.cmp(&b.candidate_id));
    let mut best = Vec::new();
    search(
        &ordered,
        0,
        &mut Vec::new(),
        &mut best,
        distinct_classes,
        required_source_classes,
    );
    best
}

fn shared_groups(
    candidates: &[&Candidate],
    use_failure_domains: bool,
) -> BTreeMap<String, Vec<String>> {
    let mut groups: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for candidate in candidates {
        let keys = if use_failure_domains {
            &candidate.failure_domains
        } else {
            &candidate.provenance_roots
        };
        for key in keys {
            groups
                .entry(key.clone())
                .or_default()
                .push(candidate.candidate_id.clone());
        }
    }
    groups.retain(|_, ids| ids.len() > 1);
    for ids in groups.values_mut() {
        ids.sort();
    }
    groups
}

fn build_report(
    input: &RecoveryInput,
    screened: Vec<CandidateScreening>,
    state: SearchState,
) -> RecoveryReport {
    let mut feasible = state.feasible;
    feasible.sort_by(|a, b| {
        a.cost
            .acquisition_cost_minor
            .cmp(&b.cost.acquisition_cost_minor)
            .then(a.indexes.len().cmp(&b.indexes.len()))
            .then(a.indexes.cmp(&b.indexes))
    });

    let min_cost = feasible
        .iter()
        .map(|plan| plan.cost.acquisition_cost_minor)
        .min()
        .unwrap_or(0);
    let min_cardinality = feasible
        .iter()
        .map(|plan| plan.indexes.len())
        .min()
        .unwrap_or(0);

    let mut minimum_cost_sets: Vec<RecoveryPlan> = feasible
        .iter()
        .filter(|plan| plan.cost.acquisition_cost_minor == min_cost)
        .map(|plan| to_public_plan(plan, input))
        .collect();
    minimum_cost_sets.sort_by(|a, b| a.candidate_ids.cmp(&b.candidate_ids));
    let mut minimum_cardinality_sets: Vec<RecoveryPlan> = feasible
        .iter()
        .filter(|plan| plan.indexes.len() == min_cardinality)
        .map(|plan| to_public_plan(plan, input))
        .collect();
    minimum_cardinality_sets.sort_by(|a, b| a.candidate_ids.cmp(&b.candidate_ids));

    let mut pareto: Vec<&FeasibleSelection> = Vec::new();
    for plan in &feasible {
        if pareto
            .iter()
            .any(|other| other.cost == plan.cost || other.cost.dominates(&plan.cost))
        {
            continue;
        }
        pareto.retain(|other| !plan.cost.dominates(&other.cost));
        pareto.push(plan);
    }
    pareto.sort_by(|a, b| {
        a.cost
            .acquisition_cost_minor
            .cmp(&b.cost.acquisition_cost_minor)
            .then(a.cost.delay_ms.cmp(&b.cost.delay_ms))
            .then(a.indexes.cmp(&b.indexes))
    });
    let pareto_frontier = pareto
        .into_iter()
        .map(|plan| to_public_plan(plan, input))
        .collect();

    RecoveryReport {
        decision_id: input.decision_id.clone(),
        obligation_plan_digest: input.obligation_plan_digest.clone(),
        claim_set_digest: input.claim_set_digest.clone(),
        failure_scenario_id: input.failure_scenario_id.clone(),
        failure_graph_digest: input.failure_graph_digest.clone(),
        minimum_acquisition_cost_minor: min_cost,
        minimum_cost_sets,
        minimum_cardinality: min_cardinality,
        minimum_cardinality_sets,
        pareto_frontier,
        screened_candidates: screened,
        explored_states: state.explored,
        optimality_proven: true,
        plan_disposition: PLAN_DISPOSITION,
    }
}

fn to_public_plan(selection: &FeasibleSelection, input: &RecoveryInput) -> RecoveryPlan {
    let mut candidate_ids: Vec<String> = selection
        .indexes
        .iter()
        .map(|index| input_candidate_id(input, *index).to_owned())
        .collect();
    candidate_ids.sort();
    RecoveryPlan {
        candidate_ids,
        cost: selection.cost.clone(),
        obligation_witnesses: selection.coverage.clone(),
        independence_witnesses: selection.independence.clone(),
        shared_failure_domains: selection.shared_domains.clone(),
        shared_provenance_roots: selection.shared_roots.clone(),
        plan_disposition: PLAN_DISPOSITION,
    }
}

fn input_candidate_id(input: &RecoveryInput, sorted_index: usize) -> &str {
    let mut candidates: Vec<&Candidate> = input
        .candidates
        .iter()
        .filter(|candidate| {
            screen_candidate(candidate, input).disposition == ScreeningDisposition::Selectable
        })
        .collect();
    candidates.sort_by(|a, b| a.candidate_id.cmp(&b.candidate_id));
    candidates
        .get(sorted_index)
        .map(|candidate| candidate.candidate_id.as_str())
        .unwrap_or("")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn digest(c: char) -> String {
        std::iter::repeat_n(c, 64).collect()
    }

    fn binding() -> DecisionBinding {
        DecisionBinding {
            subject_version: "service-A@v3".to_owned(),
            claim_predicate_digest: digest('a'),
            scope_digest: digest('b'),
            action_denominator_digest: digest('c'),
            frontier_digest: digest('d'),
            profile_digest: digest('e'),
            policy_epoch: 7,
            identity_epoch: 11,
        }
    }

    fn candidate(
        id: &str,
        atom: &str,
        cost: u64,
        root: &str,
        domain: &str,
        source_class: &str,
    ) -> Candidate {
        Candidate {
            candidate_id: id.to_owned(),
            kind: CandidateKind::AcquisitionTask,
            covers_atoms: BTreeSet::from([atom.to_owned()]),
            binding: binding(),
            obligation_plan_digest: digest('1'),
            claim_set_digest: digest('2'),
            lineage_graph_digest: digest('3'),
            assessment: CandidateAssessment::Admissible,
            lineage_closure: LineageClosure::Complete,
            source_class: source_class.to_owned(),
            provenance_roots: BTreeSet::from([root.to_owned()]),
            failure_domains: BTreeSet::from([domain.to_owned()]),
            prerequisites: BTreeSet::new(),
            mutually_exclusive: BTreeSet::new(),
            cost: CostVector {
                acquisition_cost_minor: cost,
                delay_ms: cost * 10,
                bytes: cost * 100,
                verifier_cpu_ms: cost * 2,
                human_review_minutes: cost,
                trust_root_dependencies: 1,
                correction_exposure: 0,
            },
        }
    }

    fn base_input(candidates: Vec<Candidate>) -> RecoveryInput {
        RecoveryInput {
            decision_id: "decision-1".to_owned(),
            obligation_plan_digest: digest('1'),
            claim_set_digest: digest('2'),
            binding: binding(),
            failure_scenario_id: "provider-a-down".to_owned(),
            failure_graph_digest: digest('3'),
            failed_domains: BTreeSet::from(["failed-provider".to_owned()]),
            obligations: ObligationExpr::Atom("claim.effect-applied".to_owned()),
            independence_rules: Vec::new(),
            candidates,
            resource_budget: ResourceBudget::default(),
            max_candidates: 16,
            max_search_states: 200_000,
        }
    }

    fn optimal(result: RecoveryResult) -> RecoveryReport {
        match result {
            RecoveryResult::Optimal(report) => report,
            other => panic!("expected optimal report, got {other:?}"),
        }
    }

    #[test]
    fn failed_domain_is_removed_and_minimum_cost_independent_pair_is_returned() {
        let a = candidate(
            "a",
            "claim.effect-applied",
            10,
            "root-a",
            "domain-a",
            "sensor",
        );
        let alias = candidate(
            "alias",
            "claim.effect-applied",
            5,
            "root-b",
            "domain-a",
            "mirror",
        );
        let b = candidate(
            "b",
            "claim.effect-applied",
            20,
            "root-c",
            "domain-c",
            "physical",
        );
        let failed = candidate(
            "failed",
            "claim.effect-applied",
            1,
            "root-f",
            "failed-provider",
            "provider",
        );
        let mut input = base_input(vec![a, alias, b, failed]);
        input.independence_rules.push(IndependenceRule {
            atom_id: "claim.effect-applied".to_owned(),
            min_independent_sources: 2,
            distinct_source_classes: true,
            required_source_classes: BTreeSet::new(),
        });
        let report = optimal(solve(&input));
        assert_eq!(report.minimum_acquisition_cost_minor, 25);
        assert_eq!(report.minimum_cost_sets.len(), 1);
        assert_eq!(
            report.minimum_cost_sets[0].candidate_ids,
            vec!["alias", "b"]
        );
        assert!(report.screened_candidates.iter().any(|item| {
            item.candidate_id == "failed" && item.disposition == ScreeningDisposition::Blocked
        }));
        assert_eq!(
            report.minimum_cost_sets[0].plan_disposition,
            PLAN_DISPOSITION
        );
    }

    #[test]
    fn two_names_with_one_shared_failure_domain_do_not_satisfy_independence() {
        let a = candidate(
            "observer-a",
            "claim.effect-applied",
            1,
            "root-a",
            "collector",
            "observer-a",
        );
        let b = candidate(
            "observer-b",
            "claim.effect-applied",
            1,
            "root-b",
            "collector",
            "observer-b",
        );
        let mut input = base_input(vec![a, b]);
        input.independence_rules.push(IndependenceRule {
            atom_id: "claim.effect-applied".to_owned(),
            min_independent_sources: 2,
            distinct_source_classes: true,
            required_source_classes: BTreeSet::new(),
        });
        assert!(matches!(
            solve(&input),
            RecoveryResult::NoAdmissibleRecoveryPlan { .. }
        ));
    }

    #[test]
    fn profile_required_source_classes_are_hard_constraints() {
        let record = candidate(
            "record",
            "claim.effect-applied",
            2,
            "root-record",
            "record-domain",
            "authenticated-record",
        );
        let sensor = candidate(
            "sensor",
            "claim.effect-applied",
            3,
            "root-sensor",
            "sensor-domain",
            "direct-measurement",
        );
        let mut input = base_input(vec![record.clone(), sensor.clone()]);
        input.independence_rules.push(IndependenceRule {
            atom_id: "claim.effect-applied".to_owned(),
            min_independent_sources: 2,
            distinct_source_classes: true,
            required_source_classes: BTreeSet::from([
                "authenticated-record".to_owned(),
                "direct-measurement".to_owned(),
            ]),
        });
        let report = optimal(solve(&input));
        assert_eq!(
            report.minimum_cost_sets[0].candidate_ids,
            vec!["record", "sensor"]
        );

        input.candidates = vec![record];
        assert!(matches!(
            solve(&input),
            RecoveryResult::NoAdmissibleRecoveryPlan { .. }
        ));
    }

    #[test]
    fn shared_provenance_root_does_not_satisfy_independence() {
        let a = candidate(
            "observer-a",
            "claim.effect-applied",
            1,
            "shared-source-root",
            "domain-a",
            "observer-a",
        );
        let b = candidate(
            "observer-b",
            "claim.effect-applied",
            1,
            "shared-source-root",
            "domain-b",
            "observer-b",
        );
        let mut input = base_input(vec![a, b]);
        input.independence_rules.push(IndependenceRule {
            atom_id: "claim.effect-applied".to_owned(),
            min_independent_sources: 2,
            distinct_source_classes: true,
            required_source_classes: BTreeSet::new(),
        });
        assert!(matches!(
            solve(&input),
            RecoveryResult::NoAdmissibleRecoveryPlan { .. }
        ));
    }

    #[test]
    fn required_source_class_must_belong_to_the_independent_witness() {
        let a = candidate(
            "source-a",
            "claim.effect-applied",
            1,
            "root-a",
            "domain-a",
            "class-a",
        );
        let b = candidate(
            "source-b",
            "claim.effect-applied",
            1,
            "root-b",
            "domain-b",
            "class-b",
        );
        let mut required = candidate(
            "required-class",
            "claim.effect-applied",
            1,
            "root-required",
            "unused-domain",
            "mandatory-class",
        );
        required.failure_domains = BTreeSet::from(["domain-a".to_owned(), "domain-b".to_owned()]);
        let mut input = base_input(vec![a, b, required]);
        input.independence_rules.push(IndependenceRule {
            atom_id: "claim.effect-applied".to_owned(),
            min_independent_sources: 2,
            distinct_source_classes: false,
            required_source_classes: BTreeSet::from(["mandatory-class".to_owned()]),
        });
        assert!(matches!(
            solve(&input),
            RecoveryResult::NoAdmissibleRecoveryPlan { .. }
        ));
    }

    #[test]
    fn and_or_obligations_are_preserved_without_substitution() {
        let authority = candidate(
            "authority",
            "authority.current",
            1,
            "root-a",
            "idp-a",
            "identity",
        );
        let record = candidate(
            "record",
            "effect.record",
            2,
            "root-b",
            "record-store",
            "record",
        );
        let direct = candidate(
            "direct",
            "effect.direct-observation",
            5,
            "root-c",
            "sensor-c",
            "sensor",
        );
        let mut input = base_input(vec![authority, record, direct]);
        input.obligations = ObligationExpr::All(vec![
            ObligationExpr::Atom("authority.current".to_owned()),
            ObligationExpr::Any(vec![
                ObligationExpr::Atom("effect.record".to_owned()),
                ObligationExpr::Atom("effect.direct-observation".to_owned()),
            ]),
        ]);
        let report = optimal(solve(&input));
        assert_eq!(
            report.minimum_cost_sets[0].candidate_ids,
            vec!["authority", "record"]
        );
        assert!(
            !report.minimum_cost_sets[0]
                .candidate_ids
                .contains(&"direct".to_owned())
        );
    }

    #[test]
    fn unknown_blocked_and_wrong_binding_candidates_are_never_selected() {
        let mut unknown = candidate(
            "unknown",
            "claim.effect-applied",
            0,
            "root-u",
            "domain-u",
            "sensor",
        );
        unknown.assessment =
            CandidateAssessment::Unknown("observer lineage not resolved".to_owned());
        let mut blocked = candidate(
            "blocked",
            "claim.effect-applied",
            0,
            "root-b",
            "domain-b",
            "sensor",
        );
        blocked.assessment =
            CandidateAssessment::Blocked("not admitted by evidence profile".to_owned());
        let mut wrong = candidate(
            "wrong",
            "claim.effect-applied",
            0,
            "root-w",
            "domain-w",
            "sensor",
        );
        wrong.binding.frontier_digest = digest('f');
        let good = candidate(
            "good",
            "claim.effect-applied",
            3,
            "root-g",
            "domain-g",
            "sensor",
        );
        let report = optimal(solve(&base_input(vec![unknown, blocked, wrong, good])));
        assert_eq!(report.minimum_cost_sets[0].candidate_ids, vec!["good"]);
        assert_eq!(report.screened_candidates.len(), 4);
    }

    #[test]
    fn prerequisites_and_mutual_exclusion_are_hard_constraints() {
        let prereq = candidate(
            "calibration",
            "calibration.current",
            2,
            "root-cal",
            "lab",
            "calibration",
        );
        let mut evidence = candidate(
            "measurement",
            "claim.effect-applied",
            3,
            "root-meas",
            "field",
            "sensor",
        );
        evidence.prerequisites.insert("calibration".to_owned());
        let mut incompatible = candidate(
            "unsafe",
            "claim.effect-applied",
            1,
            "root-u",
            "field-u",
            "sensor",
        );
        incompatible
            .mutually_exclusive
            .insert("calibration".to_owned());
        let mut input = base_input(vec![prereq, evidence, incompatible]);
        input.obligations = ObligationExpr::All(vec![
            ObligationExpr::Atom("calibration.current".to_owned()),
            ObligationExpr::Atom("claim.effect-applied".to_owned()),
        ]);
        let report = optimal(solve(&input));
        assert_eq!(
            report.minimum_cost_sets[0].candidate_ids,
            vec!["calibration", "measurement"]
        );
    }

    #[test]
    fn resource_budget_can_make_a_structurally_complete_set_infeasible() {
        let expensive = candidate(
            "expensive",
            "claim.effect-applied",
            9,
            "root-a",
            "domain-a",
            "sensor",
        );
        let mut input = base_input(vec![expensive]);
        input.resource_budget.acquisition_cost_minor = Some(8);
        assert!(matches!(
            solve(&input),
            RecoveryResult::NoAdmissibleRecoveryPlan { .. }
        ));
    }

    #[test]
    fn all_tied_minimum_cost_sets_are_retained() {
        let a = candidate(
            "a",
            "claim.effect-applied",
            5,
            "root-a",
            "domain-a",
            "sensor-a",
        );
        let b = candidate(
            "b",
            "claim.effect-applied",
            5,
            "root-b",
            "domain-b",
            "sensor-b",
        );
        let report = optimal(solve(&base_input(vec![b, a])));
        assert_eq!(report.minimum_cost_sets.len(), 2);
        assert_eq!(report.minimum_cardinality_sets.len(), 2);
        assert_eq!(report.minimum_cost_sets[0].candidate_ids, vec!["a"]);
        assert_eq!(report.minimum_cost_sets[1].candidate_ids, vec!["b"]);
    }

    #[test]
    fn pareto_frontier_keeps_incomparable_cost_vectors() {
        let mut fast = candidate(
            "fast",
            "claim.effect-applied",
            9,
            "root-f",
            "domain-f",
            "sensor-fast",
        );
        fast.cost.delay_ms = 2;
        fast.cost.bytes = 2;
        let mut small = candidate(
            "small",
            "claim.effect-applied",
            4,
            "root-s",
            "domain-s",
            "sensor-small",
        );
        small.cost.delay_ms = 20;
        small.cost.bytes = 20;
        let report = optimal(solve(&base_input(vec![fast, small])));
        let ids: Vec<Vec<String>> = report
            .pareto_frontier
            .iter()
            .map(|plan| plan.candidate_ids.clone())
            .collect();
        assert!(ids.contains(&vec!["fast".to_owned()]));
        assert!(ids.contains(&vec!["small".to_owned()]));
    }

    #[test]
    fn deterministic_results_are_invariant_to_candidate_order() {
        let a = candidate(
            "a",
            "claim.effect-applied",
            3,
            "root-a",
            "domain-a",
            "sensor-a",
        );
        let b = candidate(
            "b",
            "claim.effect-applied",
            4,
            "root-b",
            "domain-b",
            "sensor-b",
        );
        let first = optimal(solve(&base_input(vec![a.clone(), b.clone()])));
        let second = optimal(solve(&base_input(vec![b, a])));
        assert_eq!(first.minimum_cost_sets, second.minimum_cost_sets);
        assert_eq!(
            first.minimum_cardinality_sets,
            second.minimum_cardinality_sets
        );
        assert_eq!(first.pareto_frontier, second.pareto_frontier);
    }

    #[test]
    fn search_limit_is_never_reported_as_optimal() {
        let mut input = base_input(vec![
            candidate("a", "claim.effect-applied", 1, "root-a", "domain-a", "a"),
            candidate("b", "claim.effect-applied", 2, "root-b", "domain-b", "b"),
        ]);
        input.max_search_states = 1;
        assert!(matches!(
            solve(&input),
            RecoveryResult::SearchLimitReached {
                explored_states: 1,
                optimality_proven: false,
                ..
            }
        ));
    }

    #[test]
    fn prerequisite_cycles_are_invalid() {
        let mut a = candidate("a", "claim.effect-applied", 1, "root-a", "domain-a", "a");
        let mut b = candidate("b", "claim.effect-applied", 1, "root-b", "domain-b", "b");
        a.prerequisites.insert("b".to_owned());
        b.prerequisites.insert("a".to_owned());
        assert!(matches!(
            solve(&base_input(vec![a, b])),
            RecoveryResult::InvalidInput(_)
        ));
    }

    #[test]
    fn cost_overflow_is_rejected_instead_of_wrapping() {
        let mut a = candidate("a", "claim.a", 1, "root-a", "domain-a", "a");
        let b = candidate("b", "claim.b", 1, "root-b", "domain-b", "b");
        a.cost.acquisition_cost_minor = u64::MAX;
        let mut input = base_input(vec![a, b]);
        input.obligations = ObligationExpr::All(vec![
            ObligationExpr::Atom("claim.a".to_owned()),
            ObligationExpr::Atom("claim.b".to_owned()),
        ]);
        assert!(matches!(solve(&input), RecoveryResult::InvalidInput(_)));
    }

    #[test]
    fn shared_cause_groups_are_reported_even_without_an_independence_rule() {
        let a = candidate("a", "claim.a", 1, "root-a", "shared-domain", "class-a");
        let b = candidate("b", "claim.b", 2, "root-b", "shared-domain", "class-b");
        let mut input = base_input(vec![a, b]);
        input.obligations = ObligationExpr::All(vec![
            ObligationExpr::Atom("claim.a".to_owned()),
            ObligationExpr::Atom("claim.b".to_owned()),
        ]);
        let report = optimal(solve(&input));
        assert_eq!(
            report.minimum_cost_sets[0]
                .shared_failure_domains
                .get("shared-domain"),
            Some(&vec!["a".to_owned(), "b".to_owned()])
        );
    }
}
