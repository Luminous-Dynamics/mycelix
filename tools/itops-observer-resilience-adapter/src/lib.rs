#![forbid(unsafe_code)]

//! Narrow ITOPS adapter over the canonical bounded evidence-recovery solver.
//!
//! A recovery plan is not acquired evidence, a qualified observation, or an
//! authorization to perform an operational effect. This module preserves that
//! boundary while projecting the solver's exact result into an ITOPS decision.

use std::collections::BTreeSet;

use evidence_recovery_reference::{
    DecisionBinding, PLAN_DISPOSITION, RecoveryInput, RecoveryResult, solve,
};

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DecisionRequirement {
    pub decision_id: String,
    pub probe_id: String,
    pub obligation_plan_digest: String,
    pub claim_set_digest: String,
    pub binding: DecisionBinding,
    pub failure_scenario_id: String,
    pub failure_graph_digest: String,
    pub failed_domains: BTreeSet<String>,
    pub required_obligation_atoms: BTreeSet<String>,
    pub required_independence_atoms: BTreeSet<String>,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DecisionAssessment {
    /// The already-qualified evidence frontier supports a unique robust action.
    /// This is a decision recommendation only; execution authority is separate.
    Sufficient {
        decision_id: String,
        terminal_action_id: String,
    },
    /// The decision requires additional evidence for the named probe.
    RequiresEvidence(Box<DecisionRequirement>),
    /// The current world/evidence set does not support a safe terminal decision.
    Unresolved { decision_id: String, reason: String },
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RecoveryStatus {
    NoAdmissibleRecoveryPlan,
    SearchLimitReached,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AdapterDisposition {
    DecisionSufficientNoAcquisition {
        decision_id: String,
        terminal_action_id: String,
    },
    PlanOnlyAwaitingAcquisition {
        decision_id: String,
        probe_id: String,
        candidate_plans: Vec<Vec<String>>,
        minimum_acquisition_cost_minor: u64,
        required_obligation_atoms: BTreeSet<String>,
    },
    EscalateWithoutMutation {
        decision_id: String,
        reason: String,
        recovery_status: Option<RecoveryStatus>,
    },
    InvalidDependency(String),
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AdapterResult {
    pub disposition: AdapterDisposition,
    /// Always false: this adapter never receives or verifies acquired evidence.
    pub evidence_qualified: bool,
    /// Always false: operational action authority is owned elsewhere.
    pub action_authorized: bool,
    /// A selected recovery plan remains plan-only until owner verification.
    pub plan_disposition: &'static str,
}

/// Project a decision assessment and exact recovery input into an ITOPS
/// disposition. Evidence-required decisions are solved against the exact input.
pub fn project_decision(
    assessment: &DecisionAssessment,
    recovery_input: &RecoveryInput,
) -> AdapterResult {
    let disposition = match assessment {
        DecisionAssessment::Sufficient {
            decision_id,
            terminal_action_id,
        } => {
            if decision_id.trim().is_empty() || terminal_action_id.trim().is_empty() {
                AdapterDisposition::InvalidDependency(
                    "decision ID and terminal action ID must be nonempty".to_owned(),
                )
            } else {
                AdapterDisposition::DecisionSufficientNoAcquisition {
                    decision_id: decision_id.clone(),
                    terminal_action_id: terminal_action_id.clone(),
                }
            }
        }
        DecisionAssessment::Unresolved {
            decision_id,
            reason,
        } => {
            if decision_id.trim().is_empty() || reason.trim().is_empty() {
                AdapterDisposition::InvalidDependency(
                    "unresolved decision requires a decision ID and reason".to_owned(),
                )
            } else {
                AdapterDisposition::EscalateWithoutMutation {
                    decision_id: decision_id.clone(),
                    reason: reason.clone(),
                    recovery_status: None,
                }
            }
        }
        DecisionAssessment::RequiresEvidence(requirement) => {
            project_recovery(requirement, recovery_input)
        }
    };

    AdapterResult {
        disposition,
        evidence_qualified: false,
        action_authorized: false,
        plan_disposition: PLAN_DISPOSITION,
    }
}

fn project_recovery(
    requirement: &DecisionRequirement,
    input: &RecoveryInput,
) -> AdapterDisposition {
    if requirement.decision_id.trim().is_empty()
        || requirement.probe_id.trim().is_empty()
        || requirement.obligation_plan_digest.trim().is_empty()
        || requirement.claim_set_digest.trim().is_empty()
        || requirement.required_obligation_atoms.is_empty()
        || !requirement
            .required_independence_atoms
            .is_subset(&requirement.required_obligation_atoms)
    {
        return AdapterDisposition::InvalidDependency(
            "decision requirement is incomplete or has invalid independence atoms".to_owned(),
        );
    }

    // Bind the solver input to the full decision basis before solving. The
    // summary report intentionally does not repeat every binding dimension.
    if input.decision_id != requirement.decision_id
        || input.obligation_plan_digest != requirement.obligation_plan_digest
        || input.claim_set_digest != requirement.claim_set_digest
        || input.binding != requirement.binding
        || input.failure_scenario_id != requirement.failure_scenario_id
        || input.failure_graph_digest != requirement.failure_graph_digest
        || input.failed_domains != requirement.failed_domains
    {
        return AdapterDisposition::InvalidDependency(
            "recovery input is bound to a different decision basis or failed-domain set".to_owned(),
        );
    }

    let recovery = solve(input);
    match &recovery {
        RecoveryResult::Optimal(report) => {
            if report.decision_id != requirement.decision_id
                || report.obligation_plan_digest != requirement.obligation_plan_digest
                || report.claim_set_digest != requirement.claim_set_digest
                || report.failure_scenario_id != requirement.failure_scenario_id
                || report.failure_graph_digest != requirement.failure_graph_digest
            {
                return AdapterDisposition::InvalidDependency(
                    "recovery report is bound to a different decision, obligation plan, or claim set"
                        .to_owned(),
                );
            }
            if !report.optimality_proven || report.minimum_cost_sets.is_empty() {
                return AdapterDisposition::InvalidDependency(
                    "optimal recovery result lacks a proven nonempty minimum-cost plan set"
                        .to_owned(),
                );
            }

            let mut candidate_plans = Vec::with_capacity(report.minimum_cost_sets.len());
            for plan in &report.minimum_cost_sets {
                if plan.plan_disposition != PLAN_DISPOSITION {
                    return AdapterDisposition::InvalidDependency(
                        "recovery plan has an unexpected disposition".to_owned(),
                    );
                }

                let selected: BTreeSet<&str> =
                    plan.candidate_ids.iter().map(String::as_str).collect();
                for atom in &requirement.required_obligation_atoms {
                    let Some(witness) = plan.obligation_witnesses.get(atom) else {
                        return AdapterDisposition::InvalidDependency(format!(
                            "recovery plan does not witness required obligation '{atom}'"
                        ));
                    };
                    if witness.is_empty()
                        || witness.iter().any(|id| !selected.contains(id.as_str()))
                    {
                        return AdapterDisposition::InvalidDependency(format!(
                            "obligation witness '{atom}' is empty or references an unselected candidate"
                        ));
                    }
                }
                for atom in &requirement.required_independence_atoms {
                    let Some(witness) = plan.independence_witnesses.get(atom) else {
                        return AdapterDisposition::InvalidDependency(format!(
                            "recovery plan lacks an independent-source witness for '{atom}'"
                        ));
                    };
                    if witness.is_empty()
                        || witness.iter().any(|id| !selected.contains(id.as_str()))
                    {
                        return AdapterDisposition::InvalidDependency(format!(
                            "independence witness '{atom}' is empty or references an unselected candidate"
                        ));
                    }
                }

                candidate_plans.push(plan.candidate_ids.clone());
            }

            AdapterDisposition::PlanOnlyAwaitingAcquisition {
                decision_id: requirement.decision_id.clone(),
                probe_id: requirement.probe_id.clone(),
                candidate_plans,
                minimum_acquisition_cost_minor: report.minimum_acquisition_cost_minor,
                required_obligation_atoms: requirement.required_obligation_atoms.clone(),
            }
        }
        RecoveryResult::NoAdmissibleRecoveryPlan {
            decision_id,
            plan_disposition,
            reasons,
            ..
        } => {
            if decision_id != &requirement.decision_id || *plan_disposition != PLAN_DISPOSITION {
                return AdapterDisposition::InvalidDependency(
                    "no-plan result has a mismatched decision or plan disposition".to_owned(),
                );
            }
            AdapterDisposition::EscalateWithoutMutation {
                decision_id: requirement.decision_id.clone(),
                reason: reasons.join("; "),
                recovery_status: Some(RecoveryStatus::NoAdmissibleRecoveryPlan),
            }
        }
        RecoveryResult::SearchLimitReached {
            decision_id,
            optimality_proven,
            plan_disposition,
            reason,
            ..
        } => {
            if decision_id != &requirement.decision_id
                || *optimality_proven
                || *plan_disposition != PLAN_DISPOSITION
            {
                return AdapterDisposition::InvalidDependency(
                    "search-limit result has a mismatched decision or invalid optimality disposition"
                        .to_owned(),
                );
            }
            AdapterDisposition::EscalateWithoutMutation {
                decision_id: requirement.decision_id.clone(),
                reason: format!("recovery search is incomplete: {reason}"),
                recovery_status: Some(RecoveryStatus::SearchLimitReached),
            }
        }
        RecoveryResult::InvalidInput(reason) => AdapterDisposition::InvalidDependency(format!(
            "canonical recovery solver rejected its input: {reason}"
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use evidence_recovery_reference::{
        Candidate, CandidateAssessment, CandidateKind, CostVector, DecisionBinding,
        IndependenceRule, LineageClosure, ObligationExpr, RecoveryInput, RecoveryResult,
        ResourceBudget,
    };

    const OBLIGATION_DIGEST: &str =
        "1111111111111111111111111111111111111111111111111111111111111111";
    const CLAIM_DIGEST: &str = "2222222222222222222222222222222222222222222222222222222222222222";
    const GRAPH_DIGEST: &str = "3333333333333333333333333333333333333333333333333333333333333333";

    fn binding() -> DecisionBinding {
        DecisionBinding {
            subject_version: "retry-service@v3".to_owned(),
            claim_predicate_digest: "a".repeat(64),
            scope_digest: "b".repeat(64),
            action_denominator_digest: "c".repeat(64),
            frontier_digest: "d".repeat(64),
            profile_digest: "e".repeat(64),
            policy_epoch: 7,
            identity_epoch: 11,
        }
    }

    fn candidate(id: &str, root: &str, domain: &str, source_class: &str, cost: u64) -> Candidate {
        Candidate {
            candidate_id: id.to_owned(),
            kind: CandidateKind::AcquisitionTask,
            covers_atoms: BTreeSet::from(["request-history".to_owned()]),
            binding: binding(),
            obligation_plan_digest: OBLIGATION_DIGEST.to_owned(),
            claim_set_digest: CLAIM_DIGEST.to_owned(),
            lineage_graph_digest: GRAPH_DIGEST.to_owned(),
            assessment: CandidateAssessment::Admissible,
            lineage_closure: LineageClosure::Complete,
            source_class: source_class.to_owned(),
            provenance_roots: BTreeSet::from([root.to_owned()]),
            failure_domains: BTreeSet::from([domain.to_owned()]),
            prerequisites: BTreeSet::new(),
            mutually_exclusive: BTreeSet::new(),
            cost: CostVector {
                acquisition_cost_minor: cost,
                delay_ms: 100,
                bytes: 1024,
                verifier_cpu_ms: 10,
                human_review_minutes: 0,
                trust_root_dependencies: 1,
                correction_exposure: 0,
            },
        }
    }

    fn input() -> RecoveryInput {
        RecoveryInput {
            decision_id: "retry-collapse-001".to_owned(),
            obligation_plan_digest: OBLIGATION_DIGEST.to_owned(),
            claim_set_digest: CLAIM_DIGEST.to_owned(),
            binding: binding(),
            failure_scenario_id: "primary-history-provider-failed".to_owned(),
            failure_graph_digest: GRAPH_DIGEST.to_owned(),
            failed_domains: BTreeSet::from(["primary-provider".to_owned()]),
            obligations: ObligationExpr::Atom("request-history".to_owned()),
            independence_rules: vec![IndependenceRule {
                atom_id: "request-history".to_owned(),
                min_independent_sources: 2,
                distinct_source_classes: true,
                required_source_classes: BTreeSet::from([
                    "authenticated-record".to_owned(),
                    "direct-measurement".to_owned(),
                ]),
            }],
            candidates: vec![
                candidate(
                    "audit-record",
                    "root-a",
                    "domain-a",
                    "authenticated-record",
                    5,
                ),
                candidate(
                    "direct-measurement",
                    "root-b",
                    "domain-b",
                    "direct-measurement",
                    7,
                ),
            ],
            resource_budget: ResourceBudget {
                acquisition_cost_minor: Some(20),
                delay_ms: Some(500),
                bytes: Some(10_000),
                verifier_cpu_ms: Some(100),
                human_review_minutes: Some(10),
                trust_root_dependencies: Some(3),
                correction_exposure: Some(2),
            },
            max_candidates: 16,
            max_search_states: 1_000,
        }
    }

    fn requirement(input: &RecoveryInput) -> DecisionRequirement {
        DecisionRequirement {
            decision_id: input.decision_id.clone(),
            probe_id: "request-attempt-history".to_owned(),
            obligation_plan_digest: input.obligation_plan_digest.clone(),
            claim_set_digest: input.claim_set_digest.clone(),
            binding: input.binding.clone(),
            failure_scenario_id: input.failure_scenario_id.clone(),
            failure_graph_digest: input.failure_graph_digest.clone(),
            failed_domains: input.failed_domains.clone(),
            required_obligation_atoms: BTreeSet::from(["request-history".to_owned()]),
            required_independence_atoms: BTreeSet::from(["request-history".to_owned()]),
        }
    }

    #[test]
    fn recovery_plan_is_never_promoted_to_qualified_evidence_or_action_authority() {
        let input = input();
        let result = project_decision(
            &DecisionAssessment::RequiresEvidence(Box::new(requirement(&input))),
            &input,
        );
        assert!(matches!(
            result.disposition,
            AdapterDisposition::PlanOnlyAwaitingAcquisition { .. }
        ));
        assert!(!result.evidence_qualified);
        assert!(!result.action_authorized);
        assert_eq!(result.plan_disposition, PLAN_DISPOSITION);
    }

    #[test]
    fn exact_independent_plan_is_projected_with_both_witnessed_candidates() {
        let input = input();
        let result = project_decision(
            &DecisionAssessment::RequiresEvidence(Box::new(requirement(&input))),
            &input,
        );
        let AdapterDisposition::PlanOnlyAwaitingAcquisition {
            candidate_plans, ..
        } = result.disposition
        else {
            panic!("expected plan-only recovery output");
        };
        assert_eq!(
            candidate_plans,
            vec![vec![
                "audit-record".to_owned(),
                "direct-measurement".to_owned()
            ]]
        );
    }

    #[test]
    fn decision_invariant_action_stops_without_recovering_a_failed_probe() {
        let input = input();
        let result = project_decision(
            &DecisionAssessment::Sufficient {
                decision_id: "retry-collapse-001".to_owned(),
                terminal_action_id: "retain-safe-retry-limit".to_owned(),
            },
            &input,
        );
        assert!(matches!(
            result.disposition,
            AdapterDisposition::DecisionSufficientNoAcquisition { .. }
        ));
        assert!(!result.action_authorized);
        assert!(!result.evidence_qualified);
    }

    #[test]
    fn common_cause_candidates_do_not_form_an_independent_recovery_set() {
        let mut input = input();
        input.candidates[1].failure_domains = BTreeSet::from(["domain-a".to_owned()]);
        let result = project_decision(
            &DecisionAssessment::RequiresEvidence(Box::new(requirement(&input))),
            &input,
        );
        assert!(matches!(
            result.disposition,
            AdapterDisposition::EscalateWithoutMutation {
                recovery_status: Some(RecoveryStatus::NoAdmissibleRecoveryPlan),
                ..
            }
        ));
        assert!(matches!(
            result.disposition,
            AdapterDisposition::EscalateWithoutMutation {
                recovery_status: Some(RecoveryStatus::NoAdmissibleRecoveryPlan),
                ..
            }
        ));
        assert!(!result.action_authorized);
    }

    #[test]
    fn search_limit_is_unknown_not_a_partial_optimal_plan() {
        let mut input = input();
        input.max_search_states = 1;
        let result = project_decision(
            &DecisionAssessment::RequiresEvidence(Box::new(requirement(&input))),
            &input,
        );
        assert!(matches!(
            result.disposition,
            AdapterDisposition::EscalateWithoutMutation {
                recovery_status: Some(RecoveryStatus::SearchLimitReached),
                ..
            }
        ));
    }

    #[test]
    fn mismatched_full_decision_basis_is_rejected() {
        let input = input();
        let mut req = requirement(&input);
        req.binding.scope_digest = "f".repeat(64);
        let result = project_decision(&DecisionAssessment::RequiresEvidence(Box::new(req)), &input);
        assert!(matches!(
            result.disposition,
            AdapterDisposition::InvalidDependency(_)
        ));
    }

    #[test]
    fn mismatched_failed_domain_set_is_rejected() {
        let input = input();
        let mut req = requirement(&input);
        req.failed_domains = BTreeSet::from(["different-domain".to_owned()]);
        let result = project_decision(&DecisionAssessment::RequiresEvidence(Box::new(req)), &input);
        assert!(matches!(
            result.disposition,
            AdapterDisposition::InvalidDependency(_)
        ));
    }

    #[test]
    fn missing_obligation_witness_is_rejected_not_silently_accepted() {
        let input = input();
        let mut req = requirement(&input);
        req.required_obligation_atoms = BTreeSet::from([
            "request-history".to_owned(),
            "service-postcondition".to_owned(),
        ]);
        let result = project_decision(&DecisionAssessment::RequiresEvidence(Box::new(req)), &input);
        assert!(matches!(
            result.disposition,
            AdapterDisposition::InvalidDependency(_)
        ));
    }

    #[test]
    fn unresolved_decision_escalates_even_when_a_recovery_plan_exists() {
        let input = input();
        let result = project_decision(
            &DecisionAssessment::Unresolved {
                decision_id: input.decision_id.clone(),
                reason: "terminal action remains ambiguous".to_owned(),
            },
            &input,
        );
        assert!(matches!(
            result.disposition,
            AdapterDisposition::EscalateWithoutMutation { .. }
        ));
    }
}
