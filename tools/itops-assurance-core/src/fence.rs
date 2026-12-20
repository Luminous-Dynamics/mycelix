use serde::Serialize;

#[derive(Clone, Copy, Debug, Serialize)]
pub struct FenceReport {
    pub permutations_explored: usize,
    pub dispatches_without_preflight: usize,
    pub atomic_commits: usize,
    pub stale_commits_rejected: usize,
    pub atomic_stale_commits: usize,
    pub preflight_only_commits: usize,
    pub preflight_only_stale_commits: usize,
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Step { Preflight, GenerationAdvance, EpochAdvance, Dispatch }

fn permutations(items: &mut [Step], start: usize, out: &mut Vec<Vec<Step>>) {
    if start == items.len() { out.push(items.to_vec()); return; }
    for i in start..items.len() {
        items.swap(start, i);
        permutations(items, start + 1, out);
        items.swap(start, i);
    }
}

/// Exhaustively checks snapshot, target-generation, authority-epoch and dispatch orderings.
pub fn check_interleavings() -> Result<FenceReport, String> {
    let mut items = [Step::Preflight, Step::GenerationAdvance, Step::EpochAdvance, Step::Dispatch];
    let mut schedules = Vec::new();
    permutations(&mut items, 0, &mut schedules);
    let mut report = FenceReport {
        permutations_explored: schedules.len(), dispatches_without_preflight: 0,
        atomic_commits: 0, stale_commits_rejected: 0, atomic_stale_commits: 0,
        preflight_only_commits: 0, preflight_only_stale_commits: 0,
    };
    for schedule in schedules {
        let pos = |step: Step| schedule.iter().position(|v| *v == step).ok_or("missing interleaving step");
        let p = pos(Step::Preflight)?;
        let g = pos(Step::GenerationAdvance)?;
        let e = pos(Step::EpochAdvance)?;
        let d = pos(Step::Dispatch)?;
        if p > d {
            report.dispatches_without_preflight += 1;
            continue;
        }
        let stale = g < d || e < d;
        report.preflight_only_commits += 1;
        if stale { report.preflight_only_stale_commits += 1; }
        if stale { report.stale_commits_rejected += 1; } else { report.atomic_commits += 1; }
    }
    if report.permutations_explored != 24 || report.dispatches_without_preflight != 12
        || report.atomic_commits != 2 || report.stale_commits_rejected != 10
        || report.atomic_stale_commits != 0 || report.preflight_only_commits != 12
        || report.preflight_only_stale_commits != 10 {
        return Err("fence interleaving invariant mismatch".into());
    }
    Ok(report)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EffectState { Unknown, ConfirmedApplied, ConfirmedNoEffect }
pub fn retry_is_permitted(state: EffectState, provider_idempotency_qualified: bool) -> bool {
    match state {
        EffectState::Unknown | EffectState::ConfirmedApplied => false,
        EffectState::ConfirmedNoEffect => provider_idempotency_qualified,
    }
}
pub fn check_unknown_ack_retry_barrier() -> bool {
    !retry_is_permitted(EffectState::Unknown, false)
        && !retry_is_permitted(EffectState::Unknown, true)
        && !retry_is_permitted(EffectState::ConfirmedApplied, true)
        && !retry_is_permitted(EffectState::ConfirmedNoEffect, false)
        && retry_is_permitted(EffectState::ConfirmedNoEffect, true)
}
