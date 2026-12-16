# Photonic Mycelium Research

Research-stage photonic computing work and evidence protocols for the Luminous Dynamics ecosystem.

This directory is a research record, not a claim of deployed hardware or qualified photonic acceleration.

## Research cycles

- [E80–E83 research plan](E80-E83-research-plan.md) — interval-censored reconstruction, lineage, blind change detection and active acquisition.
- [E84–E87 research expansion](E84-E87-research-expansion.md) — joint sensor/channel likelihood, observability certificates, robust dual-control acquisition and physical information preservation/memory.
- [Benchmark and industry matrix](benchmark-and-industry-matrix.md) — direct baselines, non-compensatory qualification gates and complete-system accounting.

## Strategic research thesis

Photonic Mycelium investigates physical information processing under incomplete observation: what was measured, what was not observable, what may have been lost, what information survived physical transformations, and when a system must request another measurement or abstain.

## Architecture separation

- Symthaea: discovery, representation, planning and acquisition-policy hypotheses.
- Symtropy: deterministic optical forward models, sensor simulation, physical constraints and numerical qualification.
- Mycelix: provenance, authorization, dataset/calibration custody, evidence receipts and independent verification.
- Platform/compiler: selects event, frame or hybrid execution only from qualified measured device profiles.

All performance targets are proposed gates until supported by independent measured hardware evidence. No SOTA advantage is claimed by the research specifications alone.

## Initial executable contract prototype

The first dependency-free Rust contract/oracle is in the same repository workspace:

- [photonic-observation crate](../../../crates/photonic-observation/)
- 75 deterministic contract tests passed focused CI on current branch head `2c1f2cd63a5d0f4175c448914bb890b841321658`; Rust formatting passed and all 75 tests passed, with no failures. [Run 49769138896](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49769138896).
- Suggested focused command: `cd mycelix-workspace/crates/photonic-observation && cargo test --offline`

The prototype covers qualified no-event intervals, explicit sensor/calibration/clock/transport states, interval-aware timestamp lineage, virtual log-intensity eventization, an equal-update scalar event/frame comparator with timestamp-uniform frame selection, instrument-bound calibration validity and manifest/standard-capture digest binding, first-order sensor response with explicit refractory policies, and non-compensatory per-pixel ON/OFF calibration adequacy. It is not a physical camera simulator, point-process estimator, Mueller solver, cryptographic verifier, or hardware result.

The package is intentionally excluded from the aggregate Mycelix Cargo workspace
resolver because the monorepo has unrelated workspace-wide metadata constraints.
It remains in the same Mycelix repository and has its own focused Cargo test
boundary. A dedicated path-filtered workflow is included for subsequent eligible
pull-request or main-branch events; its presence is not itself a test result.

- [Symthaea PEK integration contract](SYMTHAEA-PEK-INTEGRATION.md) — maps existing synthetic PEK E80–E92 work to Mycelix provenance, calibration custody, observation-integrity and verification responsibilities.

- [PMPC-001 measurement-plan compiler](PMPC-001-measurement-plan-compiler.md) — proposed observability-aware compiler for classical optical measurement plans, fail-closed admission and runtime evidence.
- [E93 rate-matched event/frame crossover](E93-rate-matched-event-frame-crossover.md) — virtual eventization, measured sensor profiles, matched update/byte/physical budgets and event/frame/hybrid operating-envelope evaluation.
- [E94 measured-profile sensor dynamics](E94-measured-profile-sensor-dynamics.md) — first-order temporal response, refractory reference policies and device-profile promotion gates.
- [E95 per-pixel calibration adequacy](E95-per-pixel-calibration-adequacy.md) — exact ROI coverage, per-pixel ON/OFF residual and held-out interval-coverage gates, and low-rank escalation.

The virtual eventization oracle retains the first source sample as a
trace-domain reference anchor, represents each crossing as an interval between
source samples, and fails closed when the input sampling cannot resolve
multiple threshold crossings. It cannot recover an excursion that crosses and
returns between source samples, and the trace anchor is not independent
photometric calibration. Its E93 comparator matches update counts against
time-uniform frame samples, reports zero-order-hold RMSE and explicit modeled
bytes, but does not simulate physical refractory response, analog low-pass
filtering, noise, transport faults or energy.

The calibration coverage validator binds a pre-verified calibration manifest to
instrument, firmware, optical-channel and environmental identity, requires the
full acquisition interval to fit inside its validity interval, and compares the
manifest and raw-standard SHA-256 digests. It does not compute hashes, authenticate
signatures or prove metrological traceability.
