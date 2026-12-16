# Photonic Mycelium: benchmark and industry comparison

Status: benchmark protocol; targets are proposals, not measured results.
Date: 2026-12-16

## Competitive landscape

| Work | Demonstrated scope | Implication for Photonic Mycelium |
|---|---|---|
| Event Ellipsometer, CVPR 2025 | Event-based Mueller-matrix video, 30 fps, rotating QWPs, event-derived constraints, physical filtering and spatial/temporal refinement | Event-based Mueller imaging is established prior art. Compete on noise-aware likelihood, loss handling, calibration, blind dynamics and measured system cost. |
| Event-based photonic extreme learning machine, Optics Letters 2026 | Experimental event-camera readout of optical random features; first-event time, binary activation and event count | Event readout as photonic-computing interface is established. Compete on task-conditioned event coding and robust drift calibration. |
| MMPD-Bench, ICML 2026 | 21,412 real Mueller observations; 16 baseline variants; four specialized test sets; fidelity, physical consistency, robustness and efficiency | Use its real-data benchmark style and baselines. Do not claim superiority without matched protocol and held-out external sets. |
| 2026 photonic accelerator perspective | Identifies optical I/O, losses, calibration, reconfigurability, footprint and edge/cloud integration as key deployment barriers | Avoid optical-core-only TOPS/W claims. Include complete system boundary. |
| 2026 3D photonic neural-network chip | Programmable 3D waveguide architecture; reported 6,554 TOPS, 93% MNIST accuracy and 94% pattern-generation fidelity | Throughput and accuracy are architecture/task specific. Compare only with matched precision, I/O, system boundary and task. |

## Mandatory baseline matrix

Every paper-quality experiment should include as applicable:

1. Frame-only Mueller polarimetry.
2. Published Event Ellipsometer derivative estimator.
3. E79 ideal exact threshold-pair estimator.
4. Proposed interval-censored event likelihood.
5. Hybrid event + periodic frame/keyframe estimator.
6. Classical constrained optimization / physical Mueller projection.
7. MMPD-Bench representative neural baselines where the task and dataset align.
8. A digital task-specific baseline for downstream classification or inference.

## Non-compensatory scorecard

Never average these into one score. Report separately:

- Numerical fidelity: normalized Mueller error, elementwise error, derived optical parameter error.
- Physical validity: pre-projection invalidity rate, post-projection validity, projection displacement.
- Calibration: ON/OFF threshold error, drift, calibration sample count, calibration age.
- Robustness: packet loss, burst loss, saturation, background activity, timestamp jitter, scene dynamics, domain shift.
- Temporal: acquisition time, reconstruction latency p50/p95/p99, change-detection delay.
- Data: events/pixel/s, event bytes, keyframe bytes, metadata and retransmissions.
- Photons: incident/detected photon budget and dose.
- Energy: laser/source, modulators/motors, event sensor, FPGA/CPU/GPU, ADC/interface, memory, cooling and calibration.
- Statistical reliability: confidence intervals, independent seeds, uncertainty coverage, abstention and false confident output.
- Manufacturability: calibration transfer across devices, run-to-run variation, temperature and aging.

## Proposed go/no-go targets

| Gate | Proposed target | Qualification condition |
|---|---:|---|
| Mueller error | At most 5% worse than frame reference | Same scene, photon budget and task; external holdout |
| Data reduction | >=2x | Count all event packets, keyframes, headers and retries |
| Coverage | 93–97% for nominal 95% intervals | Independent calibration and test distributions |
| Packet loss | Zero silent predecessor bridging | Random, burst, reorder and restart fault injection |
| Physical validity | 100% of accepted estimates pass declared physical test | Also report pre-projection invalidity and projection size |
| Dynamic scene | Blind change detection with bounded false alarms | Split by scene and device, not random pixels |
| Energy-delay | >=2x improvement | Measured wall-plug complete system at matched quality |
| Reproducibility | Independent rerun and signed receipts | Fixed code/data/firmware/calibration identity |

Targets are deliberately stringent and may prove infeasible. Failure is informative; do not relax gates after observing test results.

## Claims discipline

- A simulated result is not a physical result.
- A synthetic dataset is not an external benchmark.
- A projected energy estimate is not measured energy.
- A high optical-core throughput is not complete-system throughput.
- Physical projection can make an estimate valid but cannot restore information lost to poor observability.
- A supplied change point is not blind change detection.
- A threshold-equality derivation is only exact under its explicit ideal sensor assumptions.
