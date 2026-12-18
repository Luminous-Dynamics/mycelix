# UPAB: clock-interval linearizability qualification v0.1

## Comparison baselines

| Baseline | Semantics | Adapter extension |
|---|---|---|
| Scalar UTC center ordering | Assumes one timestamp is exact | Retains measured uncertainty intervals |
| Per-host monotonic order | Comparable only within one host/boot | Uses it locally and refuses cross-host comparisons |
| LISE #6971 | Independent reservation-history checker | Reuses it for each candidate sequentialization |
| LISE #7041 TLA+ draft | Abstract provider-fencing transition model | Adds measured-history ordering uncertainty as an input |
| LISE #7068 two-process journal | Same-host independent-process race/recovery | Complements it with cross-host interval appraisal; does not claim a two-host runtime result |

## Non-compensatory gates

| Metric | Proposed target |
|---|---:|
| False robust-pass on frozen uncertain/negative histories | 0 |
| Cross-host monotonic counters compared | 0 |
| Uncertainty silently accepted as pass | 0 |
| Missing/stale clock appraisal treated as verified | 0 |
| Event bound to wrong call/operation/fingerprint | 0 |
| Candidate order violating a strict interval edge accepted | 0 |
| Candidate sequentialization not checked by pinned #6971 oracle | 0 |

## Measurements

Record robust-pass / uncertain / non-linearizable / defer / deny frequencies; pairwise relation sets; relation scenarios enumerated; candidate orders; checker calls; p50/p95/p99 CPU time; uncertainty/defer rate; and exact CI reproduction.

A high deferral rate can reflect genuine lack of clock evidence or conservative pairwise over-approximation. Measure those separately. Do not lower uncertainty bounds simply to improve acceptance.

## Current finite result

The independent relation-calculus unit oracle exhausts 1,521 two-call interval combinations in a bounded integer-nanosecond domain and compares the result to every realizable timestamp assignment with invocation strictly before response. This is a finite calculus check, not a production clock or distributed-system proof.

## Required follow-on work

- Replace synthetic calibration fixtures with clock offset/drift evidence collected on two independently operated physical hosts.
- Validate uncertainty propagation against PTP grandmaster monitoring, holdover, asymmetry, and clock-step events.
- Add multi-host clock-domain constraints to reduce pairwise Cartesian over-approximation while proving no real assignment is excluded.
- Inject skew, asymmetry, offset jumps, holdover, source loss, reboot/boot-ID change, and calibration expiry.
- Check exact histories with #6971 and formal transition assumptions with #7041.
