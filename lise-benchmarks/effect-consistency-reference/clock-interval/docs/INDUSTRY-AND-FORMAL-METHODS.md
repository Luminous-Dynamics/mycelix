# Industry and Formal-Methods Comparison — LISE Clock-Interval Adapter v0.1

## 1. Google Spanner TrueTime: closest architectural analogue

Spanner's TrueTime API returns a bounded interval rather than a point estimate. Spanner uses the interval to assign transaction timestamps and waits out uncertainty before making commits externally visible. Google Cloud documents this as a time service with bounded uncertainty and a commit-wait step.

**What to reuse conceptually**
- Represent readings as [earliest, latest], not an unqualified timestamp.
- Preserve a calibrated upper bound for uncertainty.
- Treat unavailable or out-of-SLA time evidence as a safety state, not as zero uncertainty.
- Measure uncertainty and latency together.

**Important difference**
TrueTime is an integrated, tightly operated time service plus transaction protocol. This LISE adapter verifies event histories that may come from independently operated hosts and imperfect clock evidence. It does not operate a time service, establish the interval's truth, implement commit-wait, or provide external consistency.

Reference: https://docs.cloud.google.com/spanner/docs/true-time-external-consistency

## 2. IEEE 1588 PTP: synchronization protocol, not automatic truth

IEEE 1588-2019 defines Precision Time Protocol (PTP) for synchronizing heterogeneous networked clocks. The standard supports profiles, grandmaster relationships and sub-microsecond synchronization in suitable designs; it also specifies correction for path asymmetry when asymmetry values are known. The published standard has amendments, so a deployment must pin the actual profile and amendment set.

**Mycelix implication:** a PTP label is not proof of a valid uncertainty bound. Appraisal evidence must bind the PTP profile/version, grandmaster identity and traceability, path-delay/asymmetry assumptions, servo lock/holdover state, offset and frequency-error estimates, last synchronization time and maximum drift rate, host clock identity and boot ID, and freshness of signed measurements.

PTP sources with unknown path asymmetry, servo unlock, unsupported timestamping hardware, or expired calibration must defer high-impact cross-host ordering.

Reference: https://standards.ieee.org/ieee/61588/10624/1588/6825/

## 3. Jepsen: fault injection and real histories

Jepsen runs operations against distributed systems while a nemesis injects faults such as process kills, pauses, partitions and clock skew, then records and checks operation histories. LISE #7068 currently exercises a same-host multi-process runtime experiment; the specified two-host fault campaign is future work.

Next fault campaigns should include physical-host clock skew and offset steps, asymmetric network delay/loss, PTP grandmaster loss and holdover, NTP/PTP source disagreement, host suspend/resume and VM migration, reboot/boot-ID change and stale calibration, partitioned clock-distribution service, and coordinator failover concurrent with time-source failover.

Reference: https://github.com/jepsen-io/jepsen

## 4. Porcupine, Knossos, Elle, and #6971: different checking strengths

- Porcupine is a fast linearizability checker using executable sequential models and P-compositional optimization. It is a useful independent performance/correctness comparison for suitable histories.
- Knossos is a Jepsen linearizability checker; its repository cautions that findings should be checked carefully.
- Elle analyzes transactional consistency anomalies through dependency-graph reasoning; it addresses a related but different problem from one-shot linearizability.
- LISE #6971 is the currently pinned independent checker and owns this project's concurrent reservation history contract.

Do not replace #6971 inside this adapter. A future held-out corpus can be adapted to Porcupine and a second checker to detect checker-specific mistakes. All checkers must receive identical semantics, operation fingerprints, invocation/completion information and model bounds. Disagreement requires adjudication, not majority vote.

References:
- Porcupine: https://github.com/anishathalye/porcupine
- Knossos: https://github.com/jepsen-io/knossos
- Elle: https://github.com/jepsen-io/elle

## 5. Proposed SOTA comparison experiment

Use one frozen history corpus and compare naive scalar UTC-center ordering; cross-host wall-clock ordering without uncertainty; host-local monotonic ordering only; interval-aware strict precedence; interval-aware precedence plus causal-event edges; a TrueTime-like synthetic bounded-clock control; and Porcupine/another checker on the same derived partial-order scenarios where the operation model is representable.

Measure false robust-pass on known ambiguous/negative controls, false rejection and deferral on known valid controls, relation scenarios and sequentializations checked, checker disagreement, p50/p95/p99 verification time and peak memory, sensitivity to uncertainty width/call count/contention, and behavior under invalid calibration/source disagreement.

Do not claim to beat TrueTime's production accuracy or Porcupine's checker performance. The meaningful differentiator is conservative composition of clock-evidence provenance, bounded uncertainty, causal constraints and a pinned independent checker.

## 6. Further paradigm shift: time as evidence with provenance

A future time-evidence object should carry its own dependency graph:

clock hardware -> synchronization source -> grandmaster -> network path -> calibration -> host boot -> event timestamp -> operation history.

The uncertainty interval should expand with elapsed time under a declared oscillator drift-rate bound and holdover profile. A change in source, grandmaster, network route, boot ID, servo state, calibration or drift bound invalidates affected intervals and downstream histories.

Multiple time sources should not be averaged blindly. If independently appraised intervals for the same event have an empty intersection, preserve the contradiction and defer or quarantine. Intersect only when assumptions guarantee that each interval encloses the same true event time. A source quorum must include clock-domain diversity, not merely multiple NTP/PTP endpoints on the same infrastructure.

This is a research proposal, not implemented by v0.1.