# OIRB v0.5 — Follow-up Audit Items

The independence-gate branch intentionally preserves the legacy score's behavior. Source inspection identified the following issues for a separately reviewed migration.

## 1. Temporal validity is conflated with freshness

In `mycelix-workspace/sdk/src/dkg/confidence.rs`, `time_decay_confidence` returns 1.0 when `created_at == 0` or `current_time <= created_at`. A missing or future timestamp therefore receives no decay. A follow-up should represent timestamp status explicitly:

- valid and within accepted clock-skew bounds;
- missing;
- future/clock-skewed;
- malformed/untrusted.

Missing or future timestamps should not silently receive maximum freshness. Freshness is not truth and must remain domain-specific.

## 2. Assessor/process-state metric can change proposition score

The current `calculate_confidence` path can multiply the proposition score by a Phi-derived combined multiplier. A system-coherence or assessor-process metric is not empirical evidence for the external proposition being evaluated.

A versioned redesign should separate:

- **claim evidence profile:** evidence relevance, independent-origin bounds, contradiction state, temporal validity, provenance, uncertainty and calibration;
- **assessor/process profile:** coherence, completeness, review status, runtime health and other properties of the process that produced the assessment.

Process quality can determine whether an assessment needs review; it should not increase the evidential support of a proposition.

## 3. Weighted confidence is not calibrated probability

The existing fixed weights and thresholds are heuristic policy parameters. They must not be described as calibrated probabilities without out-of-sample reliability analysis and domain/task labels.

A future calibration programme should compare:
- Brier score and log loss only where probabilistic semantics are justified;
- reliability diagrams and expected calibration error, with known limitations;
- selective-risk / coverage curves;
- subgroup/domain calibration;
- shift and temporal drift;
- ablations of attestation count, reputation, source domains, time, consistency and Phi.

## 4. Correlated evidence and source independence

The new `dkg::independence` gate addresses only the count of canonical origins returned by a trusted adapter. The adapter must distinguish common publisher origin from common dataset, laboratory, measurement device, analyst, model, translation or derivative summary. Distinct publishers do not automatically imply independent measurements.

## Required migration discipline

- Preserve old behavior behind a versioned legacy scorer.
- Add a typed evidence profile rather than replacing one scalar with another opaque scalar.
- Use held-out, independently adjudicated cases.
- Run property tests and multi-agent sweettests.
- Publish calibration and failure results, not only threshold pass rates.
- Do not infer consciousness, moral status, or proposition truth from Phi or other internal process metrics.
