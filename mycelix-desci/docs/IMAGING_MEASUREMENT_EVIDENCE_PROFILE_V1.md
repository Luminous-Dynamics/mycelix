# Imaging Measurement Evidence Profile v1

**Status:** Proposed integration profile; documentation only.  
**Date:** 2026-12-16.  
**Canonical owner:** Mycelix-DeSci scientific event kernel.  
**Related systems:** Symthaea optics/perception; Symtropy physical and numerical assurance; Luminous Imaging Systems benchmark protocols.

## 1. Purpose and non-goals

This profile specifies how imaging experiments, raw sensor observations, calibration artifacts, reconstruction outputs, benchmark evaluations and independent physical references should be represented using the existing Mycelix-DeSci model.

It does not create a second scientific event ledger, duplicate ResearchObject, AtomicClaim, EvidenceArtifact or Attestation, define a new truth/confidence score, or make a hash/signature equivalent to physical validation.

The canonical objects and signed event path remain those in the existing scientific_events.rs, scientific_authority_audit.rs and scientific_governance.rs modules. Large binary datasets remain external content-addressed artifacts referenced by EvidenceArtifact; they must not be embedded in event records.

## 2. Research-object mapping

Use the existing ResearchObjectType values:

| Existing type | Imaging use |
|---|---|
| Dataset | Raw frame sequences, event streams, calibration recordings, reference measurements, derived fields and frozen benchmark partitions |
| Software | Capture adapters, sensor firmware, calibration and reconstruction code, benchmark scorers, instrument-control firmware |
| Workflow | Exact end-to-end acquisition, processing, scoring and release procedure |
| Protocol | Preregistration, calibration procedure, test split, measurement uncertainty budget and acceptance gates |
| Model | Optical model, event-generation model, flow estimator, temporal estimator, calibration model and uncertainty model |
| Manuscript | Paper, report, technical note or independent replication report |

A hardware instrument may be represented as ResearchObjectType::Other("instrument") only if the existing type system needs an explicitly addressable instrument object. Do not create a competing instrument registry just for imaging.

## 3. Atomic claims must be narrow

Create separate atomic claims for distinct propositions. Avoid a single umbrella claim such as "the camera is accurate" or "the new camera beats state of the art".

Examples:

1. Sensor characterization: "Instrument I, in hardware/firmware mode M and temperature range T, satisfies the declared EMVA 1288 measurement profile within the stated uncertainty."
2. Spatial response: "Camera/lens configuration C measured using protocol P has the declared e-SFR/s-SFR curve for field locations and wavelengths W."
3. Temporal behavior: "The acquisition chain preserves event timestamps within the measured dispersion envelope at event-rate profile R."
4. Calibration: "The calibration model and reference artifacts support a traceable coordinate mapping over domain D and interval T."
5. Algorithm reproduction: "Implementation A reproduces the pinned baseline under protocol P and exact dataset split S."
6. Measurement performance: "On physical experiment E, estimator A achieves the stated velocity error and coverage against independent reference instrument R."
7. Adaptive acquisition: "Policy A reduces resource use under the declared budget while satisfying coverage, latency, fault-detection and negative-control gates."

Every claim states a scope: sensor mode, lens, aperture, wavelength, exposure, field region, environment, data release, algorithm commit, protocol version and operating envelope as applicable.

## 4. Evidence-artifact classes belong in the attached profile manifest

Do not add a parallel evidence type system to the event kernel. The versioned imaging manifest attached as a content-addressed evidence artifact should classify each item using a controlled evidence_class field:

- direct_sensor_observation
- reference_instrument_observation
- calibration_observation
- deterministic_transform
- reconstruction
- prediction
- simulation
- synthetic_fixture
- unknown_or_unqualified

These classes express the epistemic role of an artifact, not its quality or truth. A reconstruction cannot be relabeled as a direct observation. A synthetic fixture is never evidence of physical sensor performance. Predictions remain distinct from observations. If lineage is incomplete, use unknown_or_unqualified and block claims that require the missing provenance.

## 5. Minimum attached measurement manifest

The content-addressed manifest should include, where relevant:

### Identity and bytes
- Profile identifier and version.
- Research-object and claim identifiers.
- Dataset release and immutable source identifier.
- Exact artifact locator and availability state.
- Byte length and checksums, with the algorithm explicitly named for every digest.
- Media type, schema/version and license.
- Acquisition start/end times and clock domain.

**Digest rule:** the current Mycelix ContentHash implementation is BLAKE3. Use it for the canonical EvidenceArtifact.content_hash. If the source publisher or an external benchmark additionally requires SHA-256 or MD5, preserve those as separately labelled checksum entries. Never place SHA-256 bytes into a field that the canonical kernel interprets as BLAKE3.

### Instrument and optical configuration
- Manufacturer, model, hardware revision, sensor serial/identity where policy permits, firmware and interface versions.
- Sensor modality: frame, DVS event, spike/integrate-and-fire, thermal, spectral, depth or hybrid.
- Resolution, pixel pitch, ROI, bit depth, readout mode, global/rolling shutter and trigger mode.
- Lens identity, focal length, f-number, focus distance and calibrated field region.
- Wavelength/spectral band, filter and illumination geometry.
- Exposure or event threshold, gain, bias, temperature and operating mode.
- Measured event rate, burst profile, buffer occupancy, overflow/drop counters and transport counters.
- Distinguish deterministic latency, timestamp dispersion/jitter, arbitration delay and measured pulse-response settling. Do not use one as a proxy for another.

### Time and geometry
- Clock identity and timebase.
- Hardware sync method and pulse artifact digest.
- Clock mapping model/version, offset, drift, residual distribution and validity interval.
- Camera intrinsics/extrinsics, distortion/refraction model and calibration artifact references.
- Coordinate-frame identifiers, handedness, axis direction, physical units and sign convention.
- Calibration validity region, temperature and environmental conditions.

### Processing lineage
- Ordered processing DAG with input/output artifact identities.
- Exact source repository and immutable commit SHA for each component.
- Build/compiler/toolchain and dependency lockfile digests.
- Model/estimator family, version, parameter configuration and random seed.
- Preprocessing, filtering, temporal aperture, interpolation, resampling, compression and discarded-data policy.
- Distinguish lossless transformations from lossy operations.
- Preserve raw inputs; derived artifacts never overwrite their parents.

### Metrology and uncertainty
- Calibration reference and traceability chain.
- Pixel localization covariance and calibration parameter uncertainty.
- Clock and synchronization uncertainty.
- Optical model discrepancy, refractive-window and wavelength effects.
- Reconstruction/model uncertainty and any conformal or empirical calibration procedure.
- Correlations and common-mode assumptions; do not combine correlated terms as independent.
- Reference-instrument identity, calibration validity and uncertainty.
- Separate conditional/model-based uncertainty from systematic components that remain unmeasured.
- State whether intervals refer to pixels, individual vectors, frames, full fields or temporal blocks.

### Benchmark and decision record
- Preregistered protocol URI/version/digest.
- Dataset split identifiers and proof that training/validation/test partitions are not mixed.
- Hyperparameter selection and calibration partitions.
- Frozen prediction artifact digest and freeze timestamp before reference labels are opened.
- Per-condition metrics, uncertainty intervals, coverage, valid-track fraction, missingness and failure counts.
- Latency p50/p95/p99, energy, bytes moved, peak memory and sustained operating duration where measured.
- Negative controls and injected-fault outcomes.
- Exact command, environment and verifier version.
- Explicit status: planned, source_authored, synthetic_tested, real_data_scored, physically_validated, or independently_replicated.

A planned protocol, synthetic result, real-dataset score and physical validation are different evidence states. Never promote one to another by wording alone.

## 6. Event and attestation workflow

Use existing signed events:

1. ClaimProposed for each scoped measurement or performance proposition.
2. EvidenceAttached for raw-data manifests, calibration manifests, instrument configuration, pipeline source/lockfile, output and scoring artifacts.
3. AttestationRecorded for review, computational reproduction, independent replication, critique, conflict disclosure or correction.
4. Use existing correction/withdrawal/supersession events when evidence changes. Do not rewrite history or delete a failed result.

For ComputationalReproduction and IndependentReplication, the existing validator requires evidence identifiers and a versioned protocol_reference. Use a pinned protocol release and immutable source commits, not a mutable branch name.

A computational reproduction is not an independent replication. Re-running the same code on the same data can establish computational reproducibility, but not independent physical confirmation.

## 7. Scientific and security boundaries

- A cryptographic hash establishes byte identity, not data correctness or physical truth.
- A valid signature establishes attribution to a key; authority receipts establish authorization at receipt time. Neither establishes scientific validity.
- A calibration target does not prove calibration outside its traceable domain.
- A camera self-test only checks components exercised by the reference path.
- A sensor-plane reference source does not test the front lens, filters or external optical path if it bypasses them.
- A through-lens reference tests more of the optical chain, but still does not replace an externally calibrated chart, collimator, spectral source or independent measurement instrument.
- A monitor that shares the same unverified failure mode as the reference source is not an independent witness.
- A model prediction or reconstructed field is not a direct observation.
- A reference field generated from the same recording is not an independent physical ground truth.
- A high precision score on accepted measurements does not establish adequate recall or full-field coverage.
- An adaptive ROI policy must preserve randomized full-field audit windows and report inclusion probabilities, nonresponse and selection bias.

## 8. First integration slice

For the Luminous Imaging Systems programme:

1. Register the programme protocol as a ResearchObjectType::Protocol.
2. Register each dataset release as a separate Dataset object.
3. Register the Symthaea optics crate and imaging pipeline as immutable Software objects with repository commit SHAs.
4. Register each physical capture or software-only benchmark run as a Workflow object.
5. Attach the instrument/capture manifest, raw source data, calibration artifacts, processing graph, frozen prediction archive and evaluation report as separate EvidenceArtifact records.
6. Create narrow AtomicClaim objects for sensor characterization, optical SFR, timing, calibration, reconstruction and physical validation.
7. Record computational reproduction only after the exact pinned command has actually run.
8. Record physical validation only after comparison against an independently calibrated reference.
9. Rebuild the deterministic claim projection and confirm that support, non-support, inconclusive results, critiques and corrections remain separately visible.

## 9. Existing canonical references

- mycelix-desci/src/core/src/scientific_events.rs
- mycelix-desci/src/core/src/scientific_authority_audit.rs
- mycelix-desci/src/core/src/scientific_governance.rs
- mycelix-desci/README.md
- mycelix-desci/docs/architecture/BLACK_HOLE_RESEARCH_EVIDENCE_INTEGRATION.md

This profile is documentation against the existing canonical event kernel. It intentionally introduces no new event store, ledger, global trust score, or truth-by-consensus mechanism.
