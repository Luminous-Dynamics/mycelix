# OCF Ocean Observation Evidence Profile v1.0.0

**Status:** Proposed interoperability profile  
**Scope:** Scientific observations from oceanographic platforms and networks  
**Safety boundary:** Evidence and data semantics only. This profile does not authorize navigation, propulsion, actuation, vessel control, or mission execution.

## 1. Design decision

Represent an ocean observation as an immutable, content-addressed sidecar manifest attached to the existing Mycelix-DeSci canonical event stream as an `EvidenceArtifact`.

Do not add a new `ScientificEventPayload` variant for each ocean sensor or data network. The canonical event protocol has a versioned binary codec and explicit payload tags. This profile preserves wire compatibility by using the existing `EvidenceAttached` event.

The intended flow is:

1. Create or identify a `ResearchObject` of type `Dataset`, `Workflow`, or `Model`.
2. Create an `AtomicClaim` that states the scientific proposition and scope. A claim is not a measurement container.
3. Serialize one observation manifest as UTF-8 JSON and validate it against [the profile schema](../schemas/ocean-observation-manifest-v1.schema.json).
4. Store the exact manifest bytes at an immutable/content-addressed locator.
5. Compute `EvidenceArtifact.content_hash` using Mycelix `ContentHash::digest` (BLAKE3) over those exact bytes. Do not parse/re-serialize between hashing and attachment.
6. Attach it using `ScientificEventPayload::EvidenceAttached`. Existing actor, organization, signing, authorization, receipt-time authority, append-only stream, and idempotency rules remain authoritative.
7. Attach original NetCDF files, calibration certificates, processing configurations and QC reports as separate evidence artifacts when appropriate.

The manifest’s `provenance.source_file.digest` is SHA-256 of the original source file. It is intentionally distinct from the BLAKE3 digest of the manifest bytes used by Mycelix.

## 2. Granularity and scientific meaning

A manifest represents one atomic result for one observed property, one feature of interest, one phenomenon-time support and one vertical-coordinate support. A profile, glider mission, trajectory or multi-variable file should normally retain its native source artifact and use record-level manifests only where indexing or federation requires them.

The original NetCDF remains the authoritative source. A manifest is an evidence index, not a lossy replacement dataset.

The profile keeps separate:

- phenomenon time, result time and ingestion time;
- observed property and actual procedure (sensor, remote sensor, laboratory, human, derived product or model output);
- feature of interest and its geometry;
- horizontal, temporal and vertical measurement support;
- measurement uncertainty and representativeness uncertainty;
- source QC scheme/flag and separately versioned OCF diagnostics;
- owner organization and operator organization;
- source dataset, source file digest, source record and processing history.

Unknown uncertainty is `not_reported`, never silently converted to zero.

## 3. Vertical coordinates

Pressure, depth and height are different physical quantities.

- Pressure is recorded in dbar and remains pressure.
- Depth/height use metres and require an explicit vertical datum.
- Pressure-to-depth conversion must be a named, versioned processing step with the required contextual inputs (including latitude when required by the method).
- No consumer may silently relabel dbar as metres or assume a universal conversion constant.

## 4. Argo rules

For core Argo profiles, select the measurement variable according to `DATA_MODE`:

- `R`: raw parameter variable (for example `TEMP`, `PSAL`, `PRES`).
- `A` or `D`: adjusted variable (for example `TEMP_ADJUSTED`) and corresponding adjusted QC/error variables when available.

For BGC profiles, use `PARAMETER_DATA_MODE` for the specific parameter. A profile-level `DATA_MODE` is not enough to infer whether a BGC parameter has adjusted values. Do not silently fall back from an adjusted BGC variable to a raw variable. Record the selected variable, applicable mode, QC variable and uncertainty/error variable.

An Argo GDAC index row is a discovery reference, not proof that the referenced file is valid. Validate the actual NetCDF file, global attributes, dimensions, mode, variable, QC and error fields. Preserve and hash the source file and the index snapshot used for selection.

## 5. OceanGliders OG1.0 and QC interoperability

Preserve native mission-level NetCDF, CF/ACDD metadata, mission/trajectory identity, along-track positioning and original sensor variables. OG1.0 QC and Argo QC must remain associated with their declared schemes.

Never map numeric QC flags across schemes by integer value. In particular, Argo/IODE and QARTOD flag value `2` do not have the same meaning. The profile preserves the original scheme, value and documented meaning. OCF diagnostics are additional assessments and do not rewrite the source flag or source bytes.

A QC flag is not an independent scientific attestation.

## 6. OGC SensorThings 2.0 relationship

This profile maps to SensorThings/OMS concepts but does not claim to implement the full API:

| SensorThings concept | OCF profile |
|---|---|
| Thing / Host | `platform` |
| Sensor / Observer | `sensor` and `observation.procedure` |
| ObservedProperty | `observation.observed_property` |
| Observation | `observation` |
| FeatureOfInterest | `observation.feature_of_interest` |
| phenomenonTime / resultTime | corresponding observation fields |
| Datastream | dataset-level grouping by platform, sensor, observed property and unit |
| HistoricalLocation | source dataset or separately versioned platform-location record |

An adapter must use the official SensorThings entity and endpoint semantics when exchanging with a SensorThings service. This profile is not a replacement API and does not redefine OGC terms.

## 7. Access and sovereignty

The `access` field describes classification and licensing; it is not itself an authorization grant. Retrieval must be enforced by Mycelix policy and the artifact store.

Do not publish restricted platform locations, sensitive ecological coordinates, personal data, infrastructure-sensitive information or embargoed research merely because a manifest is schema-valid. Discoverability does not imply permission to retrieve the source artifact.

## 8. Conformance requirements

A conforming producer MUST:

1. Validate the exact profile version and reject unknown non-extension fields.
2. Preserve the original source file and source QC flags unchanged.
3. Declare the QC scheme explicitly; do not infer a universal numeric flag meaning.
4. Preserve pressure/depth/height semantics and vertical datum.
5. Separate measurement uncertainty from representativeness uncertainty.
6. Preserve phenomenon time, result time and ingestion time separately.
7. Record the exact source record, source file SHA-256 and processing version.
8. Record Argo core `DATA_MODE` or BGC `PARAMETER_DATA_MODE` and the selected variable.
9. Attach the exact manifest bytes as a Mycelix evidence artifact using BLAKE3.
10. Keep data access authorization separate from descriptive classification.

A conforming consumer MUST:

1. Verify the Mycelix evidence artifact BLAKE3 digest against the retrieved exact manifest bytes.
2. Verify the source file SHA-256 when the source file is available.
3. Validate the manifest schema and cross-field invariants.
4. Decode QC flags only under their declared scheme.
5. Treat unavailable calibration, uncertainty or provenance as unknown—not as a positive quality assertion.
6. Preserve contradictory source metadata and surface it for curator review rather than silently choosing a value.

## 9. Reference validator

Install the optional dependency and run:

```bash
python -m venv .venv-ocean-profile
. .venv-ocean-profile/bin/activate
pip install -r tools/requirements-ocean-profile.txt
python -m unittest discover -s tools/tests -v
python tools/validate_ocean_manifest.py \
  --schema schemas/ocean-observation-manifest-v1.schema.json \
  --manifest examples/ocean-observation-manifest-v1.example.json \
  --source-file examples/ocean-observation-source-fixture.json
```

The validator checks Draft 2020-12 schema constraints and cross-field Argo/time/vertical-coordinate rules. It is not a NetCDF parser, complete Argo importer, QARTOD implementation, SensorThings client or scientific certification system.

## 10. References

- Mycelix-DeSci canonical event model: [scientific_events.rs](../src/core/src/scientific_events.rs) and [Canonical Event API](CANONICAL_EVENT_API.md).
- Argo: [How to use Argo profile files](https://argo.ucsd.edu/data/how-to-use-argo-files/) and [Data from GDACs](https://argo.ucsd.edu/data/data-from-gdacs/).
- OceanGliders: [OG1.0 format user manual](https://oceangliderscommunity.github.io/OG-format-user-manual/OG_Format.html).
- OGC: [SensorThings API 2.0](https://docs.ogc.org/is/23-019/23-019.html).

## 11. Non-goals

This profile does not establish sensor calibration, QARTOD certification, scientific truth, operational vessel capability, real-time navigation authority or maritime regulatory compliance. It records evidence and meaning so those questions can be independently evaluated.
