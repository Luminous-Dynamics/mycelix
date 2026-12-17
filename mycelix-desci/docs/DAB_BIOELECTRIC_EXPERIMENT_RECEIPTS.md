# DAB bioelectric experiment receipts in Mycelix-DeSci

## Canonical integration

DAB produces a domain-specific experiment receipt. It is serialized as a versioned JSON artifact and attached to the existing Mycelix-DeSci append-only scientific event stream using the canonical EvidenceArtifact and EvidenceAttached event.

This does not create a parallel claim model, event log, authority system, consensus counter or truth score. The existing event kernel remains responsible for signed event envelopes, content-addressed artifact references, actor authorization, receipt-time authority evidence, attestations and deterministic evidence projections.

## Receipt contents

Study/claim identifiers, laboratory, protocol version, design, receipt-creation time and data-collection start time; preregistration and outcome-access time; dataset, protocol, analysis source, environment, raw-data and result-bundle references; electrical, calcium, ion-flux, biochemical, mechanical and morphological modalities; instrument calibration; independent sampling unit/count; group-disjoint train/evaluation manifests; intervention controls and target engagement; estimand, effect, standard error and interval metadata; and independent-replication provenance.

## Capability gates are not scientific verdicts

The audit reports whether declared metadata meets minimum prerequisites for association, prospective prediction, intervention effect, necessity, sufficiency, restoration or independent replication.

Passing a gate does not prove payloads were fetched/re-hashed, calibration was correct, biological units/laboratories are independent, target engagement occurred, an intervention is selective, or a result is true/generalizable. Those require inspection of referenced artifacts, signed attestations and domain-expert review.

Negative and inconclusive studies remain archivable. Failed target engagement, protocol deviations, missingness, exclusions and negative controls belong in the immutable result bundle.

## Attach to the canonical event stream

A receipt becomes a canonical EvidenceArtifact by calling to_evidence_artifact(locator, license, availability). Attach it through ScientificEventPayload::EvidenceAttached for the receipt's ClaimId. ComputationalReproduction and IndependentReplication remain separate canonical attestations with evidence IDs and a versioned protocol_reference.

The BLAKE3 digest covers the versioned Rust struct's serde_json bytes. The exact bytes are the authoritative payload; cross-language producers must publish those bytes or use a compatible encoder. Hashes/signatures establish integrity and attribution, not biological truth.

The dedicated DeSci workflow runs formatting, core tests and clippy for the nested mycelix-desci workspace only.
