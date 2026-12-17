# AURELIA integration with canonical Mycelix-DeSci events

## Architectural rule

AURELIA must not introduce a second mutable claim database or a parallel scientific maturity score. It uses the canonical signed scientific-event API and existing event lifecycle. The current authoritative implementation is documented in mycelix-desci/docs/CANONICAL_EVENT_API.md and implemented in mycelix-desci/src/core/src/scientific_events.rs.

## Mapping

| AURELIA concept | Canonical DeSci representation | Notes |
|---|---|---|
| Trial / registry record / protocol / SAP / manuscript / dataset | ResearchObject | Use object types Protocol, Manuscript, Dataset, or Other; preserve external persistent identifiers. |
| Archived public source document | EvidenceArtifact | Store exact bytes in approved content-addressed storage; hash exact bytes; record media type, locator, license, and availability. Do not hash a URL or extracted text and call it a file hash. |
| Atomic reconciliation assertion | AtomicClaim | Statement must be scoped to a source, version, field, population, analysis set, endpoint and timepoint. It is a proposition, not an automatic truth. |
| Human review / semantic adjudication | AttestationKind::Review or Critique | Record reviewer actor and organization in the signed envelope; the attestation references the evidence artifacts. |
| Computational reproduction of a published extraction | AttestationKind::ComputationalReproduction | Use Supports, DoesNotSupport, or Inconclusive; cite the exact protocol and software/version. |
| Independent reproduction or replication | AttestationKind::IndependentReplication | Do not use for ordinary second-person data extraction; reserve for the relevant replication/reproduction definition. |
| Correction of an annotation | AttestationCorrected event | Preserve original history and reason. |
| Withdrawal of a review | AttestationWithdrawn event | Do not delete or rewrite prior event history. |
| Superseded or retracted claim | Existing lifecycle events | Preserve reason and historical provenance. |

## Event sequence (illustrative)

1. Propose a research object for a public trial record or protocol.
2. Attach a content-addressed artifact after verifying exact original bytes and licensing.
3. Propose one or more atomic claims describing extracted assertions, each with explicit scope and source locator.
4. Record an independent review or critique attestation from a qualified actor.
5. Correct or withdraw attestations only by the existing append-only event types.
6. Rebuild projections from signed events; do not treat raw event counts as scientific support.

## Non-goals

- No new ScientificEventPayload variant is required for the first AURELIA tranche.
- No legacy DesciClaim mutation or E0–E4 confidence score is used.
- AURELIA's structural comparator does not autonomously create a Review, ComputationalReproduction, or IndependentReplication attestation. It may produce a draft annotation for human review.
- A valid signature proves who signed bytes and that they have not changed; it does not prove the claim is scientifically true.
- A machine-readable provenance receipt does not replace ethics review, peer review, independent annotation, or clinical/regulatory authorization.

## Security and privacy

Only public or properly licensed source material is included in the public research corpus. Do not place participant-level protected health information or controlled-access data in public fixtures. Where access is restricted, record the restriction and a lawful reference—not a copy of the data. The existing credential registry and role-based authorization govern who can append canonical scientific events.
