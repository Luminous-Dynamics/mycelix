# AURELIA — Trial Evidence Integrity Research

**Status:** research reference implementation; not a clinical decision system, registry replacement, or production-qualified component.

AURELIA studies the integrity and interpretability of psychedelic and consciousness research. Its immediate technical contribution is scope-aware, time-aware reconciliation of public trial assertions across registry snapshots and research documents.

## Principles

- Compare values only when trial identity, domain, role, population, analysis set, endpoint identity, timepoint, and hierarchy are compatible.
- Distinguish registered/planned/observed/reported roles.
- Treat absent, withheld, unavailable, and not-reported values as distinct states; never coerce them to zero.
- Preserve public-availability time separately from retrieval time.
- Fail closed on post-cutoff evidence and abstain when availability time is unknown.
- A machine-detected difference is not a finding of scientific materiality, intent, misconduct, or causality.
- Require human annotation and adjudication for semantic and consequential classifications.

## Run the reference tests

From this directory:

    python3 -m unittest discover -s tests -v

Run the synthetic example:

    python3 tools/compare_snapshots.py fixtures/before.synthetic.json fixtures/after.synthetic.json --as-of 2026-03-01T00:00:00Z

Only Python's standard library is required for local use. The dedicated GitHub Actions workflow additionally validates the JSON Schema using a pinned jsonschema release. Fixtures are synthetic and must never be presented as clinical observations.

## Mycelix-DeSci integration

AURELIA does not introduce a parallel claim store. See docs/CANONICAL_EVENT_INTEGRATION.md for how public protocol, SAP, registry, publication, and dataset artifacts map to the existing signed scientific-event model.

## Psychedelic domain profile

See docs/PSYCHEDELIC_TRIAL_DOMAIN_PROFILE.md for mechanism-aware intervention identity, subjective-state measurement boundaries, setting/context, masking, estimands, safety, function, transportability, and domain-specific benchmark dimensions. This is a proposed annotation profile, not a validated clinical instrument or regulatory checklist.

## Safety and scope

This programme is focused on evidence integrity, measurement science, causal interpretation, safety reporting, and implementation research. It does not provide instructions for synthesis, extraction, cultivation for psychoactive potency, dosing, or unsupervised administration of controlled substances. Any human or controlled-material research requires qualified partners and applicable approvals.

## Status boundary

Passing unit tests establishes only the behavior of this reference implementation against its fixtures. It does not establish external accuracy, clinical validity, or superiority over published screening systems.
