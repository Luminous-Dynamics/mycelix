# Q-MAGE Materials Evidence Profile v0.1

**Status:** experimental evidence contract and reference validator; not a materials calculation engine.  
**Scope:** provenance and qualification records for crystal structures, symmetry, q-star analysis, phonons, energy surfaces, finite-temperature calculations, machine-learned interatomic potentials, and experimental comparisons.

## Purpose

Q-MAGE should not replace mature specialist codes. It should make their outputs composable, independently checkable, and explicit about what has and has not been established.

The profile distinguishes five layers:

1. **Input identity:** exact structure, composition, sample, dataset snapshot, model, and inputs.
2. **Execution:** software, version, source commit, parameters, convergence, output artifacts, and environment.
3. **Independent evaluation:** comparisons against separately implemented tools and frozen reference data.
4. **Uncertainty:** numerical/convergence, model-form, data, and experimental contributions, reported separately.
5. **Scientific interpretation:** a narrowly scoped proposition, domain of applicability, known limitations, and evidence class.

A valid manifest may be `incomplete`. Completeness means only that every required evaluation recorded in its frozen policy passed. It does not mean a material was synthesized or that a scientific proposition is true.

## Status semantics

| Status | Meaning | Can satisfy a required gate? |
|---|---|---|
| `pass` | Executed, passed, and linked to a hashed output artifact | Yes |
| `fail` | Executed and failed; failure evidence must be preserved | No |
| `not_run` | No execution evidence exists | No |
| `unavailable` | Required data, dependency, runner, or external reference was unavailable | No |
| `inapplicable` | Outside declared scope, with a reason | No, unless a separately governed scope policy excludes it |

The validator derives `complete`, `incomplete`, or `failed` from required evaluations. It does not trust a user-supplied disposition. A failed comparison is not silently dropped.

## Coordinate conventions

The profile uses row coordinates:

- Direct-space operation: `x' = x W + t (mod Z^3)`.
- Reciprocal-space transformation: `q' = q W^{-T}`.
- q coordinates are fractional reciprocal coordinates in the declared reciprocal basis.

Rational q coordinates must come from exact input strings or exact transformations. A floating-point coordinate alone does not establish rationality, a denominator, or an Umklapp selection rule.

## Uncertainty and applicability

Do not collapse the following into a single confidence number:

- numerical and convergence uncertainty (supercell, cutoff, k/q mesh, force convergence, finite-size and integration error);
- model-form uncertainty (functional, pseudopotential, MLIP family, truncation, harmonic or anharmonic assumptions);
- data uncertainty (coverage, labels, composition, defects, provenance, split leakage);
- experimental uncertainty (calibration, heterogeneity, refinement/model ambiguity, detection limits).

Calibration claims require a frozen protocol, held-out data, proper scoring rules, coverage intervals, risk-coverage analysis, and out-of-domain strata. An out-of-domain model should abstain or request a higher-fidelity calculation instead of returning an unqualified answer.

## Mycelix-DeSci integration

Do not introduce a second event log, trust score, or truth tier. Map the campaign to the existing `ResearchObject`, scoped propositions to `AtomicClaim`, and manifests/outputs to content-addressed `EvidenceArtifact` records. Use existing attestation types for computational reproduction, independent replication, review, critique, correction, and withdrawal.

The Q-MAGE profile uses SHA-256 for profile-local artifacts. The enclosing Mycelix `EvidenceArtifact.content_hash` remains the BLAKE3 digest required by the existing core protocol. These are separate integrity layers.

A signature, hash, authority receipt, review, or governance decision proves attribution, integrity, authorization, or recorded procedure. It does not prove a physical claim. A DFT result is a calculation under declared approximations; an MLIP output is a model prediction; computational reproduction is not independent laboratory replication.

## Run the reference validator

Requires Python 3.10+ and `jsonschema>=4.20,<5`.

```bash
python -m pip install -r requirements-dev.txt
python tools/validate_manifest.py fixtures/schema-only-incomplete.json
python -m unittest discover -s tests -v
```

Optional local artifact hashing:

```bash
python tools/validate_manifest.py path/to/manifest.json --artifact-root path/to/artifacts
```

Local path checks enforce root confinement and SHA-256. Remote locators are never fetched by the validator.

## Explicit non-claims in v0.1

This profile does not execute DFT, MLIP, Phonopy, SSCHA, TDEP, or experiments. It does not yet implement full star-induced phonon representation transport, nonsymmorphic factor systems, or an invariant-polynomial generator. No live Spglib, Phonopy, ISODISTORT, or Bilbao comparison is claimed by the schema-only fixture. No independent replication or experimental confirmation is claimed.

These are deliberate boundaries. The profile establishes the evidence contract needed before those executors can report qualified results.

See the [integration contract](../../../docs/architecture/QMAGE_MATERIALS_EVIDENCE_INTEGRATION.md), [benchmark protocol](BENCHMARK_PROTOCOL.md), and the [star-induced mode representation research specification](STAR_INDUCED_MODE_REPRESENTATIONS_RESEARCH.md).
