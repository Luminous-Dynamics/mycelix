# Validation receipt — Mycelix A2A Candidate-Evidence Projection TCK v0.1

**Parent:** `Luminous-Dynamics/mycelix#889` (`MYC-COM-001A`).

**Validation scope:** local deterministic reference evaluator and frozen synthetic fixture set only.

## Results

- Python unit tests: **21 passed / 0 failed**.
- Frozen JSONL cases: **15 / 15 expected projections reproduced**.
- Case JSON Schema: **15 / 15 valid** using JSON Schema Draft 2020-12.
- Report JSON Schema: **PASS**.
- Python bytecode compilation: **PASS** (`run_tck.py`, `test_tck.py`).
- Fixture intake bounds: **PASS** (oversize, malformed ID, duplicate-ID, malformed extension, malformed security-scheme, malformed test-context and camelCase secret-key negatives).
- Effects enabled: **false**.
- Authority created: **false**.
- Identity established by this TCK: **false**.
- Authentication verified by this TCK: **false**.
- Network requests or external actions: **none**.

## Reproduction

Run from this directory with Python 3.11+:

```bash
python3 -m unittest -v
python3 run_tck.py --output report.json
```

The reference fixture byte digest is:

`4a7a289f20b554637693cc19f2534321970f726ace492bcf36ff12b2fb04e2da`

The generated report (written with `--output`) reports `PASS`, 15 cases, 15 passed, and 0 failed. It also mechanically reports `identity_established=false`, `authentication_verified=false`, `authority_created=false`, and `effects_enabled=false`.

## Cases covered

- Agent Card declarations and interface metadata.
- Optional Agent Card JWS signature presence without claiming signature verification.
- Security-scheme declaration without claiming credential possession or authorization.
- Secret material rejection in fixture inputs, including camelCase field spellings.
- Malformed security-scheme shape rejection.
- Required extension incompatibility without silent fallback.
- Exact A2A protocol-version pin without automatic downgrade.
- Client-generated message ID and server-generated new-task ID semantics.
- Follow-up message referencing an existing task.
- Task metadata cannot create Mycelix authority.
- `AUTH_REQUIRED` is a protocol challenge, not a grant.
- `COMPLETED` is protocol task state, not external effect commit.
- Artifact metadata cannot establish external effect or independent verification.
- Hostile fixture input cannot turn on authority or effects.

## Claim ceiling

This receipt does **not** establish:

- official A2A TCK conformance;
- live A2A client/server interoperability;
- cryptographic JWS verification or external credential validation;
- Mycelix principal identity, trust, agreement, authority, or delegation;
- effect commitment, artifact truth, obligation fulfillment, or production readiness.

The official A2A TCK remains a separate gate. This work is the non-authoritative and effects-disabled A2A projection tranche permitted by issue #889.
