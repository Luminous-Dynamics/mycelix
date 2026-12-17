# Mycelix A2A Candidate-Evidence Projection TCK v0.1

**Parent:** Mycelix issue [#889 — MYC-COM-001A](https://github.com/Luminous-Dynamics/mycelix/issues/889)

**Status:** research / non-authoritative / effects-disabled.

This package tests one narrow boundary: how selected A2A 1.0.1 protocol artifacts may be projected into *candidate evidence* for later Mycelix verification. It is not an A2A implementation, transport test, identity provider, authorization engine, credential verifier, or effect adapter.

## Non-negotiable invariants

```text
A2A AgentCard != authenticated Mycelix PrincipalId
A2A signature present != signature verified under a Mycelix trust root
A2A security scheme declaration != credential presentation or authorization
A2A Message / Task metadata != Mycelix authority
A2A AUTH_REQUIRED != authorization grant
A2A Task COMPLETED != external effect committed
A2A Artifact != independently verified outcome
TCK PASS != production authority
```

The evaluator has hard-coded `AUTHORITY_CREATED = False` and `EFFECTS_ENABLED = False`. The frozen corpus contains 15 cases and the unit suite contains 21 tests. Known credential-bearing property names are rejected after snake/kebab/camel-case normalization. Fixture intake is bounded to 4 MiB per file, 256 KiB per case line, 1,000 cases and 128-character case IDs. There is no network client, credential input, private-key input, action dispatch, or production effect path.

## Why this does not replace the official A2A TCK

The official [A2A Technology Compatibility Kit](https://github.com/a2aproject/a2a-tck) tests protocol implementations and transport bindings. This package does not duplicate it. The official TCK remains a separate future gate for any real client/server implementation.

This TCK is only a Mycelix adapter-projection check under #889. It checks that A2A artifacts remain candidate evidence and cannot self-promote into Mycelix identity, authority, or effect claims.

## Pinned protocol surface

- A2A release baseline: `v1.0.1`; interface `protocolVersion` pin: `1.0`.
- Canonical 1.0 data-model/spec reference: <https://a2a-protocol.org/v1.0.0/specification/>.
- Upstream release: <https://github.com/a2aproject/A2A/releases/tag/v1.0.1>.
- A2A TCK: <https://github.com/a2aproject/a2a-tck>.

The patch release pin and the published specification URL are recorded separately; this package does not claim that the 1.0.0 rendered spec URL is a separate 1.0.1 specification document.

## Run locally

Requires Python 3.11+ and the standard library only.

```bash
python3 -m unittest -v
python3 run_tck.py
```

Optional deterministic report:

```bash
python3 run_tck.py --output report.json
```

The report includes the SHA-256 of the exact fixture file bytes, the profile identifier, per-case results and explicit non-claims. Its report schema mechanically fixes `identity_established`, `authentication_verified`, `authority_created`, and `effects_enabled` to `false`.

## Covered A2A surfaces

- `AgentCard`: advertised interfaces, security-scheme declarations, extension declarations, optional JWS signature presence.
- `Message`: creator-generated `messageId`, requested extensions and new-task versus existing-task binding.
- `Task`: task-object identifier declaration, protocol lifecycle state and metadata; server origin is not independently established by this TCK.
- `Artifact`: task output references and metadata.

A2A task IDs are server-generated for new tasks. A client-supplied `taskId` in a new-task message is rejected by the reference evaluator; a `taskId` in a follow-up message denotes an existing task. See the pinned A2A specification's task identifier semantics.

## Interpretation

A `PASS` means the fixture was projected according to this package's narrow rules. Task objects are treated as declarations, not proof of server origin; message IDs and task references are also only protocol-level candidate evidence. It does not establish that the upstream A2A message was authentic, that an external signature or credential was cryptographically verified, that Mycelix authority exists, or that an effect occurred.
