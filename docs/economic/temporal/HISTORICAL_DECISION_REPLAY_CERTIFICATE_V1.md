# Historical decision replay certificate V1

Status: protocol design, downstream of the authenticated temporal frontier,
the endpoint projection mapper, and the future causal correction resolver.

## Purpose

The object to reproduce is a historical decision, not just a current query.
The certificate freezes what a particular verifier knew, the policy epoch it
applied, the valid-time instant it queried, and the exact evidence roots from
which the result was derived.

```
Decision = Evaluate(
  Verifier,
  PolicyEpoch,
  CausalFrontier,
  QueryScope,
  ValidTime,
  EvidenceRoots,
  EvaluatorProfile
)
```

A later replay must not replace the historical frontier, policy epoch,
evaluator profile, owner inventory, or source roots with current values.

## Canonical envelope

The proposed V1 certificate is a bounded binary encoding with eight-byte
magic `MYCIDRC1`, domain-separated SHA-256 digest
`MYCELIX-HISTORICAL-DECISION-CERTIFICATE-V1\0`, and exact length-prefixed
UTF-8 strings. Canonical byte identity is required; semantically equivalent
JSON or reordered arrays do not share a certificate digest.

The certificate binds:

- verifier identity and immutable policy-epoch reference;
- verifier-relative causal frontier digest;
- query namespace, subject and claim;
- exact valid-time instant (i64 seconds + u32 nanoseconds);
- temporal-frontier forest root and mapping-audit digest;
- exact sorted owner set, owner-history references, owner sequence cuts,
  log tree sizes, declared gap ranges, log roots, interval-index roots and
  projection-audit digests;
- query-proof digest and canonical ordered result assertion references;
- deterministic evaluator profile digest;
- evaluator input digest and canonical decision-result bytes;
- explicit evidence disposition and certificate version.

The evidence bundle itself is carried separately or content-addressed by a
bundle digest. Reproduction requires the exact bytes referenced by that digest.

## Evidence-state algebra

The certificate must not compress uncertainty to a Boolean:

- `ReproducibleForDeclaredFrontier`
- `ReproducibleWithDeclaredGaps`
- `IndeterminateIncompleteInventory`
- `IndeterminateUnresolvedCorrection`
- `FrontierTrustNotEstablished`
- `PolicyProfileUnavailable`
- `EvidenceRootMismatch`
- `EvaluatorProfileMismatch`
- `DecisionResultMismatch`

A successful result means the historical computation is reproducible for the
declared, authenticated evidence boundary. It does not prove the sources were
truthful, complete beyond declared cuts/gaps, or legally authoritative.

## Replay protocol

1. Resolve the exact verifier identity and immutable policy-epoch profile.
2. Authenticate the checkpoint/frontier with a separately qualified trust layer.
3. Reconstruct the exact sorted owner inventory and each owner log root/cut/gaps.
4. Replay every canonical receipt and V1/V2 endpoint projection.
5. Resolve corrections only under the frontier-relative DAG protocol.
6. Recompute the temporal interval roots and frontier forest root.
7. Verify the point-query proof at the exact valid-time instant.
8. Load the exact evaluator profile by its content digest.
9. Recompute the evaluator input and deterministic result bytes.
10. Compare every digest, status and output with the certificate.
11. Emit a structured discrepancy report on any mismatch; never normalize,
    repair, or silently reinterpret historical bytes.

## Determinism and evaluator boundary

The evaluator profile must specify deterministic arithmetic, ordering,
rounding, missing-value semantics, policy version, and resource bounds.
Nondeterministic network calls, local wall-clock reads, unordered map
iteration, and ambient policy lookups are forbidden during replay.

A production evaluator should be content-addressed (for example, an approved
WASM or reproducible native build) and independently hash-verified before
execution. This document does not embed an evaluator runtime or authorize it.

## Benchmark and assurance targets

- 100% canonical encode/decode byte round-trip.
- 100% independent Go/Rust certificate digest parity.
- 100% exact replay equality for frozen historical decision fixtures.
- Zero false `Reproducible`, zero silent policy/evaluator substitution, zero
  result mismatch accepted as success.
- Test at 1k / 10k / 100k / 1m leaves; 1 / 10 / 100 / 1k owners; zero,
  sparse, clustered and broad query selectivity; explicit gaps and concurrent
  corrections.
- Report p50/p95/p99, certificate bytes, proof bytes, allocations, peak RSS,
  root reconstruction time, correction resolution time, evaluator time, and
  end-to-end replay time.
- Proposed initial objective: 100k owner leaves <=250 ms and <=128 MiB
  allocated on a pinned reference runner. This is a target, not a measured or
  guaranteed result.

## Nonclaims and safety boundary

No payment, policy mutation, legal truth, source truth, or external-effect
authority follows from a reproducible certificate. Signature/key lifecycle,
witness/gossip, identity, policy authorization, and execution authorization
must be separately authenticated and checked.

Related: #6783, #7109, #7110, PRs #7105, #7107, #7108.
