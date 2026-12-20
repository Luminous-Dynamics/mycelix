# Causal validity-endpoint supersession profile V2

Status: protocol design. V1 endpoint mapping remains strict Conflict-on-duplicates.
This document does not authorize a migration or change to historical V1 receipts.

## Design goal

A correction is not "the newest timestamp" or "the last owner sequence".
It is a new assertion that explicitly supersedes one or more prior assertions
and whose receipt proves causal knowledge of each superseded assertion.

The correction relation is a directed acyclic graph (DAG), evaluated against
an exact verifier-relative causal frontier. It is not a total order.

## Payload profile

V2 uses a new magic and is not byte-compatible with V1. The canonical payload
retains V1 fields:

- assertion ID;
- subject reference;
- claim ID;
- exact validity interval reference;
- endpoint role (VALID_FROM, VALID_TO, OPEN_END);
- exact i64 seconds + u32 nanoseconds, except OPEN_END.

It additionally carries a sorted, duplicate-free list of
`supersedes_assertion_id` values. A root endpoint has an empty list. A
correction must name at least one prior endpoint assertion. The maximum
predecessor count is bounded, and every predecessor reference must be
non-empty, canonical, and unique. No wall-clock or sequence fallback exists.

The canonical receipt's dependency list must contain a matching dependency
for every predecessor: both the predecessor assertion/receipt identity and
its exact receipt digest must be covered. A free-form supersedes string
without the corresponding authenticated dependency is not a correction proof.

## Causal and identity invariants

For every edge `new -> superseded`:

1. Both endpoints use the same `validity_interval_ref`.
2. Both have the same endpoint role; VALID_TO cannot supersede VALID_FROM.
3. The predecessor exists in the complete canonical accepted owner inventory.
4. The predecessor is within the verifier-accepted causal frontier.
5. The correction receipt depends on the exact predecessor receipt digest.
6. The edge is included in the correction-graph digest.
7. The resulting graph is acyclic.

A correction may merge two branches only if it explicitly supersedes both
heads and its receipt dependencies establish knowledge of both. If two
maximal heads are incomparable, they remain a conflict even when one has a
later timestamp or a larger local owner sequence.

## Resolution algorithm

For each `validity_interval_ref` and endpoint role:

1. Validate and authenticate the complete receipt and payload inventory.
2. Build the directed supersession graph, checking every edge above.
3. Detect cycles using a bounded DFS / topological pass.
4. Determine the accepted nodes that are covered by the exact verifier frontier.
5. Remove nodes superseded by another accepted node.
6. Compute the maximal antichain.
7. Emit one endpoint only when there is exactly one maximal node.
8. Return Conflict when two or more incomparable maximal nodes remain.
9. Return Indeterminate when the accepted frontier does not cover a required
   correction or predecessor.
10. Commit every graph node, edge, dependency, inclusion decision, and maximal
    head into the mapping audit digest.

Do not discard old assertions from the evidence graph. A corrected interval
must still be replayable at earlier frontiers.

## Required dispositions

- `UniqueCausalMaximum`
- `NoAcceptedEndpoint`
- `MissingSupersededAssertion`
- `SupersessionNotCausallyProven`
- `CrossIntervalSupersession`
- `EndpointRoleMismatch`
- `CyclicSupersession`
- `ConcurrentMaximalHeadsConflict`
- `FrontierDoesNotCoverCorrection`
- `InventoryIncomplete`

No unknown state may be coerced to a unique endpoint. The V1 mapper's existing
`Conflict` and `Incomplete` behaviors remain unchanged.

## Adversarial benchmark matrix

Run at 1 / 2 / 10 / 100 / 1k competing corrections per interval and
1k / 10k / 100k / 1m endpoint assertions.

Fixtures:

- linear correction chains;
- two-branch forks;
- three-way concurrent maxima;
- explicit merge corrections;
- missing predecessor and wrong receipt digest;
- cross-interval and cross-role supersession;
- cycle and self-edge attempts;
- causal dependency omitted or forged;
- correction outside the verifier frontier;
- correction accepted only by one of two verifiers;
- gap ranges that conceal a predecessor;
- correction timestamp earlier/later than predecessor (neither is authoritative).

Required assurance:
- 100% parity with an independent DAG/maximal-antichain oracle;
- zero false unique maxima;
- zero acceptance of missing, cross-interval, cross-role, cyclic or
  causally-unproven predecessors;
- zero correction visibility outside the accepted frontier;
- deterministic canonical audit digest across Go/Rust implementations.

Measure p50/p95/p99 for graph validation and resolution separately, proof bytes,
allocations, peak RSS, max indegree/outdegree, and frontier filtering cost.

## Trust boundaries

A verified supersession graph is a statement about accepted evidence ordering,
not proof that the corrected real-world fact is true. Root trust, signer
identity, key rotation/revocation, witness/gossip, policy authorization and
external-effect permissions remain separate layers.

Related issues: #6783, #6786, #6787, #7109. The initial endpoint mapper is PR
#7108 and remains V1 until this profile is implemented and qualified.
