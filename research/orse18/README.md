# ORSE-18: Typed Evidence Dependency Graph v0.1

This branch stacks on Mycelix OIRB PR #7000 and addresses issue #6917.

## Boundary

- OIRB remains the canonical claim-bound origin and polarity assessment.
- ORSE-18 adds typed dependencies and claim-specific failure-mode qualification.
- Statistical correlation remains a separate evidence dimension.
- This SDK module does not verify cryptographic signatures, establish empirical truth, or grant authority.

## Key semantics

The claim profile selects which failure modes matter. A shared gateway can reduce independence for an availability claim without automatically merging otherwise separate measurement-value sources. Shared calibration can merge sources for a claim that requires calibration independence.

Unknown or incomplete coverage never counts as independence. Coverage assertions require their own verified, time-valid attestations. Invalid attestations reject; unverified, expired or incomplete attestations defer.

Pairwise dependency conflicts are represented as a conflict graph. The implementation computes a bounded exact maximum independent set for small graphs and a deterministic greedy independent set for larger graphs. The selected set is always a valid lower bound; a greedy set is never presented as a maximum. A finite upper bound is emitted only from an authenticated OIRB upper bound or a completed exact search over a fully resolved origin set.

## Tests included

- Shared availability gateway: not merged for measurement-only claims; merged when availability is required.
- Shared calibration: merged for calibration claims.
- Non-transitive conflict chain: A-B share one source, B-C share another; A and C remain countable together.
- Missing origin, unverified coverage, expired edges, invalid attestations, duplicate coverage, missing verified receipt references, claim/time mismatch, cycles and absent upper bounds.

## Qualification

Rust compilation, rustfmt, clippy and Holochain multi-agent tests remain required in the pinned Nix toolchain. This branch adds source and fixtures only; it does not claim a production OriginVerifier or authenticated graph adapter.
