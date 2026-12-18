# ORSE-18: Typed Evidence Dependency Graph v0.1

This is a stacked implementation for Mycelix issue [#6917](https://github.com/Luminous-Dynamics/mycelix/issues/6917), based on the OIRB v0.5 branch in PR [#7000](https://github.com/Luminous-Dynamics/mycelix/pull/7000).

## Boundary

- OIRB remains the canonical claim-bound origin and polarity assessment.
- ORSE-18 adds typed dependencies and claim-specific failure-mode qualification.
- Statistical correlation remains a separate evidence dimension.
- The SDK module does not verify cryptographic signatures, establish empirical truth, or grant authority.
- A caller must authenticate the OIRB profile, claim-policy attestation, graph manifest, edge attestations, coverage attestations, referenced bytes, issuers, validity, and revocation state before relying on the result.

## Key semantics

The claim profile selects which failure modes matter. A shared gateway can reduce independence for an availability/resilience claim without automatically merging otherwise separate measurement-value sources. Shared calibration merges sources when the claim requires calibration independence.

The relationship itself has a minimum failure-mode implication enforced by both the Rust evaluator and JSON Schema: measured_by cannot omit measurement_value; calibrated_with cannot omit calibration; transformed_by cannot omit transformation; and analogous rules apply to collection, derivation, copying, training, common power, timebase, transport, custody, integrity and operating context. A policy may require additional dimensions but cannot omit a relationship's minimum implication.

independently_replicated_under is a recorded replication-context relation, not itself a shared failure dependency. It is permitted with an empty failure-mode set and does not create a conflict edge. It also does not independently prove that two origins are independent.

Unknown or incomplete coverage never counts as independence. Coverage-completeness assertions and the claim-specific policy both require verified, time-valid attestations. Invalid attestations reject; unverified, expired or incomplete attestations defer. The policy attestation must bind the exact claim class, required dimensions, threshold and evaluation instant. The typed threshold cannot be weaker than the upstream OIRB minimum, and the graph's verifier-profile identifier must match the OIRB profile.

Pairwise dependency conflicts are represented as a conflict graph, not collapsed into connected components. This matters for non-transitive conflicts: A-B can share one dependency and B-C another while A and C remain independently countable. The implementation computes a bounded exact maximum independent set for small graphs (up to 24 origins and 500,000 search nodes) and a deterministic greedy independent set for larger graphs. The selected set is always a valid lower bound; the greedy result is never represented as a maximum.

A finite upper bound is emitted only from an authenticated OIRB upper bound, or from an exact graph search when the authenticated OIRB cap equals the fully enumerated supporting-origin set. An exact maximum over the visible graph must not shrink a wider authenticated upper bound that permits unseen origins.

## Conformance and local oracle

Run from the Mycelix repository root after installing the validation dependency:

    python3 -m pip install jsonschema
    python3 research/orse18/tools/validate_orse18_contract.py

The Python script is an independent small-graph fixture oracle and JSON Schema mutation check. It is not the production verifier and does not authenticate signatures or real-world source lineage.

## Tests included in the Rust module

- Shared availability gateway: not merged for measurement-only claims; merged when availability is required.
- Shared calibration: merged for calibration claims.
- Shared independently_replicated_under context does not become a dependency.
- Non-transitive conflict chain: A-B share one source, B-C share another; A and C remain countable together.
- Missing origin, unverified policy/coverage, expired edges, invalid attestations, duplicate coverage, duplicate evidence roots, missing verified receipt references, relation/failure-mode mismatches, claim/time mismatch, cycles, input-order invariance and upper-bound preservation.
- Exact search on small graphs and explicit non-exact lower-bound reporting on larger graphs.

## Qualification still required

- Rust compilation, rustfmt, clippy and SDK test execution in the pinned Nix toolchain.
- Independent review of graph and policy canonicalization / signature-binding rules.
- A production adapter implementing exact authenticated verification of OIRB origin receipts and typed graph/policy/coverage attestations.
- Multi-agent / replay / revocation / privacy-projection tests.
- Symthaea wire-contract integration and Symtropy E01/E03 cross-system fixtures.

This branch is research implementation only. It does not claim a production OriginVerifier, industrial qualification, physical safety, or action authorization.


## Knowledge frontend workbench

The Knowledge Leptos app exposes `/dependencies`, a claim-profile switch over the shared-availability-gateway v0.1 fixture. It invokes `mycelix-orse18-core::assess_typed_dependencies`, the same host-independent evaluator re-exported by the SDK.

The browser bundle consumes a small portable Rust crate at `mycelix-workspace/sdk/crates/orse18-dependency-core`; the SDK preserves its existing `mycelix_sdk::dkg` import paths through re-exports. This avoids pulling the full Holochain-specific SDK/runtime dependency tree into the Knowledge WASM bundle.

The workbench demonstrates:
- Static measurement: the shared gateway is outside the selected `measurement_value` failure profile; both evidence origins remain independent.
- Availability resilience: the same gateway is in-scope for `availability`; the two origins form a conflict pair and the independent-origin lower bound falls to one.
- `independently_replicated_under` is retained as contextual provenance and does not create a dependency when it has no failure mode.
- OIRB base profile, graph and claim policy are separate typed inputs. The page displays exactness/lower-bound status and does not infer claim truth.

All workbench data is synthetic. The browser consumes fixture verifier-status observations and does not verify signatures, resolve issuers or fetch source evidence. See [KNOWLEDGE-WORKBENCH.md](KNOWLEDGE-WORKBENCH.md) for the architecture, comparators and benchmark programme.
