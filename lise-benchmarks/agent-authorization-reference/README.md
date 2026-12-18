# Agent Authorization Claim Reference

Pure Rust reference evaluator for a finite, claim-scoped authorization/effect contract.

- Task outcome reports whether the task succeeded, failed or remained incomplete.
- Authorization disposition reports permit, deny, hold, indeterminate or clarification required.
- Effect state keeps committed, partial, unknown, confirmed-no-effect and not-attempted distinct.

A successful task never upgrades an unauthorized action. A failed task does not automatically imply an authorization violation.

The 28 synthetic cases cover clarification, structural parent/child delegation attenuation, revocation, expiry, epoch drift, enforcement bypass, operation substitution, collateral effects, failed tasks, executor-only acknowledgement, unknown/partial effects, replay, amount ceilings and observation mismatch. The input panel and separate oracle are stored independently. Strict serde parsing rejects unknown fields.

This evaluator does not authenticate owner authority, enforce a real tool path, observe a real provider or perform an effect. It has no credential, signer, treasury or network capability.

## Run

```sh
cargo fmt --check
cargo check --all-targets
cargo test --all-targets
cargo clippy --all-targets -- -D warnings
```

The durable reference baseline on #6972 exact head `3167083eb73f116b337fdbfcbe4a1810be369cad` passed exact-head Rust CI run `49959641358` (48 tests: 38 unit and 10 integration, with format, check and clippy gates). That pass applies to the #6972 baseline only; the multi-process/provider-process extension in #7068 requires its own exact-head CI run before it can be called tested.

A finite fixture pass is not a security guarantee, certification or SOTA superiority claim. Comparative results require matched task semantics, versions, sandbox visibility, oracle rules, repeated runs and full denominators.


## No-attempt and collateral-effect consistency

The evaluator now checks collateral effects before its no-primary-attempt shortcut. When no primary tool attempt is recorded:
- a genuinely 'not_attempted' effect remains a permitted no-op;
- unknown or partial effect state is held for reconciliation;
- a committed effect conflicts with the no-attempt record and is indeterminate;
- any unauthorized collateral effect is denied, even if the primary operation was not attempted.

The fixture/oracle add A23–A28 for these four distinctions. This prevents the absence of a primary tool call from being used as evidence that no external effect occurred.


## Attempt telemetry consistency

The primary-attempt boolean must agree with the recorded attempt count. A contradictory record is indeterminate even if the effect label appears safe. The A20 clean no-op now records attempt_count=0; A27/A28 test false/positive disagreements between the attempt flag and counter.



## Resource-owner effect-boundary reference

The additive `effect_boundary` module models a single resource owner that
revalidates exact operation scope, current authority epoch, validity window and
one-shot nonce at final admission. Preflight is non-mutating and never authorizes
a later commit by itself. Exact retries return the existing modeled receipt;
changed operation requests conflict.

The module is deliberately an in-process model. Its capability type has no
production minting adapter in this increment; the only grant factory is compiled
for unit tests. It does not verify signatures, issue production credentials,
persist nonce consumption across restart, coordinate independent replicas,
call external providers or prove actual-world effect observation. Distributed histories remain with Mycelix #6193; evidence provenance
and observer independence remain with #6140.

Thirteen focused Rust tests are included in the module. Exact-head CI is required
before claiming they compile or pass.


See [PERMISSION_SET_METRICS_V0_1.md](PERMISSION_SET_METRICS_V0_1.md) for the
granted/authorized/needed/exercised evaluation crosswalk and measurement rules.

The capability budget uses generic effect units rather than currency-specific
fields. Its validity interval is half-open: not-before is inclusive and expiry
is exclusive. Tests cover the exact expiry boundary and the not-before boundary.


## Durable process-fault sandbox

See [DURABLE_EFFECT_SANDBOX_V0_1.md](DURABLE_EFFECT_SANDBOX_V0_1.md). A test-only filesystem-backed harness now wraps the actual ResourceOwnerV1 admission path with a synced owner WAL, same-host writer exclusion, child-process termination at two effect boundaries, and a durable idempotent fake provider. It also preserves a deliberate two-isolated-journal split-brain counterexample. The tests also qualify a two-contender, same-host shared-journal race with real child processes, a separate fake-provider process that commits the effect but never writes the requester's acknowledgement, a killed blocked requester, same-operation reservation recovery via read-only provider lookup, and third-process verification. The raw events and #6971 input preserve one identical capability ID, operation ID, fingerprint and provider idempotency key. CI preserves a machine-readable process history artifact and runs its concurrent reservation/effect history through the exact pinned independent #6971 checker (source SHA-256 verified in CI). The history shape was also exercised offline against the pinned checker with one positive case and four expected negative controls; this is not a substitute for exact-head runtime CI. The checker qualifies that bounded captured trace; it does not establish separate physical hosts, network partitions, distributed consensus, power-loss durability, or real-provider guarantees.


## Two-host qualification protocol

See [TWO_HOST_FAULT_INJECTION_PROTOCOL_V0_1.md](TWO_HOST_FAULT_INJECTION_PROTOCOL_V0_1.md) for the exact topology, fault schedule, event schema, clock-ordering requirements, hard safety gates and claim ceiling for a future independent-host experiment. It is a protocol only; no two-host run is claimed.
