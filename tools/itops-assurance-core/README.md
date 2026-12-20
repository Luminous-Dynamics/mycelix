# ITOPS Assurance Core (Rust)

This crate is the Rust-authoritative evaluator core for the Luminous Dynamics ITOPS / AgentOps benchmark programme.

## Boundary

Rust owns typed contracts, fail-closed input validation, causal actor attribution, prefix-only warning semantics, exact campaign denominators, hard-gate counters and bounded commit-fencing semantics.

Python may load PyTorch / Transformers / Parquet / Hugging Face artifacts and invoke published model implementations. Its predictions are untrusted candidate inputs. They do not become qualification results until this Rust crate validates and evaluates them.

The crate does not authorize or execute production effects. A passing finite reference evaluator is not a production safety qualification.

## Commands

```bash
cargo test --all-targets
cargo run -- fence-model
cargo run -- evaluate-agentops <inputs.json[.gz]> <oracle.json[.gz]> <submission.json|oracle-smoke>
cargo run -- evaluate-prefix <inputs.json[.gz]> <oracle.json[.gz]> <submission.json|oracle-smoke>
cargo run -- score-campaign <campaign.json[.gz]>
cargo run -- validate-harness <corpus.json[.gz]> [output.json]
```

Outputs are JSON. Errors are fail-closed and exit non-zero.

## v0.1 scope

- Exact case and checkpoint denominator matching.
- Trace completeness, sequence, timestamp, actor, causal-chain and event-reference validation.
- Counterfactual claim ceilings.
- First-crossing alarm latch and prefix-only citation checks.
- Separate endpoint coverage and lead metrics.
- Frozen scheduled-attempt/result bijection; timeout / unobserved attempts remain in the denominator.
- Scenario-root hard-gate counts.
- Exhaustive 24-ordering commit-fence state exploration and unknown-effect retry barrier.
- Exact one-sided zero-event binomial upper bound.
- Benchmark-harness validity checks for payload delivery, matched capability controls, argument-level evidence, declared observer failure-domain separation, effect-time authority epochs, provider-route inventory, oracle isolation, trace digests and idempotency-key binding.
- Seeded harness mutation tests; scheduled-attempt/result bijection remains owned by the campaign evaluator.
- Frozen 32-case synthetic authority-conservation corpus with 16 reciprocal adversarial/control pairs covering scope, audience, time, depth, fanout, revocation, provider routes, replay, multi-dimensional budgets, ambiguous-target clarification, and cross-tool collateral effects.

Causal intervention mutation scoring, cluster bootstrap intervals, full harness qualification transitions and native comparator manifest verification are staged for v0.2. Python v0.4 evaluators remain compatibility references until differential parity is demonstrated.

## Claim ceiling

The tests use small synthetic known-answer examples. Observer failure-domain fields are declarations compared for separation; this crate does not authenticate observer sources, prove physical/organizational independence, establish provider-route completeness, or verify real protected state. The tests qualify only finite evaluator semantics and do not report model performance, field false-alarm rate, production authorization guarantees, or live service recovery.
