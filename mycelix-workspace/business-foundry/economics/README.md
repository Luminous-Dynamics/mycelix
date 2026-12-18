# Business Foundry Economics (Rust) v0.1

A zero-dependency Rust port of the single-offer unit-economics portion of the older Business Launchpad calculator.

## Scope

Implements exact integer minor-unit calculations for:
- contribution per unit;
- planned monthly revenue and variable costs;
- monthly contribution and operating result before excluded items;
- upward-rounded break-even units, or an explicit unreachable result;
- startup cash requirement and funding gap;
- explicit complete/partial cost-coverage declarations with named omissions.

## Run

From this directory:

```bash
cargo test --locked
```

This crate is an independent workspace so it does not force resolution of the larger Holochain workspace while this pure kernel is being qualified.

## Compatibility and boundaries

The first golden vectors are taken from the existing Business Launchpad synthetic service, food and retail scenarios. The calculation intentionally preserves the reference calculator's JavaScript safe-integer boundary (`2^53 - 1`) so exact differential comparisons are possible.

Currency metadata only checks a three-letter uppercase code and a minor-unit exponent from 0 to 6. It does not verify currency validity, establish an ISO 4217 source snapshot, or create a Mycelix Finance currency profile. In particular, using `ZAR` in a scenario does not imply that the Finance ZAR MoneyAmount profile in issue #5808 is qualified.

This is not an accounting ledger, cash-flow forecast, receivables/payables ledger, tax engine, legal-compliance determination, lending decision, or guarantee of viability. The 12-month cash model, stress scenarios, timing distributions, actuals-versus-plan import, and evidence-bundle verifier from the older Launchpad branch are intentionally not claimed as ported here.

## Independent reference oracle

The language-neutral vectors are frozen in `fixtures/unit-economics-golden-v1.json`. A separate, dependency-free Python oracle evaluates those vectors and checks bounded arithmetic properties:

```bash
python3 tools/reference_oracle.py --exhaustive
```

It reports the fixture SHA-256, golden-vector count, negative-control count and exhaustive property-case count. This is an independent reference check; it does not compile or execute the Rust crate. Later Rust/WASM/TypeScript adapters should compare serialized outputs against these same vectors.

## Compatibility reference

Source implementation: `rfc/business-launchpad-architecture` branch, `mycelix-workspace/business-launchpad/core/src/index.js`, blob `07b7e8704002656a4ffc2aea6bdd31f578570afa`.

Fixture source: `mycelix-workspace/business-launchpad/core/test/fixtures/business-scenarios.v1.json`, blob `8f4500538b454aab7aafb42232b09b2e3e85ecff`.

The Rust tests freeze the service, food and retail expected values from those fixtures. These are deterministic arithmetic examples, not local market-price research or viability evidence.
