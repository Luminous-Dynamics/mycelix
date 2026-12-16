# LISE Effect Consistency Reference v0.1

This directory contains an independent, dependency-free Python history checker and a frozen corpus of 48 synthetic traces for the Luminous Interposition and Safety Envelope (LISE) effect-owner work.

## What is checked

The reference contract separates authority admission and one-shot durable reservation; leader term and fencing epoch; effect dispatch and provider delivery; provider outcome (applied, not applied, or unknown); and independent reconciliation after an ambiguous outcome.

The checker also searches for a legal sequentialization of concurrent reservation calls. It respects real-time precedence: if one call completes before another is invoked, the checker may not reorder them to manufacture a valid history. Exact retries may resolve to an existing reservation; changed operation identity or fingerprint must conflict.

The 48 traces include clean controls and adversarial cases for duplicate grants, crash boundaries, lost acknowledgements, provider uncertainty, retry/reconciliation, operation substitution, revocation, epoch drift, expiry, partitions, failover, stale leaders, snapshot rollback, outbox replay, provider deduplication, and approved parallel-work loss.

## Run

```sh
gzip -dc checker.py.gz > checker.py
python3 checker.py
python3 -m unittest discover -s tests -v
```

The frozen corpus is stored at `fixtures/histories.v1.json.gz`. Expected violation sets are authored in the fixture separately from checker output. Tests include metamorphic negative controls that mutate safe traces into unsafe traces. CI verifies the fixture SHA-256 before running the checker.

## Claim ceiling

This is a reference model and conformance corpus, not a production distributed implementation. It does not implement consensus, a replicated durable store, real crash recovery, provider-side idempotency, or external effects. It cannot establish exactly-once effects in the general case. Its concurrency checker validates the abstract reservation histories in the bounded corpus; it does not prove an implementation linearizable.

Next required evidence belongs in the real owner adapter and fault-injected integration harness: durable fencing under partition/failover, backup/restore safety, provider idempotency semantics, and independent post-effect reconciliation. TLC/Apalache results are not claimed by this increment.
