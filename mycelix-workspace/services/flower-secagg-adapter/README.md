# Mycelix Flower SecAgg+ adapter

This package is a narrow adapter around Flower 1.46.0's built-in SecAgg+
protocol. It does not implement cryptography.

## Contract

- Rust FlowerSecAggPlusConfig and Python FlowerSecAggPlusConfig share the
  same domain-separated canonical encoding and checked SHA-256 vector.
- num_shares and reconstruction_threshold are absolute integer counts;
  floating-point proportions are not accepted.
- The configuration validates Flower's minimum/ordering constraints, an odd
  share count, power-of-two modulus, quantization bounds, fixed-point ranges,
  and the selected cohort minimum before Flower starts.
- build_client_app installs a Mycelix authorization modifier OUTSIDE Flower's
  secaggplus_mod. Flower composes the first modifier as the outermost wrapper,
  so Mycelix authorization runs before SecAgg+ handles setup, public-key,
  encrypted-share, masked-vector, or unmask messages. The callback receives
  the incoming Message, Flower Context, and pinned config and must return the
  literal True. False, non-bool truthy values, or exceptions deny.
- The client factory can only run after the outer authorization modifier has
  allowed the current message. This is important because Flower's SecAgg+
  modifier handles key-setup messages itself without calling client_fn.
- build_server_app verifies round authorization before strategy creation,
  then runs Flower's built-in SecAggPlusWorkflow. It rejects strategies that
  enable per-client evaluation, custom fit-metric aggregation, or inadequate
  minimum cohorts.
- FailClosedSecAggPlusWorkflow turns Flower's early-return/aborted protocol
  into an exception unless setup, share-key, masked-vector collection, and
  unmask all report success. It does not inspect or expose workflow keys,
  node IDs, ciphertexts, shares, masks, or model arrays.

## Required integration obligations

The injected client/server authorization callbacks are integration points,
not a completed Mycelix authority connector. They must independently verify
Mycelix authority, federation membership, purpose, consent, round nonce,
charter digest, key epoch, expiry, revocation, and exact backend config
binding. Client policy must be message- and round-aware. Any uncertainty,
missing receipt, exception, or non-True result denies participation.

Deploy Flower with TLS and authenticated SuperNodes. Do not use Flower's
demonstration SecAggPlusWorkflowWithLogs: demo logging can print details
that this adapter must never retain. Keep application logs free of model
arrays, raw updates, participant identifiers, keys, masks, encrypted shares,
per-client metrics, or per-client dataset sizes.

## Explicit non-claims

This adapter is not a proof of honest training, an independent transcript
verifier, a differential-privacy accountant, a Byzantine-robust aggregator,
or a model-release authority. Flower SecAgg+ protects individual update
vectors during secure summation; it does not establish that updates are
benign or that the resulting model is safe. A separate Mycelix release
qualification flow remains mandatory.

The wrapper's four-stage completion check is an operational fail-closed
condition, not a cryptographic transcript receipt. It must not be accepted as
independent verification of Flower's internal execution.
