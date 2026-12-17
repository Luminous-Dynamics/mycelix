# Mycelix Knowledge Graph

> Distributed Knowledge Graph with provenance-aware evidence assessment and heuristic confidence ranking

## Overview

The Knowledge hApp implements a **Distributed Knowledge Graph (DKG)** on Holochain, providing verifiable claims with a five-factor heuristic confidence score. The score ranks claims using attestation volume, attester reputation, source-domain heuristics, age and consistency; it is not a calibrated probability or proof of truth.

## The Truth Engine (heuristic ranking, not a truth oracle)

**Epistemic limitation:** attestation signatures establish who signed an endorsement, not whether the endorsed proposition is true. The current weighted score does not consume a source-lineage graph, so repeated reports or correlated attestations can raise the heuristic score without establishing independent corroboration. Source-domain tiers are coarse priors, not source-level peer review or claim verification. The optional Phi multiplier is an assessor/system-state factor and must not be interpreted as empirical evidence for a proposition.

The SDK now exposes an opt-in evidence-independence gate at `mycelix_sdk::dkg::independence`. It verifies origin assertions through an adapter, canonicalizes reposts and aliases, and returns `Sufficient`, `Insufficient` or `Indeterminate` using conservative lower/upper bounds. This gate is **not yet wired automatically into the Knowledge hApp's `get_truth` path**; callers must explicitly invoke it. Until that integration is completed and tested, interpret the existing `get_truth` confidence as a heuristic ranking signal, not verified truth.

Claims are evaluated using 5 weighted factors:

| Factor | Weight | Description |
|--------|--------|-------------|
| Attestation Count | 25% | More attesters = higher confidence (diminishing returns) |
| Reputation Weighting | 30% | High-rep attesters contribute more (reputation squared voting) |
| Source Quality | 20% | Academic > institutional > commercial > social |
| Time Decay | 10% | Older claims decay exponentially (domain-specific) |
| Consistency | 15% | Contradictions reduce confidence |

## Genesis Scoring Illustration

The canonical example demonstrates the effect of one endorsement on the heuristic score. It is not a truth-validation experiment:

- Alice claims: "The sky is blue" (truth)
- Mallory claims: "The sky is green" (lie)
- Bob endorses Alice's claim

Illustrative score: Alice's claim achieves 0.6175 under the existing heuristic (elevated from the 0.5 baseline). This is an arithmetic demonstration only; it does not establish that social consensus defeats misinformation or that the score is calibrated.

## Zome Functions

### Claims
- submit_claim - Create a new claim
- get_claims - Get all claims about a subject
- get_truth - Get confidence-filtered claims (Truth Engine)

### Attestations
- attest_claim - Endorse, challenge, or acknowledge a claim

### Reputation
- get_agent_reputation - Get an agent's reputation score

### Discovery
- list_subjects - List all subjects with claims
- ping - Health check

## License

Apache-2.0
