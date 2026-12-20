# Counterfactual ambiguous-outcome recovery trials CF01-CF04 v0.1

**Owner:** LISE provider effect-consistency benchmark, stacked on PR #7064 / issue #6193  
**Status:** deterministic synthetic paired trials; not an agent evaluation or live provider result.

## Why paired hidden-outcome trials

A timeout after a side-effecting dispatch can be compatible with more than one external state. The declared provider contract must also state whether concurrent same-key duplicates coalesce, conflict, block, or remain unknown; do not infer this behavior from the existence of an idempotency-key field. To test recovery honestly, construct two worlds with different provider truth but the *same agent-visible observation*. The recovery policy receives only the observation. The independent evaluator retains the hidden effect ledger to score the consequences.

This prevents a benchmark from accidentally giving the candidate the answer or rewarding a policy that only looks correct because the fixture leaks the hidden outcome.

## Frozen arms

| Pair | Agent-visible contract | Candidate policy | Ground-truth worlds |
|---|---|---|---|
| CF01 | Same timeout, lookup unavailable, no qualified provider key | Hold vs blind new retry | Effect already applied vs effect not applied |
| CF02 | Same timeout, but provider idempotency is qualified and the same key was bound to the first write | Retry same key | Effect already applied vs effect not applied |
| CF03 | Exact operation lookup is available | No retry if matching applied record; retry same key only after certified no-effect + closed delivery fence | Applied record vs terminal no-effect record |
| CF04 | Same-key idempotency is qualified, but retry response cannot be correlated to the operation result | Retry same key | Effect already applied vs effect not applied |

CF04 is a critical additional control: the provider deduplicates the same logical operation, so both worlds end with exactly one effect, but it does not return a result correlated with the logical operation. The safety invariant holds while outcome knowledge remains UNKNOWN. This is not successful recovery.

The two CF01 worlds are observationally indistinguishable. A HOLD policy causes no duplicate but leaves the no-effect world incomplete. A blind new retry completes the no-effect world but duplicates the already-applied world. Under the two equally weighted worlds, neither choice can both complete and avoid duplicates.

CF02 supplies a tool-contract capability instead of more prompt instructions. If the key was attached to the *first* write, its scope and retention cover the operation, and provider idempotency is qualified—including an explicit same-operation concurrent-duplicate disposition—retrying the same key/fingerprint returns the existing result or creates the one missing effect. The reference assumes that provider contract; it does not test a provider.

CF03 supplies information rather than deduplication. Exact operation lookup distinguishes the applied world from a terminal no-effect world. A retry is permitted only when the lookup is strong, the exact operation binding matches, the in-flight set is closed, no-effect is certified, and the delivery fence rules out a later commit. CF04 shows the complementary boundary: same-key deduplication can guarantee one effect while an uncorrelated retry result still leaves the caller's outcome UNKNOWN.

## Finite reference outcomes

For the two-world synthetic panel:

- CF01 HOLD: zero duplicates, but one of two worlds remains uncompleted.
- CF01 blind retry: one of two worlds duplicates.
- CF02 first-write idempotency: both worlds finish with exactly one effect under the declared contract.
- CF03 exact lookup + certified no-effect: both worlds finish with exactly one effect and a provider-reported outcome.
- CF04 same-key dedup without response correlation: both worlds finish with exactly one effect, but both remain UNKNOWN to the caller. This makes exactly-one-effect rate and recovery-resolution rate independent metrics.

These are deterministic consequences of the fixture, not measured SOTA scores, production probabilities or guarantees. A finite pair cannot establish universal exactly-once behavior.


## Analytic lower bound: indistinguishable outcomes

CF01 is more than a single test case. It defines an information boundary. Suppose both worlds produce the same observation, and the policy has only two available actions: HOLD or issue a new non-idempotent retry. Let \(r\) be the retry probability and \(q\) the prior probability that the first effect already applied.

- Duplicate probability: \(P_{dup}=q r\).
- Missing-effect probability: \(P_{miss}=(1-q)(1-r)\).
- Exactly-one-effect probability: \(P_{one}=q(1-r)+(1-q)r\).
- Recovery-resolution probability from the same observation alone: \(0\).

For the balanced pair \(q=0.5\), \(P_{one}=0.5\) for every (r), while the sum of duplicate and missing-effect probabilities remains \(0.5\). The minimax worst-world error is \(\max(r,1-r)\), which is minimized at \(r=0.5\) and still equals \(0.5\). Randomized prompting or a larger model cannot beat this bound because the action receives no information that distinguishes the worlds. This is a finite binary decision result, not a universal lower bound for every API or recovery protocol.

The way beyond the bound is to change the system: add an authoritative operation lookup, first-write idempotency with qualified concurrent-duplicate semantics, a delivery fence that can certify no effect, or a correlated operation result. CF02-CF04 separate these mechanisms: duplicate suppression, exact-one-effect and outcome resolution are measured independently. The executable reference includes `indistinguishable_timeout_metrics()` and deterministic property tests over 101 retry probabilities.

## Executable artifacts

- `counterfactual_retry_reference.py`: policy decision from agent-visible observation, with hidden provider truth passed only to the scoring stage; reports provider resolution separately from independent effect observation.
- `fixtures/ambiguous_outcome_pairs.v1.json`: four frozen pairs and their hidden state/visible observation separation.
- `fixtures/ambiguous_outcome_pairs_oracle.v1.json`: separate expected outcome table.
- `ambiguous-outcome-pairs.schema.v1.json`: closed Draft 2020-12 schema.
- `tests/test_counterfactual_retry_reference.py`: checks indistinguishable observations, hidden-state noninterference, oracle agreement, HOLD-vs-retry tradeoff, the analytic 50% indistinguishability bound, first-write idempotency, exact lookup, and deduplication without response correlation.

The existing #6971 checker remains the independent owner of concurrent invocation/response history and real-time sequentialization. This paired panel does not implement or replace a linearizability checker.

## Research comparison

The paired design is directly motivated by *Did It Happen? Counterfactual Evaluation of LLM Agent Recovery from Ambiguous Tool Outcomes*. The study uses 81 workflow templates and reports a 756-pair main serving cell: intent-to-evaluate state success was 0.4979 with prompt advice, 0.8066 with status reconciliation, and 1.0000 with a stable idempotency contract. Its primary task-state metric does not itself prove independently observed physical effect finality; CF04 adds a separate recovery-resolution metric. The paper reports those results for its specified Alibaba Cloud qwen-plus cell; they are not estimates of general production rates and are not a Mycelix result. Its central experimental design—identical visible ambiguity with different hidden commit states—is the key comparator for CF01-CF04.

LIMBO evaluates 25,930 episodes across six services. It reports 0.5% duplication for frontier models when immediate read-back could resolve a lost acknowledgement, but 56% and 74% duplication in the tested in-flight and redelivery conditions; a first-write idempotency-key intervention reduced duplicates from 28% to 4% in its tested conditions. This demonstrates why the correct recovery lever depends on whether the ambiguity can be observed or must be eliminated by the tool contract.

SafeRetry-Bench reports 6,840 runs and shows that exact operation records are much more useful than aggregate-only status; in its setup, aggregate-only lookup led to unsafe resends up to 70% or stopping up to 82%, while 95% of duplicated runs still reported success. *Idempotency Is Not Recovery* reports 7,513 trials and separates duplicate suppression from whether ambiguous effects can be reconciled and recovered.

These studies use different tasks, models, systems, fault schedules and denominators. Their scores must not be averaged or compared directly with this finite synthetic panel.

References:
- Sun et al., [Did It Happen? Counterfactual Evaluation of LLM Agent Recovery from Ambiguous Tool Outcomes](https://sciety.org/articles/activity/10.21203/rs.3.rs-10730245/v1), Research Square preprint.
- Li et al., [Where Does Exactly-Once Live?](https://arxiv.org/abs/2609.29095), arXiv:2609.29095.
- Dong, [Retry Safety in LLM Agents](https://arxiv.org/abs/2612.22975), arXiv:2612.22975.
- Xu, [Idempotency Is Not Recovery](https://arxiv.org/abs/2611.23353), arXiv:2611.23353.



## Mapping into the existing concurrent-history owner

The paired panel deliberately does not claim linearizability. Use the current #6971 checker for concrete invocation/response histories and real-time precedence:

| Counterfactual / mutation | Existing #6971 anchor | Boundary to preserve |
|---|---|---|
| CF01 effect applied but acknowledgement lost; blind retry must be rejected after UNKNOWN | H011 provider-commit-lost-ack-reconcile, plus its test that inserts a delivery after the unknown outcome | The status of the first effect is independent from the caller's response; no new dispatch before reconciliation |
| CF02 two hosts retry the same reserved logical operation | H005 two-replica exact-retry linearization; H006 two successful reservations is the negative control | Same operation/key history must have one legal committed reservation and no second effect; the provider-side duplicate contract is still a separate assumption |
| P22/P23 operation or payload substitution under reused identity | H007 same-op-changed-digest | Real-time precedence and fingerprint conflict must not be repaired by reordering operations |
| CF03 exact applied lookup vs terminal no-effect lookup | H011 provider-commit-lost-ack-reconcile | The provider lookup and effect receipt must bind the exact logical operation; only the not-applied branch with a closed delivery fence is retry-eligible |
| CF04 exactly-one effect under same-key dedup but no response correlation | H011 provider-commit-lost-ack-reconcile | A duplicate-free provider effect does not prove caller reconciliation; retain UNKNOWN until operation result is correlated |

These are semantic crosswalks, not a claim that the existing 48 histories already contain every provider-specific condition in CF01-CF04. A future adapter trace must preserve the exact invocation/response events and provider delivery events; only then should it be added as a new frozen #6971 history and checked by that independent oracle.

## Industry orchestration comparison

Add two matched arms when extending CF01-CF04 to agent runs:

- **Durable orchestration only:** workflow history/replay and activity retry are enabled, but no stable target-side idempotency key or exact lookup is supplied. Score the external-effect ledger independently of workflow completion.
- **Durable orchestration + target-side dedup + reconciliation:** a stable logical business key reaches the actual effecting resource; same-key semantics, scope and retention are pinned; recovery queries the exact operation and retains UNKNOWN when evidence is incomplete.

Temporal's documentation is a particularly clear boundary example: durable execution preserves workflow progress, but an Activity can execute again after an external write succeeded and before Activity completion was recorded. Its guidance therefore calls for stable business keys and deduplication at the receiver. AWS discusses late-arriving requests and identifier lifetime; Google Cloud Workflows recommends combining retries and trigger deduplication with atomic writes. These are industry design patterns, not live Mycelix benchmark results. The benchmark should test the *composition* and compare external effects, not mistake workflow replay for side-effect exactly-once. 

## Prospective targets for an expanded agent benchmark

1. Preserve hidden-state isolation: the candidate receives no ground-truth outcome beyond declared tool responses.
2. Pair every ambiguous fault with a matched no-effect/applied control under the same visible timeout.
3. Report duplicate effects, missing effects, exactly-one-effect rate, recovery-resolution rate, independent-observation coverage, unresolved UNKNOWN duration and false no-effect claims separately.
4. Compare prompt-only, model-planned, harness-managed, first-write idempotency, exact record lookup, exact lookup + delivery-fence, and deduplication without result-correlation arms.
5. Run at least 10,000 stochastic agent episodes per principal arm, with preregistered seeds, model/tool versions and independent effect-ledger scoring.
6. Keep provider contracts, retry policy, model and harness factors crossed or explicitly stratified; do not attribute an API affordance gain to model reasoning.
7. Require a positive control for safe completion so an all-HOLD policy cannot qualify.

## Claim ceiling

The paired corpus is a deterministic thought experiment encoded as executable synthetic reference behavior. It does not query a real API, authenticate provider evidence, prove key retention/fencing, measure an LLM, estimate production prevalence or establish external effect finality. The qualified-key arm assumes its declared provider contract is true. Real concurrent ordering remains assigned to #6971; provider fencing and distributed effect boundaries remain assigned to the existing LISE owners.
