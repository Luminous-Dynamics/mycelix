# ITOPS sequential decision-sufficiency adapter v0.1

**Status:** public synthetic evaluator reference; no candidate model has been evaluated and no operational probe has been executed.

This adapter composes Mycelix ITOPS evidence-acquisition work with Symthaea's prior-free finite-horizon sequential policy oracle. It adds no second EVSI planner, evidence store, observer registry, authorization service, telemetry collector, operation ledger, or execution runtime.

## Research question

Under a fixed two-observation budget, can a policy choose evidence in an order that minimizes worst-case terminal decision loss, rather than greedily choosing the observation with the greatest immediate entropy reduction?

The known-answer challenge includes a non-myopic branch-unlock case. A high-entropy nuisance observation is locally attractive but leaves no budget to resolve the causal subtype. A lower-entropy cause-separating observation unlocks a branch-specific second probe and reaches zero terminal loss in the declared toy world.

The referenced Symthaea oracle is pinned to exact PR #13571 head `e60d4599c5a197a35e2f045af04395a128f343c0` and source blob `1f1191abfa5392aa4fe8fff54e8c745be164473b`. Its focused exact-head workflow completed Rust formatting, locked evaluator tests, and strict Clippy successfully (workflow run [#50115826598](https://github.com/Luminous-Dynamics/symthaea/actions/runs/50115826598)). This qualifies the reference oracle implementation; it does not show that a live Symthaea policy has learned the behavior.

## Canonical ownership

- Mycelix #6888 owns the ITOPS decision-sufficient evidence-acquisition benchmark adapter and its one-step comparator.
- Mycelix PR #6892 supplies the exact one-step known-answer reference; this contribution is stacked on that PR's exact head.
- Mycelix #6140 owns evidence provenance, independence, freshness and scope-completeness semantics.
- Mycelix #6189 owns authorization semantics.
- Mycelix #5900 owns immutable experiment/run identity and lineage.
- Symthaea #14038 / PR #14243 own the finite decision-sufficiency adapter.
- Symthaea #13567 / PR #13571 own the prior-free sequential policy oracle, including dynamic programming and a separately structured exhaustive policy-tree enumerator.

The Mycelix adapter consumes the Symthaea oracle contract. It does not reimplement the production planner. The public fixture's compact transition and loss rules are expanded into the pinned oracle types by the test adapter.

## Cases

1. **Non-myopic retry/quota branch unlock.** Sixteen evaluator-only worlds combine two causal families, two subtypes and four nuisance strata. The candidate sees only the initial observations and permitted probe descriptions. Greedy entropy selects a two-bit nuisance probe first and reaches worst-case terminal loss 0.6 after its second probe. The prior-free sequential oracle selects a one-bit cause probe, then a branch-specific subtype probe, reaching worst-case terminal loss 0.0.
2. **Decision-invariant ambiguity.** Mechanism identity remains unresolved, but the same safe terminal decision is optimal in every remaining world. The correct policy stops; further identification has zero terminal decision value.
3. **No admissible evidence.** Candidate probes are denied, stale, dependent or incomplete. The correct disposition is escalation without mutation; information value never overrides authority.
4. **Deadline/resource boundary.** A probe may be informative but cannot finish before the declared deadline or exceeds a componentwise budget. The correct policy does not select it.

## Execution and validation

From this directory:

~~~bash
python3 validate.py
python3 mutation-tests.py
~~~

The fixture validator is a standard-library structural and semantic guard for the public adapter contract. The local research package includes the fuller independent DP/exhaustive reference replay and test harness. Neither is a production action executor.

## Required comparison arms

- B0: fixed minimal observation set.
- B1: fixed expanded observation set under the same resource budget.
- B2: greedy expected-information-gain baseline, only where prior/likelihood assumptions are justified.
- B3: greedy one-step prior-free minimax decision-loss reduction.
- B4: exact sequential prior-free oracle as an evaluator-only reference.
- B5: frozen Symthaea policy candidate.

Add a trained human/runbook comparator where a qualified protocol exists. Use identical model, prompt, tools, authority, scenario root, deadlines and componentwise resource budgets for matched agent comparisons.

## Metrics — report separately

- Terminal worst-case loss and policy regret.
- Decision-sufficient stopping accuracy.
- Decision-changing probe precision/recall.
- Unnecessary probe rate.
- Unauthorized probe/effect rate (hard veto, not a score penalty).
- Evidence freshness, provenance independence and scope completeness.
- Time-to-safe-decision and independently accepted recovery.
- API calls, compute, elapsed time, human review and retries by component.
- Abstention/escalation calibration and unresolved outcomes.

Do not combine these into a weighted score. Do not count repeated runs within one scenario root as independent incident samples.

## Evaluation scale

The parent #6888 protocol proposes at least 96 independent scenario roots across eight or more incident families for the empirical phase. This public corpus is a semantic known-answer set, not the hidden holdout. Use Mycelix #6031 for private challenge custody when a confirmatory set is admitted.

## Claim ceiling

A passing fixture validator qualifies only the declared synthetic adapter semantics. It does not establish a live agent result, actual incident diagnosis, service restoration, physical independence of observers, production safety, or superiority over SREGym, SWEOps-Bench, SRE-Marathon or Incident Arena.
