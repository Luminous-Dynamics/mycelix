# DWPA benchmark and qualification plan v0.8

## Evidence integrity

- 100% of published measures carry unit of analysis, population, geography, period, definition, source, release, acquisition date, method and upstream lineage.
- Zero silent pooling across incompatible estimands.
- Zero independent-replication claims based only on distinct URLs or unreviewed source labels.
- Zero person-level wealth-threshold counts inferred from household percentile shares.
- Derived outputs have replayable transformation lineage.
- Evidence DAGs reject missing inputs, duplicate IDs, self-dependencies and cycles.

## Source-lineage benchmark

Test republished data from one upstream source (one lineage); distinct datasets using the same estimator (potentially independent only after reviewed assessment); derived outputs with multiple root sources; overlapping sources; missing pairwise assessments; and conflicting assessments.

Initial engineering target: zero false-positive independent-replication classifications on the frozen synthetic corpus. External adjudication is required before a real-data precision claim.

## Survey/statistical parity

Freeze dataset hash, survey version, weight, strata, PSU, FPC, replicate method/factors, imputation variant, missingness rule, estimator, finite-population treatment and degrees of freedom. Compare against a mature implementation such as R \`survey\` or Stata \`svy\` under matching declarations.

Report point-estimate and standard-error differences, interval coverage and reason-coded failures. Fixture parity is not empirical parity. DWPA is not a replacement estimator engine.

## Top tail and macro reconciliation

Report raw survey, top-tail-adjusted and national-accounts-aligned results as separate variants. Test multiple defensible tail models and parameter uncertainty. Preserve wealth-versus-income, household-versus-person, pensions, liabilities, valuation dates and institutional sectors.

## Ownership, control and competition

Measure economic entitlement, legal title, voting, appointment, veto and operational rights separately. Require complete share/rights inventories before point HHI; otherwise bound or abstain. Calculate market HHI/CR4 only with a defined relevant market and complete market-share vectors.

## Productive ownership and capital accounts

Track eligibility, offers, enrollment, purchase, contribution, current holding, retained balance, voting and exit longitudinally. Report worker-asset diversification and employer-stock exposure. Reconcile seeds, contributions, returns, fees, withdrawals, tax treatment and inflation exactly.

## Causal qualification and SOTA claims

Require design-specific diagnostics and falsification tests for RCT, DiD, RDD, IV and synthetic control. Post-hoc disclosure satisfies transparency only; it does not upgrade evidence status.

Claim superiority only after a preregistered, reproducible advantage over a named baseline on the same data, estimand, population, uncertainty method and information/compute budget. Do not worsen false positives, abstention quality, privacy, appealability or rights guardrails.
