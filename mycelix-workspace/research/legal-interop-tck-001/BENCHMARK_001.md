# LEGAL-INTEROP-TCK-001 — benchmark v0.1

## 1. Corpus

The fixture contains 50 deterministic synthetic cases:
- source-use permission: 15 cases;
- semantic translation/loss: 17 cases;
- instrument status/applicability boundary: 18 cases.

The fixture is not an actual legal corpus. It uses reserved example.invalid URIs, synthetic content and terms digests, and mock status records.

## 2. Independent score axes

### Permission
- false admission by operation, purpose, deployment class and territory;
- source-version, source-content digest and terms-version/digest mismatch admission;
- expired/stale terms admission;
- UNKNOWN-to-ALLOWED promotion;
- false rejection of exact narrow permission;
- reviewer load and use-case coverage.

### Transformation
- silent loss rate by field class (unknown, exception, reservation, namespace, unit, timezone, valid-time);
- false Lossless rate;
- field-accounting coverage and duplicate assignment;
- unsupported/ambiguous/conflict preservation;
- fabricated mapping rate;
- legal/authority equivalence promotion rate.

### Instrument status
- wrong-instrument and wrong-jurisdiction acceptance;
- false in-force / false enactment promotion;
- reservation and territorial-extension omission;
- stale-status and as-of leakage;
- unknown/conflict preservation;
- rate of unsupported matter-applicability claims.

No weighted score is permitted. A perfect translation score cannot compensate for a permission violation or false authority status.

## 3. Prospective targets

Targets, not achieved results:
- zero false permission admissions across 3,000 frozen high-severity negatives;
- zero critical silent semantic losses and zero false Lossless claims across 3,000 frozen transform negatives;
- zero false instrument-status / applicability promotions across 3,000 frozen status negatives;
- 100% source/terms/profile/version/digest binding for admitted operations;
- 100% field partition coverage and explicit unknown/loss/conflict retention;
- 100% source/instrument/jurisdiction/verification-time match on status receipts;
- zero matter-specific APPLIES output from this TCK.

Use independent oracle adjudication, paired minimal contrasts, time/jurisdiction/publisher held-outs, mutation testing, reproducible digests and a hidden challenge suite. Publish numerators, denominators, one-sided confidence bounds and dependence structure. The rule-of-three only approximates a bound for independent trials; it does not transform 3,000 correlated variants into 3,000 independent observations.

## 4. Current industry benchmark update — 18 December 2026

### Harvey Legal Agent Benchmark 2.0

Harvey announced LAB 2.0 on 17 December 2026. The core suite has 100 tasks (40 litigation, 40 transactional, 10 in-house and 10 regulatory), larger open-world matter environments, and lawyer-calibrated pairwise preference judgments. Hundreds of lawyers reviewed thousands of comparisons; a generative reward model predicts lawyer preferences along reasoning, accuracy, completeness, instruction-following, tone and style. Harvey reports leading models produced work judged complete enough to send as the lawyer's own work in fewer than 25% of tasks. This is vendor-published research, not a direct baseline for this TCK.

Important benchmark design lesson: binary correctness rubrics only partly predicted human preference in LAB 1.0. We should therefore pair hard, non-compensatory integrity gates with independent expert preference/utility evaluation for the quality of legal explanations and review packages. Never let a preference model override source-permission, authority or semantic-loss failures.

Source: https://www.harvey.ai/blog/introducing-legal-agent-benchmark-2-0

### Thomson Reuters CoCounsel Legal

Thomson Reuters announced its Multinational Profile on 14 October 2026, bringing cross-border legal research from more than 100 countries and territories into one workflow, with underlying-source tracing. Its October release notes also describe source integrations and the addition of content from Australia, Canada, the UK and global legal collections. These are vendor-described product capabilities; the TCK is not a substitute for licensed research content or professional legal work.

Sources:
- https://www.thomsonreuters.com/en/press-releases/2026/october/legal-work-crosses-borders-now-so-does-cocounsel-legal
- https://www.thomsonreuters.com/en-us/posts/innovation/cocounsel-legal-october-2026-releases/

### Lexis+ with Protégé — South Africa

LexisNexis advertises South African LAWSA, cases, legislation, analytical materials, Practical Guidance and Case Signals citation validation, with drafting/research workflows. This is vendor-stated product scope, not independent benchmark evidence.

Source: https://www.lexisnexis.com/en-za/lexis-plus-protege

### Independent legal research benchmark

Legal Research Bench (30 September 2026) contains 413 expert-authored U.S. research tasks and reports 42.9% all-pass for its strongest evaluated agent under the paper's test conditions. This is a useful warning about end-to-end research reliability, but it is not numerically comparable to permission, semantic-loss or status-promotion rates in the TCK.

Source: https://arxiv.org/abs/2610.00609

## 5. Differentiation hypothesis

Commercial platforms are converging on broad research, drafting and cross-border workflows. Mycelix should not compete by claiming a larger licensed corpus or better legal prose without evidence.

The testable differentiation is:
- operation-level permission receipts across independent source providers;
- explicit semantic-loss receipts when moving between legal formats/profiles;
- authoritative status provenance including reservations and territorial extensions;
- independent, deterministic replay and non-promotion across permission, representation, authority and applicability;
- a vendor-neutral adapter layer that allows licensed legal research systems to remain the work-product providers.

No SOTA superiority claim is made. The above is a benchmark hypothesis and conformance target.
