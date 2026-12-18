# LEGAL-IMPACT-EVAL-001 — benchmark v0.1

The 20-case public fixture covers baseline and hypothetical scenarios, unreviewed legal basis, stale and mismatched owner binding, model scope drift, incomplete evidence, floor breaches, late evidence, provider self-report, causal overclaim, independent outcomes and malformed forecast intervals.

Expected disposition counts:
- SCENARIO_ADMISSIBLE: 5
- REVIEW_REQUIRED: 4
- INDETERMINATE: 3
- REJECTED: 8

This is a synthetic validator corpus, not an impact model or legal performance benchmark.

Prospective gates (targets, not results):
- 100% exact owner/revision/digest binding.
- zero scenario-derived legal applicability/compliance promotions.
- 100% UNKNOWN/CONFLICT/NOT_RUN/incomplete-coverage preservation.
- zero hindsight leakage for later-recorded evidence and zero omission of evidence recorded by the accepted knowledge cutoff.
- 100% source/jurisdiction/population/denominator binding.
- 90% forecast-interval coverage for nominal 90% intervals on held-out data, reported by subgroup and horizon.
- calibration, sharpness, tail error, service-floor and rights violations reported independently.
- causal labels require a declared estimand, identification design, diagnostics and independent outcome observation.

Compare status quo, domain-owner model baseline, simple static/cost-benefit baseline and composed legal-to-outcome profile on identical inputs, horizons and compute budgets. Hold out whole jurisdictions, modalities, model builds, policy families and time periods. No weighted score may offset rights, safety or minimum-service breaches.
