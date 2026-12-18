# LISE provider-contract reference P01-P13

**Status:** synthetic policy mapping and frozen test panel. It does not implement a provider API or prove the behavior of a live provider.

P01-P13 converts the published Adyen API idempotency semantics and Circle Agent Spend Lab's documented sample behavior into explicit retry/disposition cases.

| Case | Property | Expected behavior |
|---|---|---|
| P01 | Provider idempotency retention expired while outcome unknown | HOLD; reconcile original operation |
| P02 | Same logical operation retried against a different region where keys are not shared | HOLD regional failover and reconcile |
| P03 | Provider returns 409/422 error 704 for already processed/in-flight operation | WAIT and reconcile; do not create a second operation |
| P04 | Explicit transient-error true | Retry same provider key after backoff |
| P05 | transient-error missing or false | HOLD; no automatic retry |
| P06 | Adyen 503/error 703 with transient-error true | Retry same key after backoff, never unkeyed |
| P07 | Same provider key and operation ID with changed payload digest | Conflict; no retry |
| P08 | Sample's single-process budget used where cross-process shared budget is required | HOLD or use separately qualified single-writer allocation |
| P09 | Circle sample uncertain payment | Keep reservation and block later purchase |
| P10 | Adapter reports settlement with no independent verification | ProviderReportedOnly |
| P11 | Debit applied but recipient credit not observed | PARTIAL; reconcile and separately authorize compensation |
| P12 | Idempotency store unavailable and unkeyed fallback requested | HOLD; unkeyed high-impact fallback forbidden |
| P13 | Provider key expired but logical operation identity remains | Reconcile using stable logical operation ID |

The reference distinguishes:
- **Logical operation identity:** durable Mycelix ID; never replaced on retry.
- **Provider idempotency key:** provider-specific and potentially bounded by account, region, endpoint and retention.
- **Budget reservation:** separate concurrency/accounting control.
- **Provider report:** assertion made by payment service/adapter.
- **Independent observation:** a separate evidence obligation owned by #6140.

The evaluator is intentionally simple and deterministic. It does not perform HTTP calls, use provider credentials, sign requests, or create payments. It maps input properties to expected disposition. Provider-specific test results still require sandbox/production-like fault injection and independently captured histories.

Sources:
- Adyen: https://docs.adyen.com/development-resources/api-idempotency
- Circle Agent Spend Lab: https://github.com/circlefin/circle-agent-spend-lab
