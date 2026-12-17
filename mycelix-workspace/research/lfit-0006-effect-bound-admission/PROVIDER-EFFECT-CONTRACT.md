# Provider effect contract

Profiles are per API operation, not merely per vendor.

Required fields:
- provider, API version, tenant/account/project;
- region, zone and resource scope;
- operation and method;
- tool action digest plus exact outbound provider request digest;
- provider idempotency token, namespace/scope and retention horizon;
- maximum cost and currency in integer minor units;
- synchronous/asynchronous lifecycle and exact terminal states;
- read-only postcondition and observer provenance;
- compensation semantics and ambiguity policy.

Unknown provider semantics fail closed for automatic retry and budget release.

## Known operation-specific semantics

- AWS EC2 RunInstances distinguishes Regional and Zonal idempotency. The selected scope depends on request parameters, including AZ or subnet. Resolve subnet-to-AZ before retry; keep account, request and token exact. https://docs.aws.amazon.com/ec2/latest/devguide/ec2-api-idempotency.html
- Azure repeatability headers apply only where the exact API method documents them. Preserve Repeatability-Request-ID and first-sent time; distinguish operation acceptance from final state. https://github.com/microsoft/api-guidelines/blob/vNext/azure/Guidelines.md
- Google AIP-155 request_id support is method-specific. AIP-151 long-running operations are terminal only when done and carrying a response or error. https://google.aip.dev/155 and https://google.aip.dev/151

## Retry table

| Observation | Action | Accounting |
|---|---|---|
| Proven never left adapter | New proof attempt for same effect ID | Keep original reservation |
| May have left; exact provider idempotency contract still valid | Retry same token and same request | Keep original reservation |
| May have left; guarantee absent, expired or unknown | Do not issue another create; query/quarantine | Keep full maximum encumbered |
| Provider accepted / LRO pending | Poll same operation | Keep reservation |
| Terminal evidence + postcondition | Settle actual cost, release unused | Move actual to settled |
| Terminal proof of no effect | Release reservation | Return to free |
| Partial outcome or conflicting observations | Quarantine or compensate as separate effect | Keep uncertain amount encumbered |

Provider idempotency does not protect the local authority ledger from cloned snapshots. One-use local admission does not prove provider-side exactly-once execution. Both layers are required and remain separate.
