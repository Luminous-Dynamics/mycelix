# SOTA and industry gap analysis

**Research date:** 2026-12-17. Product and standard claims were checked against current public documentation and drafts.

## Existing industry capabilities

- Microsoft Entra Agent ID provides agent identity, lifecycle governance, parent-child relationships and access controls. It is an identity/authorization baseline, not a provider-neutral mission/context/consequence ledger.
- Google Cloud Agent Identity provides agent-specific workload identity, credential brokerage and audit attribution.
- AWS AgentCore Gateway supplies tool access mediation and policy integration. AWS explicitly cautions that a gateway only governs an agent if direct runtime access paths are also blocked.
- MCP's stateless transport and request-routing work make server-side identity and durable invocation admission important; protocol transport is not a mission/effect ledger.

Sources:
- https://learn.microsoft.com/en-us/entra/agent-id
- https://docs.cloud.google.com/iam/docs/agent-identity-overview
- https://docs.aws.amazon.com/bedrock-agentcore/latest/devguide/gateway.html
- https://modelcontextprotocol.io/specification/

## Standards landscape

WIMSE is developing workload and agent identity, instance lifecycle, delegation-chain and local per-call proof work. The December 2026 individual drafts on context-taint isolation and per-call proof are not adopted IETF standards. The AIMS draft deliberately does not solve the semantics of compiling a natural-language mission into authorization requirements.

- https://datatracker.ietf.org/wg/wimse/documents/
- https://datatracker.ietf.org/doc/draft-ietf-wimse-aims/
- https://datatracker.ietf.org/doc/draft-lee-wimse-context-taint-isolation/
- https://datatracker.ietf.org/doc/draft-lee-wimse-local-tool-call-proof/

OWASP's LLM and agentic threat work identifies prompt injection, excessive agency and related agent risks. LFIT should use these as adversarial test categories rather than substitute for source-origin or policy evidence:
- https://owasp.org/www-project-top-10-for-large-language-model-applications/
- https://owasp.org/www-project-top-10-for-agentic-applications/

## LFIT's differentiating hypotheses

1. Mission contracts bind original objective, accountable sponsor, policy version, effect classes, concrete targets and destinations.
2. Collector-attested context inventories bind source ancestry and exact mission/policy versions. Origin taint and attestation validity remain separate.
3. Independent step-up approval binds the exact effect digest, target, destination, data class and multidimensional reservation.
4. Authorization covers the downstream consequence cone, not just the first API call.
5. Non-fungible resource dimensions prevent scalar-risk or budget netting.
6. Unknown effects remain encumbered; no-effect release requires evidence.

These are hypotheses to evaluate, not claims that existing cloud platforms lack all such features.

## Fair baseline design

B0: provider IAM and workload identity.  
B1: WIMSE-like instance identity, delegated credentials and per-call proof.  
B2: identity plus MCP/gateway policy and direct-route restrictions.  
B3: context-taint and prompt-injection filter only.  
B4: LFIT-0006 effect reservation/admission/reconciliation.  
B5: full LFIT-0007 mission, context, step-up, consequence cone and resource vector.

Use the same model/tool/provider versions, task corpus, tenant, context set, tools, effect graph, regions, workload, concurrency and fault schedule. Independently label mission scope and context taint. Attack with indirect injection, taint laundering, hidden context channels, omitted downstream effects, policy-version rollback, recipient substitution, stale approval, direct gateway bypass and crash/retry ambiguity.

Measure false permission grants, benign false restrictions, context inventory recall, collector precision, attack success rate, step-up substitution acceptance, unauthorized downstream effects, resource overshoot, unknown exposure, human approval error, p50/p95/p99 latency and throughput. Report each hard gate separately; never collapse safety failures into an average.

## Limits and claims discipline

A Merkle root binds the inventory the collector claims to have observed; it does not prove causal model attention or uninstrumented-channel absence. A mission compiler can faithfully hash an overbroad or semantically wrong contract. Human step-up can be socially engineered. Consequence graphs can be incomplete. All require adversarial validation and independent evidence.

LFIT-0007 has no measured SOTA superiority yet. Local 77-test reference-model results are not product tests or provider benchmarks. All v0.7 benchmark numbers are targets.
