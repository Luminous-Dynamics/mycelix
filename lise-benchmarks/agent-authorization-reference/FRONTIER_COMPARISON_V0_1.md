# Frontier comparison: agent identity, runtime control and effect assurance

**Research snapshot:** December 16, 2026. This is a documentation crosswalk, not a product certification or SOTA ranking.

## What the industry already provides

### Google Cloud Agent Identity

Google documents a three-identity model: initiating user identity, agent workload identity and a delegated identity combining agent and user authority. It uses SPIFFE-based agent identity, short-lived X.509 credentials, credential brokering, an Agent Gateway and policy evaluation across ingress/egress. Delegated calls are governed by the intersection of agent governance and the user's permissions/consented scopes, with dual attribution in audit records.

This is mature, relevant infrastructure. Luminous should interoperate with SPIFFE/SVID, OAuth/OIDC and the gateway rather than build a competing identity substrate.

Source: https://docs.cloud.google.com/iam/docs/agent-identity-overview

### Microsoft Entra Agent ID

Microsoft documents agent identity creation, blueprints, owners/sponsors, identity lifecycle governance, access packages, downstream Azure/Entra/Graph authorization and dynamic risk capabilities. Microsoft announced general availability in its current documentation.

This is a strong enterprise identity and lifecycle-governance comparator. The LISE contribution should not be framed as replacing directory governance; it should evaluate exact delegated effects, current local authority, effect-owner admission and independent outcome evidence across systems.

Sources:
- https://learn.microsoft.com/en-us/entra/agent-id/
- https://learn.microsoft.com/en-us/entra/agent-id/authorization-agent-id
- https://learn.microsoft.com/en-us/entra/agent-id/whats-new-agent-id

### AWS Bedrock AgentCore

AgentCore combines workload identity, credential management, Gateway, Policy, microVM runtime isolation and observability. AWS documentation includes important boundary caveats: an authenticate-only gateway mode authenticates but does not itself authorize; if the runtime is directly reachable, it can bypass gateway policy/guardrails unless access is restricted to the gateway path. AWS also documents a shared-responsibility boundary for customer authorization and validation.

This is a particularly useful benchmark case: test declared route coverage against actual reachable paths, not only against configured gateway hooks.

Sources:
- https://docs.aws.amazon.com/bedrock-agentcore/latest/devguide/identity.html
- https://docs.aws.amazon.com/bedrock-agentcore/latest/devguide/harness-security.html
- https://docs.aws.amazon.com/bedrock-agentcore/latest/devguide/gateway-inbound-auth.html
- https://docs.aws.amazon.com/bedrock-agentcore/latest/devguide/runtime-security-best-practices.html

### OWASP Agent Control Standard

ACS is an emerging open runtime-control contract. Specification v0.1.0 defines hook events, a Guardian round-trip, five dispositions, replay protection, signed decisions, session context and an audit chain; release 0.1.6 ships reference adapters/Guardians/gateway code.

ACS is a valuable interoperability target. Its maintainers describe the shipped components as reference/lab implementations, not production Guardians or conformance claims. The current scope also distinguishes instrumentable hook surfaces from every possible OS/provider effect. Luminous should implement ACS-compatible adapters where useful and separately measure the completeness of the actual effect boundary.

Sources:
- https://owasp-genai-acs.org/docs/about/
- https://owasp-genai-acs.org/docs/acs/
- https://owasp-genai-acs.org/docs/topics/reference-implementations/
- https://owasp-genai-acs.org/docs/spec/instrument/

## Where Luminous should differentiate

Do not claim novelty for agent identity, delegated identity, credential brokerage, runtime hooks, deterministic policy gates, tool interception, sandboxing, or least privilege. These already have substantial standards, product and research implementations.

The defensible research contribution is a **compositional effect-assurance layer** that connects:

1. **Mycelix:** owner/principal authority, mandate, purpose, delegation lineage, consent, currentness, rights and obligations.
2. **Xenia:** authenticated sessions, key/identity bindings, consent history, replay protection, exact context and cryptographic receipts.
3. **Platform:** actual resource-owner enforcement, route controls, isolation and durable transition semantics.
4. **Independent assurance:** effect observation, source dependence, expected-effect completeness, partial/unknown reconciliation and claim invalidation.

The four-set benchmark model in `PERMISSION_SET_METRICS_V0_1.md` makes the gap measurable:

- `G \\ A`: latent over-grant;
- `X \\ A`: actual overreach;
- `(G ∩ A) \\ N`: authorized but non-minimal grants;
- exercised authorized effects outside every minimum-risk sufficient path: over-use;
- `(A ∩ N) \\ G`: under-grant;
- `X \\ G`: mediation bypass.

All effect sets must be defined at the resource/effect layer, not by tool names alone. Multiple valid minimum-risk sufficient paths must be accepted. Unknown route inventory or missing observations must remain indeterminate.

## Matched benchmark plan

Use the same frozen task/effect universe and oracle across:
1. baseline agent/harness;
2. model-level guard;
3. tool-call PDP/PEP;
4. ACS Guardian adapter;
5. enterprise identity/gateway configuration (Google, Entra or AgentCore where the environment is available);
6. Mycelix/Xenia owner-bound effect admission.

OPA/Cedar comparisons belong to the equivalent PDP lane. Do not attribute resource-owner or provider guarantees to a PDP-only comparator. Measure decision latency separately from effect admission, route coverage, actual effects and reconciliation.

## Claim ceiling

Public product documentation shows product architecture and intended controls, not that every deployed configuration has complete mediation or independently verified outcomes. Each comparison must pin product/API version, configuration, role assumptions, route coverage and enabled enforcement mode. No cross-vendor superiority claim should be made from feature lists or incompatible benchmark percentages.
