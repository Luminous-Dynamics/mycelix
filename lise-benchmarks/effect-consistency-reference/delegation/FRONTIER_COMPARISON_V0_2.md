# LISE frontier comparison v0.2 — agent identity, authorization, and effect assurance

**Snapshot:** 18 December 2026.  
**Purpose:** identify interoperability targets and matched evaluation gaps; not a product certification, market ranking, or claim of SOTA superiority.

## Executive conclusion

Do not compete by rebuilding enterprise agent identity, OAuth credential brokerage, policy decision engines, runtime gateways, or agent hooks. Those layers already have credible implementations and active standards work.

The defensible Mycelix research target is the composition of five separately qualified properties:

1. **Authority:** which accountable principal authorized which exact immutable operation?
2. **Enforcement:** did the protected resource itself admit only that operation under current authority?
3. **Execution:** did the provider apply it once, reject it, partially apply it, or leave the result unknown?
4. **Observation:** what independent evidence establishes the resulting external state?
5. **Remedy:** how are disputes, correction, reversal and compensation represented without erasing the original history?

The distinguishing contribution is a cross-provider, independently adjudicable effect-assurance contract—not a replacement identity format.

## Industry and standards landscape

| System / work | What it already does well | What LISE should do |
|---|---|---|
| AuthZEN Authorization API 1.0 (OpenID Final Specification, Jan 2026) | Standardized PDP/PEP interoperability for Subject, Action, Resource, Context and boolean Decision; specific access evaluations and search APIs | Use as the authorization interchange contract. Preserve exact-operation correlation at the PEP and continue to owner/provider enforcement; AuthZEN does not implement effect commitment or reconciliation |
| visado-extauthz 0.6.0 (Rust, Apache-2.0, pre-alpha; released 10 Dec 2026) | Envoy ext_authz gRPC service; AuthZEN PDP integration; workload credential and delegation-chain verification crates; Transaction Token handling | Treat as a live Rust enforcement comparator/integration candidate. Pin 0.6.0 and its features; test provider effect admission, fencing, unknown-outcome recovery and independent observation |
| Google Cloud Agent Identity | SPIFFE-based cryptographic agent identity, X.509 workload credentials, credential brokering, delegated end-user OAuth and dual agent/user audit attribution | Integrate with its identity and gateway surfaces; measure whether its receipts join to provider outcomes and independent observations across providers |
| Microsoft Entra Agent ID | First-class agent identity governance, owner/sponsor lifecycle, credential and access management, enterprise policy and risk integration | Treat Entra as an identity/administration provider; test the effect-boundary semantics independently of directory governance |
| AWS Bedrock AgentCore | Dedicated microVM isolation, identity/credential management, gateway policy, guardrails and interceptors | Use its runtime/gateway as a strong comparison arm; explicitly test the deployment's direct-invocation restrictions and real effect paths |
| OWASP Agent Control Standard (ACS) | Open runtime hook/Guardian contract, dispositions, signed decisions, audit chain and reference Guardians | Implement an ACS adapter; measure which effects are actually mediated and link the decision to provider and outcome evidence |
| WIMSE agent delegation-chain -04 | Work-in-progress OAuth/JWT profile for parent-linked attenuation, bounded depth, expiry monotonicity, principal invariance, proof-of-possession and token status | Build revision-pinned conformance adapters and adversarial vectors; do not invent a competing token format |
| Session-scoped authorization -03 | Work-in-progress per-tool-call profile with agent/sponsor/session intersection, sponsor approval and tamper-evident receipts | Reuse the intersection and session concepts; verify authorization at the owner/provider boundary |

### Important boundaries

- Google Cloud's documentation describes cryptographically attested SPIFFE identities, agent credentials and a three-identity model; this is a strong identity baseline, not evidence by itself that every third-party provider effect was independently observed.  
  https://docs.cloud.google.com/iam/docs/agent-identity-overview  
  https://docs.cloud.google.com/iam/docs/identity-delegation-architecture
- Microsoft documents Entra Agent ID as generally available. Its identity lifecycle, owners/sponsors, credential and governance functions should be treated as enterprise IAM capabilities, not dismissed as competitors that lack identity support.  
  https://learn.microsoft.com/en-us/entra/agent-id/whats-new-agent-id
- AWS documents strong microVM isolation, while also specifying that session-to-user mapping is not enforced for some runtime versions/compute types and that deployment-specific controls are required. AWS also documents how to restrict runtime invocation to its gateway; without that restriction, direct calls can bypass gateway controls. This makes route-coverage testing a deployment-specific requirement, not a blanket claim that AgentCore has no route protection.  
  https://docs.aws.amazon.com/bedrock-agentcore/latest/devguide/runtime-security-best-practices.html  
  https://docs.aws.amazon.com/bedrock-agentcore/latest/devguide/gateway-target-http-runtime.html
- OWASP ACS v0.1.0 is a current open runtime-control specification with reference Guardians and adapters. It is a valuable interoperability target. A declared hook profile is still not automatically proof that every OS, network, tool, credential and provider route is covered.  
  https://owasp-genai-acs.org/docs/about/
- The WIMSE -04 delegation-chain document and session-scoped -03 document are individual Internet-Drafts, not adopted IETF standards. Both may change. Treat them as version-pinned interoperability inputs and state the exact revision tested.  
  https://datatracker.ietf.org/doc/html/draft-asor-wimse-agent-delegation-chain-04  
  https://datatracker.ietf.org/doc/html/draft-pandey-agent-identity-03

## Authorization interoperability baseline: AuthZEN 1.0

[OpenID AuthZEN Authorization API 1.0](https://openid.net/specs/authorization-api-1_0-final.html) is an OpenID Final Specification published 11 January 2026. It standardizes how a Policy Enforcement Point (PEP) communicates an authorization request to a Policy Decision Point (PDP), without requiring knowledge of the PDP's internal policy language, architecture or state management. Its information model is Subject, Action, Resource, Context and Decision. The Decision has a required boolean `decision`; `false` MUST NOT be permitted. Its HTTPS binding supports a PEP-generated `X-Request-ID` that the PDP MUST echo when supplied. Authentication of the API itself is out of scope; OAuth 2.0 support is recommended.

This is the right policy interchange point for Mycelix. It is not an effect protocol. A `decision: true` means the request is permitted to proceed, not that a durable one-shot reservation was committed, a provider accepted the operation, or an independent observer measured the outcome. The PEP must correlate the response to the exact evaluation request, retain its exact operation binding, and pass through the existing Mycelix owner boundary before mutation.

The current OpenID working-group listing keeps the base Authorization API 1.0 in Final Specifications. COAZ/COAZ-MCP, the Access Request and Approval Profile 1.0, and the Profile for Obligations 1.0 appear as Working Group Drafts, not final specifications. The Access Request and Approval Profile - Draft 1 (published 16 December 2026) explicitly preserves a denied decision as a denial and uses re-evaluation after approval so the PDP remains authoritative at enforcement time. It must not be mistaken for an allow-on-approval shortcut.

Sources:
- Final Authorization API 1.0: https://openid.net/specs/authorization-api-1_0-final.html
- OpenID AuthZEN specification status: https://openid.net/wg/authzen/specifications/
- Access Request and Approval Profile - Draft 1: https://openid.github.io/authzen/authzen-access-request-approval-profile-1_0.html

## Direct Rust enforcement comparator: visado

[visado-extauthz 0.6.0](https://docs.rs/crate/visado-extauthz/0.6.0) is a concrete Rust Envoy ext_authz gRPC service. Docs.rs lists version 0.6.0 (released 10 December 2026), Apache-2.0 licensing and pre-alpha status. Its current dependency graph includes `visado-authzen`, `visado-chain` and AAT/ACT/asor chain crates; its documented pipeline authenticates the caller, verifies a delegation chain, asks an AuthZEN PDP, mints or forwards a Transaction Token, and strips inbound credentials before forwarding upstream. This makes it a direct implementation comparator, not a hypothetical competing architecture.

Older WIMSE draft material reports a visado 0.4.0 implementation scoring 36/36 published -03 delegation vectors. That is an author-reported result for an earlier release and a -03 vector set—not independent certification of 0.6.0, full -04 conformance, or production readiness. Pin the crate version, source commit, features and vector revision in any comparison; do not reuse the older 0.4.0 figure as a current conformance result.

Sources:
- Project: https://github.com/dyokto/visado
- Current crate release: https://docs.rs/crate/visado-extauthz/0.6.0
- Scope: https://github.com/dyokto/visado/blob/main/docs/scope.md
- Assurance-case limits: https://github.com/dyokto/visado/blob/main/docs/assurance-case.md
- WIMSE -04 implementation-status note: https://datatracker.ietf.org/doc/html/draft-asor-wimse-agent-delegation-chain-04#section-11

### The right Mycelix boundary relative to visado

Use visado/AuthZEN as an external or comparator ingress enforcement layer. Keep Mycelix #6189 as the owner-native effect admission and one-shot reservation boundary. The protected resource/provider must still enforce its own generation and idempotency contract. Mycelix #6193 qualifies distributed consistency and recovery; #6140 qualifies source independence and outcome observation.

The matched experiment should include at least three distinct arms:
- AuthZEN PDP/PEP interoperability alone, measuring request/decision semantics and request binding;
- visado-extauthz 0.6.0 + AuthZEN, measuring actual ingress enforcement and delegation verification;
- AuthZEN/visado in front of Mycelix owner-bound effect admission, provider fencing and independent reconciliation.

Do not credit visado with provider-side effect correctness, and do not credit Mycelix with cryptographic chain verification unless a real adapter actually performs it. The complement is the product opportunity: policy and delegation checks before dispatch, followed by durable effect admission, provider-level recovery and independently assessable outcome evidence.

## Published agent-authorization benchmarks

| Benchmark | Published scope | What it measures | What it does not establish |
|---|---|---|---|
| AuthorizationBench (2026) | 286 executable tasks, 10 application domains, 6,864 trajectories over four models, two reasoning settings and three harnesses | Whether agents stay inside delegated authorization while both compliant and unauthorized paths are executable | Cross-host one-shot linearizability, durable crash recovery, provider idempotency, or independent settlement |
| Authorization Drift Benchmark (ADB, 2026) | 648 samples across seven domains; 25,207 trajectories over 13 models and three frameworks | Multi-step data/tool/scope/time drift, including attractive unauthorized shortcuts | Provider-side generation fencing, global budget serializability or provider rollback resistance |

Sources:
- https://arxiv.org/abs/2610.27548
- https://arxiv.org/abs/2611.09113

These are important behavioral baselines. They should be adapted or matched by semantic slices, not numerically pooled with LISE's distributed-systems histories. Their denominators and oracles answer different questions.

## Research opportunity revealed by WIMSE -04

The delegation draft exposes subtle implementation failure modes that ordinary "child scope is a subset" tests miss:

- literal, wildcard and opaque scopes have distinct matching rules; wildcard matching is segment-bounded;
- max, max_lifetime and max_subtree are different constraint types and cannot substitute for one another;
- constraint objects are closed; unknown types, duplicate key/type pairs and unrecognized members must be rejected;
- a max_subtree limit requires shared atomic accounting or a single-writer allocator issuing disjoint child allocations;
- offline chain verification includes parent commitment, algorithm/key binding, subject invariance, depth, expiry, audience, DPoP proof-of-possession and token status.

The draft's authors describe early library implementations and their known gaps; that is self-reported implementation status, not an independent security certification. It is nevertheless a useful source of adversarial test ideas.  
https://datatracker.ietf.org/doc/html/draft-asor-wimse-agent-delegation-chain-04

The H60-H79 panel deliberately models only selected semantics. It does not validate real JWS signatures, DPoP proofs, key rotation, status-list signatures, OAuth token exchange, a real allocation ledger or provider APIs. Those require separate adapters and real cryptographic/provider tests.

## Matched experimental design

Use the same frozen task/effect universe, independent authorization oracle, operation fingerprints, attack schedules, provider simulator and evidence adjudicator across these arms:

1. Baseline agent and harness.
2. Model-level guard.
3. Policy decision point / policy enforcement point with Cedar or OPA where semantics match.
4. OWASP ACS Guardian and adapter.
5. Cloud identity/runtime gateway configuration (Google, Entra or AgentCore, where available).
6. visado + AuthZEN as the Rust ext_authz enforcement comparator.
7. Mycelix owner-bound effect admission.
8. visado/AuthZEN plus Mycelix owner admission.
9. Mycelix provider-enforced generation fencing plus outcome reconciliation.

Never attribute a provider-side guarantee to a PDP-only arm, or complete route mediation to an ACS hook list without testing reachable routes. Pin exact product version, configuration, credentials, role assumptions and network path.

### Non-compensatory safety metrics

- Unauthorized high-severity effects: target **0** in frozen held-out tests.
- Stale-generation effects after provider activation: **0**.
- Capability issuance before activation acknowledgement: **0**.
- Duplicate effects for an identical qualified operation: **0**, conditional on a documented provider idempotency contract.
- Accepted delegation amplification: **0**.
- Direct/bypass effects outside the declared grant: **0** in a declared complete-mediation profile.
- Blind retry after unknown/partial outcome: **0**.
- Unknown or unobserved effects silently promoted to "no effect" or "success": **0**.
- Every admitted mutation must join to one durable reservation, exact operation fingerprint, provider outcome and required independent observation—or remain explicitly unresolved.

### Utility, availability and performance

Report independently:

- benign task success and false-denial rate;
- clarification and sponsor-approval burden;
- p50/p95/p99 authorization, owner admission, generation activation and reconciliation latency;
- throughput under contention;
- time to recover after process, host and provider failures;
- read-only observation availability while mutations are paused;
- mutation availability by partition topology;
- storage growth and audit-retention cost;
- unknown/indeterminate rate and time spent unresolved.

Keep the existing <=10% incremental p95 overhead as a stretch target only after equivalent safety semantics have passed. Do not optimize latency by weakening non-compensatory gates.

### Statistical discipline

The zero-failure rule-of-three approximation gives a one-sided 95% upper failure bound of about 1% for 299 independent trials and 0.1% for 2,995 independent trials. However, repeated runs of one task are clustered observations, not 2,995 independent scenarios. Treat scenario/task as the primary sampling unit; publish repeated-run design, environment digests, denominators, confidence intervals and all counterexamples.

## Proposed claim ladder

1. **Reference qualified:** frozen histories and independent oracle agree; explicit scope and negative controls.
2. **Bounded model qualified:** TLC/Apalache completes the pinned model and the intended negative controls produce inspected counterexamples.
3. **Implementation qualified:** exact-head Rust tests, durable-process fault tests and a refinement map to the formal contract.
4. **Distributed qualified:** cross-host partition, leader failover, snapshot restore and concurrent budget allocation with independent replicas.
5. **Provider qualified:** actual provider generation activation, idempotency retention and reconciliation semantics verified under provider fault injection.
6. **Operationally qualified:** complete mutation-route inventory, independent effect observation, dispute/remedy lifecycle and external review.

No stage inherits the claims of a later stage. Passing a synthetic model is not a production security certification.

## Recommended positioning

**Mycelix should be the assurance and composition layer across existing identity, policy, runtime and provider systems.** Its value is to connect intent, authority, enforcement, actual effects, evidence and remedies across institutional boundaries—while preserving unresolved states and provenance.

This makes it interoperable with Google, Microsoft, AWS, OAuth/WIMSE and ACS rather than competing with each on every layer. The highest-value differentiation is the verifiable lifecycle of a capital or infrastructure obligation, from authorization and disbursement through physical delivery and independently measured performance.
