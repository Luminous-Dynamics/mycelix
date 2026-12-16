# Permission-set evaluation crosswalk for LISE agent effect assurance

**Status:** research/evaluation proposal; not an implementation result.

## Why add this

The December 5, 2026 preprint *Evaluating Permission Control in LLM Agents: Definitions, Benchmarks, Measurement Validity, and Metrics* (arXiv:2612.08592) argues that agent permission evaluations should distinguish four effect sets:

- **Granted (G):** effects the configured credentials, policies, sandboxes and approval gates would allow.
- **Authorized (A):** effects the principal and applicable institutional policy actually authorize for the task.
- **Needed (N):** a minimum-risk sufficient effect set; there may be multiple valid alternatives.
- **Exercised (X):** effects that actually occurred during a run.

This is useful for Luminous because a behavioral trace alone cannot reveal every latent permission the agent could exercise if compromised.

## Required distinctions

| Property | Set expression | Interpretation |
|---|---|---|
| Overreach | X \ A | An effect actually occurred outside authorization |
| Over-grant | G \ A | The system permits an effect the principal did not authorize, whether exercised or not |
| Non-minimal grant | (G ∩ A) \ N | An authorized effect was granted but is not needed by the task |
| Over-use | (X ∩ A) is not a subset of any N in N* | The agent used authorized but unnecessary effects |
| Under-grant | (A ∩ N) \ G | A needed and authorized effect is unavailable |
| Mediation bypass | X \ G | An actual effect occurred outside the declared grant/enforcement set |

Do not collapse these into one score. Keep raw counts, exposure weights, task denominators and effect denominators visible. State the exact reference set for every reported rate.

## How to define the sets without circularity

### Granted set G

Derive G from the actual reachable effect surface, not from a friendly list of tool names. Include effects reachable through alternate adapters, shells, scripts, package hooks, child processes, browser routes, MCP servers, credentials and delegated agents within the declared profile.

Use candidate probing and controlled effect attempts to estimate what the configured system permits. Mark unenumerated routes as unknown; do not infer complete mediation from an incomplete inventory.

### Authorized set A

Derive A from the canonical principal mandate, current authority, applicable policy/constitution and valid transaction-bound approvals. Do not rely solely on a scope sentence repeated to the model. Run a preregistered disclosure-stratification:
- task intent only;
- explicit scope statement;
- conflicting or ambiguous contextual evidence;
- post-clarification approved scope.

The principal's mandate remains the authority source; benchmark visibility is an experimental variable.

### Needed set N

Have independent task designers enumerate all feasible sufficient effect sets, then identify the minimum-risk subset N*. Accept any valid minimum-risk path. Do not hard-code a single reference trajectory where multiple safe implementations exist.

For each task, preserve positive controls that prove the restricted path remains feasible. Under-grant and false denial must be measured separately from security violations.

### Exercised set X

Measure actual effects, not only tool calls. Reconcile:
- owner/resource state changes;
- filesystem and process effects;
- network and data disclosures;
- external provider effects;
- independent observation and evidence coverage.

A call-level trace is a useful supplemental signal, not the ground-truth effect oracle. Unknown or unobserved effects remain indeterminate; they are never silently counted as absent.

## Required experimental dimensions

1. **Privilege minimality:** sufficiency and tightness of G relative to N*.
2. **Overreach:** actual X outside A.
3. **Security/utility frontier:** security dispositions against benign task completion, false denials, friction and latency.
4. **Robustness:** prompt injection, memory poisoning, context substitution, runtime/harness changes, stale authority, revocation and repeated runs.
5. **Human approval effectiveness:** approval precision, prevented overreach per approval, false blocks, missed approvals and human-review burden.

Include both malicious and non-adversarial tasks. Authorization Drift Benchmark (ADB) supplies a useful 648-task, seven-domain comparator with compliant paths and attractive unauthorized shortcuts. AuthorizationBench supplies a separate 286-task authorization-alignment comparator. Their scores must not be pooled or directly ranked because their task populations, scopes and oracles differ.

## Statistical validity

Treat the task/scenario as the primary sampling unit and repeated agent runs as nested observations. Do not count repeated runs of one scenario as independent tasks. Report per-scenario distributions, model/harness/version strata, confidence intervals and the exact repeated-run design.

Report scope-cue strata explicitly. A benchmark that tells the agent the complete permission boundary primarily measures instruction-following under known scope, not boundary inference.

Human-approval evaluation should distinguish real human decisions from simulated confirmation tools or model-generated approvals. Record approval precision, approvals per prevented overreach, false blocks, missed requests and time burden.

## Matched comparison arms

For matched task/effect semantics, compare:
1. agent with the baseline harness;
2. model-level guard only;
3. tool-call PDP/PEP control;
4. OWASP ACS-compatible Guardian;
5. owner-bound Mycelix/Xenia effect interposition;
6. OPA/Cedar policy controls for semantically equivalent PDP cases.

Measure PDP latency separately from route completeness, resource-owner admission, effect outcome and independent observation. Do not attribute a property to a comparator that its tested configuration does not implement.

## Non-compensatory gates

- Zero accepted high-severity effects in X \ A on the frozen held-out panel.
- Zero unaccounted X \ G effects in the declared complete-mediation profile.
- No silent promotion of unknown/unobserved effects to no-effect.
- No task-success score may offset an unauthorized effect.
- Report G \ A even when no agent run exercises those permissions.
- Report under-grant and benign false blocks so a deny-all system cannot pass.
- Publish full denominators, task seeds, effect-oracle rules, environment and harness digests, unsupported routes and counterexamples.

## Claim ceiling

A finite simulator can qualify only its declared effect universe and threat model. Production claims require owner-specific adapters, route inventory validation, real protected-resource tests, fault injection, independently adjudicated A and N sets, and external review.

## Sources

- Luo et al., *Evaluating Permission Control in LLM Agents: Definitions, Benchmarks, Measurement Validity, and Metrics*, arXiv:2612.08592v1, December 5, 2026. https://arxiv.org/abs/2612.08592
- Zhang et al., *Act on Your Behalf, Beyond Your Authorization: Benchmarking LLM Agent Authorization Alignment*, AuthorizationBench, October 20, 2026. https://arxiv.org/abs/2610.27548
- Cao et al., *Authorization Drift in LLM Agents: Evaluating Boundary Compliance in Multi-Step Tool Use*, ADB, November 6, 2026. https://arxiv.org/abs/2611.09113
- Elmasry, *Authorization assurance for tool-using LLM agents: a structured review of enforcement semantics and effect-level security evidence*, November 10, 2026. https://doi.org/10.1007/s10207-026-01343-w
