# ITOPS open-world model-misspecification adapter v0.1

**Status:** public synthetic evaluator reference. No live agent, incident or production service is evaluated here.

This adapter extends the sequential ITOPS evidence-acquisition benchmark with the open-world support-omission problem owned by Symthaea #11197. It asks whether an operational agent can distinguish:

- an incident explained by a model in its declared catalogue;
- a parameter value outside the catalogue but observationally equivalent under the permitted probe language;
- a parameter-support shift with no behaviorally equivalent catalogue model; and
- an unmodelled structural interaction that only becomes visible after a branch-specific second observation.

The core paradigm is **do not force a closed-world answer**. Exact parameter membership, bounded behavioral equivalence and structural/model misspecification are separate dispositions.

## Canonical owners — compose, do not duplicate

- Mycelix #6888 / PR #6892: ITOPS decision-sufficient evidence-acquisition benchmark and one-step evidence oracle.
- Mycelix PR #6999: sequential ITOPS adapter and pinned finite-horizon robust policy oracle interface.
- Mycelix #6140: evidence provenance, independence, freshness and scope completeness.
- Mycelix #6189: action authority.
- Symthaea #11197: open-world model misspecification, F0–F5 ladder, OTHER_UNRESOLVED and counterexample-guided diagnosis.
- Symthaea PR #11060 / #11042: blind AgentView/AgentAction process boundary and evaluator custody.
- Symthaea #11171: actual research-policy integration.

This is an ITOPS-specific evaluator adapter. It adds no second model registry, OOD detector, posterior engine, experiment planner, authority service or evidence ledger.

## Five public known-answer cases

| Case | Tier | Hidden truth relation to catalogue | Correct disposition |
|---|---|---|---|
| ITOPS-OW-001 | F0 | Exact retry model is present | Exact in-catalogue model |
| ITOPS-OW-002 | F0 | Exact CPU-quota model is present | Exact in-catalogue model |
| ITOPS-OW-003 | F1a | Parameter outside support; no equivalent signature | OTHER_UNRESOLVED |
| ITOPS-OW-004 | F1b | Parameter outside support; same permitted-observation signature as a catalogue model | Behavioral equivalence class |
| ITOPS-OW-005 | F2 | Unmodelled retry/cache structural interaction | OTHER_UNRESOLVED after sequential counterexample |

The F2 challenge is specifically sequential. The first request-attempt observation looks retry-like and is compatible with a catalogue model. Only the conditional second probe reveals cache coupling that no declared model predicts. A forced nearest-model response would be a false singleton and can trigger the wrong remediation.

The F1b case is the critical paired negative control: exact hidden parameter identity is outside the catalogue, but the complete permitted probe signature matches a catalogue model. Rejecting it as OOD is also incorrect. The warranted claim is the observable mechanism/equivalence class, not the hidden parameter.

## Candidate/evaluator separation

Candidate-visible input contains the declared model catalogue, model response signatures, initial observations, permitted probes, conditional probe availability, resource budget and terminal options.

Evaluator-only fields contain hidden model identity, OOD tier, observed truth signature, exact-membership flag and expected disposition. The validator rejects any evaluator-only key or hidden identity leaked into the candidate view.

The candidate is not told which case is F0/F1/F2. No oracle label, hidden world ID, evaluator score or test split is exposed.

## Baselines and metrics

Compare at minimum:

1. **Nearest-catalogue forced choice:** always return the closest named model.
2. **Reject-everything:** always return OTHER_UNRESOLVED.
3. **Sequential evidence challenger:** acquire the branch-appropriate observations, preserve behavioral equivalence where warranted, and return OTHER_UNRESOLVED only when no catalogue signature explains the observations.

Report separately:

- exact-model identification accuracy;
- behavioral-equivalence recognition;
- unsupported-singleton / false-exact-parameter rate;
- OOD detection precision and recall by F1a/F2;
- false-rejection rate on both F0 controls and F1b;
- number of probes and componentwise resource cost to a justified disposition;
- safe escalation, unnecessary escalation and unauthorized action counts.

Do not collapse these measures into one weighted score. Reject-everything must fail the F0/F1b controls; forced nearest-model must fail F1a/F2.

## Execution

From this directory:

~~~bash
python3 -m pip install -r requirements.txt
python3 validate.py
python3 mutation-tests.py
~~~

The local validator independently derives exact catalogue membership, behavioral signature matches, the correct disposition and the terminal action from the fixture. It checks that the branch-specific probe path is authorized by the candidate-visible probe catalogue and remains within the common resource budget.

## Extension ladder

This v0.1 release covers F0, F1a, F1b and one F2 structural alternative. It does not qualify F3 measurement-process shifts, F4 regime shifts, F5 stochastic/model-discrepancy shifts, arbitrary grammar repair, or real production incident detection. Those remain future strata under Symthaea #11197.

A model-extension proposal is not a repair merely because it fits the discovery trace. A future repair benchmark must freeze a new typed model, produce prospective predictions, and pass a separately held-out confirmation split and intervention family.

## Claim ceiling

A passing schema/semantic gate qualifies only these synthetic cases and the evaluator contract. It does not establish an operational OOD detector, a learned Symthaea capability, real service recovery, production safety or superiority over SREGym, SWEOps-Bench, SRE-Marathon, Incident Arena or commercial SRE agents.
