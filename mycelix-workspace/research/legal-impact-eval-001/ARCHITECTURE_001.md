# Legal change impact and outcome evaluation — architecture v0.1

## Evidence chain

source → reviewed interpretation → jurisdiction obligation → implementation scenario → domain model → forecast → authorized action → independent observation → ex-post evaluation

Each segment has a distinct owner, revision, digest, uncertainty and claim ceiling. The profile owns only the cross-owner scenario contract and qualification cases.

## Claim classes

- Normative/legal: what a reviewed legal-source and obligation owner says applies.
- Descriptive: what the population/system experienced.
- Predictive: what a qualified domain model forecasts under declared assumptions.
- Causal: what an identified design supports about intervention effects.
- Operational: what an institution is authorized and able to execute.

None may be promoted into another class. Domain models in this profile may produce descriptive or predictive scenario outputs. Normative and operational conclusions are rejected: the model cannot decide what law requires or authorize an institution to act. A forecast is not an observed outcome. Before/after movement is not automatically causal. A model output cannot create legal applicability or execution authority.

## Existing owners

- #7076/#7080 legal source identity, interpretation and valid-time/known-time handoff.
- #6998 water statutory obligations; #7017/#7018 global service semantics and local overlays.
- #6942 development-evaluation assurance.
- #7054 strategic evidence production and observability.
- #6783 historical decision replay.
- #6219/#6140 evidence invalidation, provenance and coverage.
- Symtropy #4963 domain-specific hydraulic/sensor models.

No second legal interpreter, temporal database, simulator, outcome ledger or causal inference platform is created. All fixture owner receipts are synthetic placeholders and do not claim actual owner integrations.

## Admission and status semantics

Current-obligation scenarios require a human-reviewed or authority-confirmed interpretation, OFFICIAL source status, APPLIES from the legal owner, exact owner-native obligation binding and matching jurisdiction. Hypothetical scenarios must use NOT_CLAIMED and remain hypothetical. A not-applicable current-law scenario is rejected.

Stale/mismatched/missing owner bindings, source/jurisdiction mismatches, population-scope mismatches, hindsight leakage, malformed forecast intervals and unsupported CAUSAL labels are rejected. Model out-of-scope or incomplete evidence coverage is INDETERMINATE. Unreviewed legal basis, model revision needing requalification or provider self-report requires REVIEW_REQUIRED.

Causal claims additionally require an estimand, identification strategy reference, pretrend PASS, and independent outcome receipt. This profile validates only the declaration; it does not validate the causal design itself.

## Non-compensatory constraints

Rights review, safety floor, minimum service floor and worst-decile outcome are reported separately. A scenario can be admissible for simulation while exposing a floor breach. That breach must never be converted into a positive recommendation because another metric improved.

## Benchmark method

Use matched baseline/current/alternative scenarios, owner-model controls and static/cost-benefit controls under the same inputs, horizon and compute budget. Hold out jurisdictions, service modalities, model revisions, policy-change families and time periods. Track forecast calibration, interval coverage, subgroup/tail error, and independently observed outcomes.

## Claim ceiling

PASS qualifies only the synthetic scenario composition. It does not establish legal advice, applicability, compliance, causal effect, engineering safety, public-service improvement or permission to intervene.
