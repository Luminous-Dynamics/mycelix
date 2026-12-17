# Global service-availability evaluator v0.1

**Status:** Research reference evaluator; synthetic tests only until executed and independently reviewed.  
**Purpose:** Measure observed service availability over predeclared service windows without inventing universal legal thresholds.  
**Code:** `research/lise-w3-measurement-admission/src/global_service_availability.py`  
**Tests:** `research/lise-w3-measurement-admission/tests/test_global_service_availability.py`

## 1. Why this evaluator exists

Global service monitoring mixes several distinct propositions:
- Household-reported ability to obtain sufficient quantities when needed.
- Whether a utility's network was pressurised or supplied during a period.
- Whether a particular connection, communal point or source actually delivered water during expected service hours.
- Whether water was safe, acceptable and affordable.

These are related but not interchangeable.

WHO/UNICEF JMP defines safely managed drinking water using an improved source that is on premises, available when needed and free from faecal and priority chemical contamination. For the availability criterion, JMP describes households as being able to access sufficient quantities when needed and uses household survey/census responses, complemented by administrative information. This evaluator is **not** an implementation of the complete JMP indicator and does not replace the household-reported sufficiency measure.

The evaluator implements a narrower, operational measurement: **qualified available time inside declared expected-service windows at one explicitly named service boundary and modality**.

This distinction is deliberate. The hours during which a distribution network is supplied do not establish that a particular connection or shared water point delivered water. Nor does a connection-level signal prove safe water at point of use.

## 2. Input contract

### Expected service-unit roster

The expected roster is supplied separately from observed rows:
- `expected_service_unit_ids` — predeclared list of service units (for example, household connections, households, shared water points or sources).
- `roster_complete` — caller assertion that the independent roster is complete for the declared geography and period.

The evaluator rejects duplicate or invalid IDs and will not issue a threshold pass if the roster is incomplete. It does not authenticate the roster source or independently prove completeness; that belongs to the source/registry qualification layer.

### Expected windows

Every window binds:
- `service_unit_id`;
- stable `window_id`;
- timezone-aware `starts_at` and `ends_at`;
- `service_modality`;
- `service_boundary`.

Windows define when service was expected. Time outside those windows is not treated as outage time. Overlapping expected windows for the same unit are blocked because they would double-count the denominator.

The expectation schedule must be sourced from the applicable jurisdiction rule, service contract, provider schedule, study protocol or community agreement. The evaluator does not decide which of these is legally controlling. The caller's declared modality/boundary must match every window and observation.

### Observations

Every observation binds:
- unique `observation_id`;
- service unit and expected window;
- valid-time interval (`starts_at`, `ends_at`);
- observation/recording time (`observed_at`);
- `service_modality` and `service_boundary`;
- state `AVAILABLE`, `UNAVAILABLE` or `UNKNOWN`;
- quality flag.

Only `quality=VALID` can contribute to known available/unavailable time. Unqualified or explicit UNKNOWN intervals remain unknown. A row without a joinable identity, a row referring to an unknown window, duplicate observation IDs, conflicting overlapping intervals or modality/boundary mismatch blocks the result.

## 3. Time and missingness semantics

Let (W_i=[s_i,e_i)) be a declared expected-service window, (c) the evaluation cutoff and (E_i=[s_i,min(e_i,c))) its elapsed portion.

Only windows with (s_i<c) contribute to the historical denominator. Future windows are excluded. Observations recorded after (c) are ignored even if their valid-time interval refers to the past. An interval crossing the cutoff is clipped to the elapsed portion.

For elapsed expected time (D):
- (A): qualified AVAILABLE seconds;
- (U): qualified UNAVAILABLE seconds;
- (M): unknown seconds, including missing interval coverage and unqualified/UNKNOWN observations.

[
D=A+U+M
]

Qualified coverage:

[
C=rac{A+U}{D}
]

Conservative lower and upper availability bounds:

[
L=rac{A}{D}, qquad H=rac{A+M}{D}
]

Known UNAVAILABLE time is not hidden inside uncertainty. Missing time is not credited as available, but is also not automatically declared an outage. This gives a transparent interval rather than a falsely precise point estimate.

Any overlapping observation intervals are blocked, even where their states agree. Resolving contradictory sources requires an explicit reconciliation policy and provenance/independence assessment, not arbitrary last-write-wins behavior.

## 4. Aggregation is explicit, never silently chosen

The evaluator reports three views:
1. **Cohort time-weighted:** total AVAILABLE time divided by total elapsed expected time.
2. **Equal service-unit mean:** unweighted mean of per-unit availability bounds.
3. **Worst service-unit lower bound:** minimum conservative lower bound across units.

A jurisdictional threshold, if supplied, must bind:
- profile ID;
- SHA-256 profile digest;
- stable rule ID;
- minimum fraction;
- aggregation mode: `COHORT_TIME_WEIGHTED`, `EQUAL_SERVICE_UNIT_MEAN` or `EACH_SERVICE_UNIT`.

The evaluator does not choose a universal threshold or aggregation mode. A numeric threshold without an exact local profile/rule binding is rejected. The digest is syntax-checked here; the upstream registry resolver must verify it against authoritative profile bytes and applicability predicates.

A lower bound at or above the bound threshold can yield `PASS_LOWER_BOUND). An upper bound strictly below it can yield `FAIL). Overlapping bounds, incomplete observation or uncertain service yield `INDETERMINATE). Invalid data or ambiguous time coverage yield `BLOCKED`. Without a supplied local rule, the evaluator returns `MEASURED_NOT_EVALUATED`, never PASS.

## 5. Claim ceiling and non-equivalence

This evaluator can support a scoped statement about observed availability at one declared boundary and modality over elapsed expected-service windows.

It does **not** prove:
- water quantity was sufficient for household need;
- water met drinking-water quality standards;
- a water point was physically accessible, safe to approach or affordable;
- household collection/queue burden;
- actual JMP safely-managed status;
- national legal applicability or compliance;
- source identity, calibration authenticity, source independence or physical truth;
- service availability outside the declared expected windows;
- outage cause, diagnosis, repair or restoration.

Do not substitute:
- network pressure for household-connection delivery;
- connection availability for water at point of use;
- point availability for shared-source access and queue conditions;
- scheduled supply hours for household-reported sufficient quantity;
- an interval availability ratio for water quality or sufficiency.

For shared points, collection time, queueing, distance, opening hours, throughput, quantity and quality must be evaluated separately. For household survey evidence, use a separate method aligned to JMP's household questions and sampling/weighting methodology.

## 6. Frozen synthetic test plan

The accompanying unittest module defines 25 cases covering:
- positive full-window availability;
- local threshold failure;
- unknown gaps and conservative bounds;
- unqualified observations;
- observation-time cutoff, future valid-time forecasts and valid-time clipping;
- future schedule windows;
- missing service-unit schedules;
- incomplete rosters;
- unjoinable/non-object/unknown-window observations;
- duplicate IDs and overlapping intervals;
- modality/boundary mutation and expected-window overlap;
- malformed expected IDs and boolean thresholds;
- worst-unit threshold detection;
- differences between time-weighted and equal-unit aggregation;
- metamorphic controls for adjacent interval splitting, observation-order permutation and unknown-to-available monotonicity.

The JSON input contract and a worked example are in `research/lise-w3-measurement-admission/global/schemas/scheduled_window_availability_input_v0.1.schema.json` and `global/examples/scheduled_window_availability_input_example_v0.1.json`. The repository bundle validator is wired to validate both.

These are synthetic regression tests, not field validation. A separate independent oracle and property-based/metamorphic test tranche should follow before this is treated as a stable assurance component.

## 7. Research frontier and next benchmarks

Do not maximise only the number of "available" intervals. The benchmark should measure:
- precision and recall of interval-state classification at a predeclared false-alert budget;
- event-level outage recall, false alarms per 1,000 service-unit-days and detection lead time;
- p50/p95/p99 outage duration and restoration time;
- time coverage and population-roster coverage separately;
- calibration of lower/upper availability bounds and subgroup coverage;
- network-to-connection-to-household divergence;
- resilience under missing sensors, power/network outage, clock drift and source handover;
- abstention/unknown rates and false-green rate;
- cost per additional service failure detected and per independently verified restoration.

Required holdouts: provider, geography, service modality, season, topology and time-forward. Randomly splitting adjacent telemetry intervals from the same asset is insufficient.

## 8. Integration

- Global LISE core defines common service vocabulary, time/denominator semantics and claim ceilings.
- Jurisdictional profiles supply applicable legal/contract/community expectation schedules and thresholds.
- Existing Mycelix source/evidence/bitemporal owners qualify the evidence and its dependencies.
- Symtropy owns hydraulic and diagnostic modeling, sensor observability, active sensing and engineering event datasets.
- The availability evaluator contributes an outcome measurement only; it is not a second telemetry store, detector, hydraulic solver or authority engine.

## References

- WHO/UNICEF JMP, drinking-water methods and the safely managed service definition: https://washdata.org/topics/methods
- UNICEF, drinking-water definitions and "available when needed" criterion: https://data.unicef.org/topic/water-and-sanitation/drinking-water/
- WHO, Guidelines for drinking-water quality, fourth edition with first, second and third addenda (17 June 2026): https://www.who.int/publications/i/item/9789240121225
- WHO, Guidelines for drinking-water quality: small water supplies (15 February 2024): https://www.who.int/publications/i/item/9789240088740
- IBNET, published continuity KPI definition: https://newibnet.org/sites/default/files/2023-10/1.%20Dashboard%20Definitions-%20All.pdf
