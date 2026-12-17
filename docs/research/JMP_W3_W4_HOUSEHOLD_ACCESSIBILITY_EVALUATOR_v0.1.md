# JMP W3/W4 household accessibility and collection-burden evaluator v0.1

**Status:** Research survey-summary method; not official JMP software, a national statistical release, complete SDG 6.1.1 estimate or legal compliance result.  
**Code:** `research/lise-w3-measurement-admission/src/global_household_accessibility.py`  
**Tests:** `research/lise-w3-measurement-admission/tests/test_global_household_accessibility.py`

## 1. Source questions and skip paths

The WHO/UNICEF JMP 2018 household core questionnaire, printed page 10 (PDF page 9), defines:

**W3 — Location of drinking-water source**

Question: “Where is that water collected from?”
- In own dwelling (code 1)
- In own yard/plot (code 2)
- Elsewhere (code 3)

**W4 — Time to collect drinking water**

Question: “How long does it take to go there, get water, and come back?”
- Members do not collect (code 000)
- Number of minutes
- Don't know (code 998)

The note requires the total time for a single round trip, including queuing. W3 and W4 can be skipped for W1/W2 piped on-premises source codes 11 and 12. The W1/W2 table also distinguishes W3-then-W4-if-elsewhere, W4-only and skip-to-W5 source paths.

| W1/W2 code | Source | Instrument path |
|---|---|---|
| 11, 12 | Piped into dwelling / compound-yard-plot | Skip W3 and W4; on-premises by source-category definition |
| W1 13, 14 | Piped to neighbour / public tap or standpipe | Ask W4 only; W3 is skipped |
| W1 21, 31, 32, 41, 42, 51, 96 | Borehole, wells, springs, rainwater, other | Ask W3; ask W4 only if W3=ELSEWHERE |
| W1 61, 62, 72, 91 | Tanker, cart, kiosk, surface water | Ask W4 only; W3 is not asked |
| W1 81, 82 | Bottled/sachet water | Route to W2 (secondary source for other household uses); do not assign W3/W4 or premises to the W1 packaged source |
| W2 13, 14, 21, 31, 32, 41, 42, 51, 96 | Neighbour pipe, standpipe, borehole, wells, springs, rainwater, other | Ask W3; ask W4 only if W3=ELSEWHERE |
| W2 61, 62, 72, 91 | Tanker, cart, kiosk, surface water | Ask W4 only; W3 is not asked |
| W2 81, 82 | Bottled/sachet water | Skip W3 and W4 to W5 |
| W1/W2 11, 12 | Piped into dwelling / own yard/plot | Skip W3 and W4; on-premises by the precise source category, within that question's scope |

The exact source-code paths are keyed by **both questionnaire question and source code** in `global/jmp_w3_w4_accessibility_mapping_v0.1.json`. They are not inferred by the evaluator from a service-modality label. W1 describes the main drinking-water source; W2 describes the secondary source used for other household purposes. A W2 result must never be substituted for W1 drinking-water accessibility.

## 2. Accessibility is not source classification

The evaluator separates:
1. **Source class:** JMP improved/unimproved/surface-water classification, bound to the W1/W2 crosswalk.
2. **Source-category on-premises status:** codes 11/12 designate piped into dwelling or own yard/plot.
3. **Reported W3 location:** dwelling, yard/plot or elsewhere for source paths where W3 is asked.
4. **W3/W4 skipped:** a distinct state where the instrument does not establish household premises status through these questions.

A public standpipe can be an improved source while being off-premises. A W4-only path (such as tanker/cart/kiosk/surface-water) and a W5-only path (bottled/sachet) are **NOT_ESTABLISHED_BY_W3**, not automatically off-premises. For delivered water, evidence that the delivery point was actually the household's dwelling/plot would need a separate, explicit instrument or verified record.

### Conservative on-premises bounds

For the declared household population denominator:
- **Known on-premises:** source categories 11/12 plus valid W3 dwelling/yard responses.
- **Known off-premises:** valid W3 ELSEWHERE responses.
- **Unknown W3:** the W3-eligible household has no valid W3 response.
- **Not established by skip:** source types for which W3 is not asked.

The evaluator reports:
[
	ext{lower bound}=rac{	ext{known on-premises weight}}{	ext{total population weight}}
]

[
	ext{upper bound}=rac{	ext{known on-premises weight}+	ext{unknown W3 weight}+	ext{not-established-by-skip weight}}{	ext{total population weight}}
]

These are conservative classification bounds from the declared frame, not an official JMP estimate. The denominator and all unresolved components remain visible.

## 3. W4 collection time semantics

W4 is the total duration for one round trip to collect drinking water, including queueing. It is not:
- one-way travel time;
- hours of piped supply per day (XW7);
- reported days unavailable (XW8);
- household sufficiency (core W5);
- telemetry or an event-level outage log.

The mapping profile defines a three-digit numeric field:
- `MEMBERS_DO_NOT_COLLECT`: code 000, categorical; never recoded to 0 minutes.
- `DONT_KNOW`: code 998, unknown; never recoded to 998 minutes.
- `MINUTES`: positive numeric duration in minutes; the v0.1 profile accepts 1–999.
- `NO_RESPONSE`: W4 was eligible but no valid answer was recorded.

The numeric lower and upper mean bounds use only the W4-eligible numeric/don't-know/no-response population; “members do not collect” is separately reported and excluded from numeric minutes. For unknown numeric time, the lower bound treats it as 0 and the upper bound uses the maximum encoded minute value. The bounds are missing-response bounds, not confidence intervals. The numeric maximum and any national extension must be versioned in the instrument profile.

## 4. Input contract and bindings

Every expected household binds:
- household ID, W1/W2 source question and two-digit source code;
- source classification under a separate versioned JMP source crosswalk;
- final household weight × de jure size, or direct population weight;
- survey-round ID, assessment cutoff and roster-completeness declaration.

Every response binds:
- response ID, household ID, survey-round ID and interview timestamp;
- optional W3 location;
- W4 category and, only for MINUTES, W4 numeric value.

The run binds three exact profile IDs/digests:
- survey-design profile;
- source-classification crosswalk;
- W3/W4 source-skip mapping profile.

The repository validator checks the committed synthetic example against the exact profile bytes, including W1/W2 source classification and the matching survey-round ID. The evaluator validates digest syntax and mapping shape; upstream registry/profile resolution must verify authoritative bytes and applicability before the result is used as an authoritative claim.

## 5. Denominators and missingness

- W3 denominator includes only source paths where W3 is asked. Instrument-skip paths are shown separately.
- W4 denominator includes W4-only paths and W3=ELSEWHERE paths. W3=DWELLING/YARD skips W4; missing W3 leaves W4 eligibility unknown.
- Missing W3 when eligible becomes NO_RESPONSE, not a guessed location.
- Missing W4 when eligible becomes NO_RESPONSE, not zero minutes.
- A valid source/question skip is not a missing response and is excluded from the W3/W4 missing-response list. It remains separately counted in the instrument-skip and scope outputs.
- W1 packaged-water codes route to W2. The W1 W3/W4 result reports that a secondary W2 source record is required; any later W2 result is a separate secondary-use scope, never a substitute for the W1 drinking-water source.
- W4 members-do-not-collect, don't-know and no-response remain distinct.
- W3/W4 responses for a source path where the instrument skips the question block the package.
- Duplicate/out-of-frame households, duplicate response IDs, mismatched survey round, malformed times, invalid source codes and invalid profile bindings block.
- Future interviews are ignored at the as-of cutoff; the household remains in the expected roster as a missing response.

## 6. Benchmark controls

The synthetic test module covers:
- all W1 and W2 source skip paths, including divergent W1/W2 handling for codes 13/14 and W1 packaged-to-W2 routing;
- source-category on-premises vs W3-reported on-premises and W3 elsewhere;
- no-response W3 and unknown W4 eligibility;
- instrument-skip violations;
- W4-only and W5-only paths;
- members-do-not-collect and don't-know sentinels;
- valid 1..999 minute values and malformed/sentinel numbers;
- round-trip units including queuing;
- survey weights, direct population weights and incomplete rosters;
- duplicate/out-of-frame respondents and exact survey profile binding;
- conservative on-premises lower/upper population bounds.

Proposed benchmark gates:
- 100% rejection of frozen skip-pattern and wrong-unit controls;
- zero false on-premises claims when W3 is missing or skipped;
- exact weighted-table reproducibility;
- separate W3 and W4 denominators, unknown weights and instrument-skip counts always reported;
- no full SDG 6.1.1 claim from W3/W4 alone.

These are proposed research gates, not achieved results.

## 7. Claim ceiling

This method reports household W3 source location and W4 collection time only. It does not establish:
- water safety/quality, quantity sufficiency, affordability or acceptability;
- who collects water, their gender, age or disability, or whether the route is safe;
- the entire JMP safely-managed service indicator or national population estimate;
- a legal minimum or service-provider compliance result;
- design-based variance or confidence interval;
- physical truth independent of the survey source.

Collection time is one dimension of accessibility burden, not a complete household cost or human-rights evaluation.

## References

- WHO/UNICEF JMP, *Core questions on drinking water, sanitation and hygiene for household surveys: 2018 update*, W1/W2 skip paths, W3 and W4, printed page 10 (PDF page 9): https://data.unicef.org/wp-content/uploads/2020/04/JMP-2018-core-questions-for-household-surveys-1.pdf
- JMP core questions and expanded household survey methods: https://washdata.org/topics/methods/core-questions
- JMP estimation methods: https://washdata.org/topics/methods/estimation-methods
