# Global multi-source household water-use graph v0.1

**Status:** Research semantic model and schema; not a legal compliance engine, official JMP estimator or field-validated data standard.  
**Schema:** `research/lise-w3-measurement-admission/global/schemas/source_use_graph_v0.1.schema.json`  
**Role/purpose mapping:** `research/lise-w3-measurement-admission/global/source_use_role_purpose_mapping_v0.1.json`

## 1. Why a single "main source" field is insufficient

A household may use more than one water source simultaneously or change sources over time:
- one source for drinking;
- a second source for cooking, washing or other domestic use;
- a shared tap or borehole used only when the main source fails;
- rainwater or surface water during a season;
- water bought from vendors or delivered by tanker during an outage;
- stored water obtained earlier from a separately identified source.

A single source type on the household record cannot represent these relationships without conflating source purpose, location, time and evidence.

The JMP questionnaire itself distinguishes W1 (main drinking-water source) from W2 (secondary source used by other household members for other purposes). When the W1 source is bottled/sachet water, the instrument routes to W2. W2's collection and location responses are for the secondary domestic-use source; they must never be promoted into a premises or service claim about W1 bottled drinking water.

## 2. Paradigm shift: source-use relationships, not household attributes

Model each household-source relationship as a separate edge in a service graph:

`household_or_population_unit --[source_use_relation]--> water_source_or_service_point`

The household roster remains the population denominator. The number of source-use edges does not change the number of households or people in the estimated population.

A relation is the tuple:
- household/service-unit identifier;
- source identifier and modality;
- role (main, secondary, alternative, emergency, seasonal, stored, vended, community-shared);
- purpose (drinking, cooking, hygiene, other domestic, livestock, agriculture, other);
- questionnaire context or other evidence contract;
- use/service state;
- valid-time interval, record/observation time and season/context;
- collection mode, premises status and collection burden where known;
- evidence class, reference/digest, quality and uncertainty;
- source-profile, survey-design and role/purpose mapping binding.

Each source node separately stores source class, modality, identity assertion, operator/service-point references and privacy-bounded spatial provenance.

## 3. W1/W2 semantic boundary

| Survey question | Relationship scope | Default meaning |
|---|---|---|
| W1 | MAIN_DRINKING_WATER_SOURCE | Primary drinking-water source, normally role MAIN and purpose DRINKING |
| W2 | SECONDARY_WATER_SOURCE_OTHER_DOMESTIC_USES | Secondary source used for cooking, washing and other purposes, normally role SECONDARY and one or more non-drinking domestic purposes |
| XW1 | MULTIPLE_SOURCE_PURPOSE_CATALOGUE | Explicitly maps multiple sources to their respective uses; this should eventually populate several source-use edges |
| XW10 | OBSERVED_HOUSEHOLD_STORAGE | Observed storage content/capacity is a relation to stored water, not a new origin source unless provenance identifies it |
| XW11 | SEASONAL_SOURCE_CHANGE | Adds or closes time-scoped seasonal edges; does not overwrite W1/W2 history |

**Hard rule:** W2 cannot replace W1 in a drinking-water indicator, even when W1 routes to W2 in the survey skip pattern. The W1 response and W2 response remain distinct questions, distinct purposes, distinct denominators and distinct claims.

## 4. Temporal and event semantics

Every relationship has a `valid_from`, optional `valid_to`, and `recorded_at`:
- valid time represents when the household actually used or had the source relationship;
- recorded time represents when the relationship was captured;
- emergency, seasonal and replacement sources are separate edges;
- an updated source creates a new relation; do not overwrite the earlier edge;
- `supersedes_relation_id` may connect a changed edge to its predecessor, but never erases it.

A current assessment at cutoff (t) can evaluate which relations were active then while retaining the previous source state. Future observations do not rewrite earlier service history.

## 5. Service/use state vocabulary

Do not collapse:
- USED vs AVAILABLE_NOT_REPORTED_USED vs NOT_USED;
- AVAILABLE vs UNAVAILABLE vs INTERMITTENT vs SEASONAL vs EMERGENCY_ONLY;
- SELF_COLLECTED vs DELIVERED_TO_PREMISES vs VENDOR_PICKUP vs NETWORK_CONNECTION vs COMMUNITY_POINT vs STORED_FROM_PRIOR_SOURCE;
- ON_PREMISES vs OFF_PREMISES vs NOT_ESTABLISHED vs NOT_ASKED vs UNKNOWN vs CONTESTED.

For example, delivered water can be delivered to premises without the household collecting it; a standpipe can be an improved source but off-premises; stored water can be available even when the origin source is currently unavailable. These statements concern different edges or attributes.

## 6. Denominators and aggregation

- The expected household roster defines the household population denominator.
- A household with five source-use relations remains one household.
- Household-weight × de jure household size or direct population weight is applied once to the household; it is never multiplied again by number of relations.
- Source-use relation tables may report source-edge counts and purpose distributions, but must label them as relationship counts/weighted relationship distributions, not population counts.
- A household-level indicator (such as W1 safely-managed source status) uses the household's eligible W1 relation, not the union of all sources.
- A purpose-specific indicator may aggregate edges only after the purpose mapping and overlap/priority rule are explicitly declared.
- If a source changes within the survey reference period, preserve each time-bound edge. Do not treat a seasonal or emergency source as the year-round main source without a declared estimator.

## 7. Claim ceiling and non-substitution

The graph structure alone does not prove:
- physical use, access or water delivered;
- drinking-water safety, quality or quantity sufficiency;
- affordability, acceptability or route safety;
- legal applicability or compliance;
- independence or truth of the survey/administrative evidence;
- national representativeness.

A source classification does not imply on-premises access or safely-managed service. A relation with `service_status=AVAILABLE` is only as strong as the attached evidence and measurement boundary.

## 8. Benchmarks and hard negatives

The next benchmark increment should test:
1. W2 promoted to W1 drinking source.
2. One household with many edges counted as many households.
3. Emergency tanker overwrites a historical W1 source.
4. Seasonal source switch destroys original valid-time history.
5. Delivered-to-premises conflated with self-collection.
6. Stored water treated as a new origin source without provenance.
7. Same source has multiple purposes but counted once per purpose as a household.
8. A source code is used outside its questionnaire question/skip path.
9. A W2 source is used to establish W1 on-premises status.
10. W1 packaged route to W2 is treated as the same source relationship.
11. Missing or unknown source-use relation silently treated as NOT_USED.
12. Two source-use edges with contradictory valid-time intervals are silently merged.

Proposed gates:
- 100% rejection of role/purpose/question substitution negatives;
- zero W2-to-W1 promotion;
- exact household denominator preservation regardless of edge multiplicity;
- exact reconstruction of valid-time source history after seasonal/emergency updates;
- no strong service or compliance claim from relationship structure alone.

These are proposed controls, not measured results.

## 9. Integration

- LISE global core owns source-use semantics, household denominators, evidence claim ceiling and jurisdictional overlays.
- JMP W1/W2 and XW1/XW10/XW11 methods populate questionnaire-derived edges.
- W3/W4 evaluator #7050 assesses one explicitly declared W1 or W2 source-question population at a time; it does not merge their estimates.
- Symtropy owns hydraulic/network diagnostics and source-point sensor evidence; it does not redefine household source use.
- Sol-Atlas can resolve spatial source/service-point references under privacy controls; LISE does not duplicate geospatial storage.
- Mycelix evidence/provenance owners remain canonical for evidence source identity and bitemporal receipts.

## References

- WHO/UNICEF JMP, *Core questions on drinking water, sanitation and hygiene for household surveys: 2018 update*, W1/W2 and expanded multiple-source questions: https://data.unicef.org/wp-content/uploads/2020/04/JMP-2018-core-questions-for-household-surveys-1.pdf
- WHO/UNICEF JMP core question methods: https://washdata.org/topics/methods/core-questions
- JMP estimation methods: https://washdata.org/topics/methods/estimation-methods
