# Care-Match Ranking: Advisory Semantics v0.2

**Status:** implementation proposal / draft PR  
**Scope:** `mycelix-commons/zomes/care-matching`  
**Related issue:** [#6986](https://github.com/Luminous-Dynamics/mycelix/issues/6986)  
**Related architecture:** [AgeWell proposal](https://github.com/Luminous-Dynamics/mycelix-health/pull/382)

## 1. What the score means

The score is a **shortlisting heuristic only**. It orders candidate offers using a small number of weak compatibility signals. It is not a probability, risk score, clinical assessment, provider rating, eligibility decision, safeguarding check, or authorization to deliver care.

A suggested match remains non-binding. Neither the score nor a provider/requester acceptance action establishes permission to access resident health information or perform a service. Consent, role scope, verified credentials, safeguarding requirements and service-specific eligibility belong at an authoritative policy boundary, immediately before the relevant disclosure or service action.

## 2. What the current inputs actually measure

| Serialized field | Current operational meaning | What it does not prove |
|---|---|---|
| `skill_alignment` | Exact service-category equality, multiplied by available-hours coverage | Competence, training, licensure, safeguarding, or task-specific ability |
| `proximity_score` | Case-insensitive exact/substring comparison of free-text location labels | Distance, travel time, accessible route, geographic proximity, or safe transport |
| `schedule_compatibility` | Case-insensitive substring heuristic over free-text availability labels | Shared calendar availability, a confirmed booking, timezone correctness, or a service commitment |
| `trust_score` | Legacy v1 serialization placeholder fixed at 0.5 | Nothing; it is not assessed and is not evidence |

The name `skill_alignment` is retained for serialized compatibility. The present calculation is category alignment, not a credential or skill-matching engine. UI and downstream consumers must describe these fields accurately and must not display the legacy `trust_score` numeric value as a positive, negative, or verified assessment. Render it as **not assessed**.

## 3. Ranking calculation

The former weights were 0.35 for category/available-hours, 0.25 for textual location, 0.20 for textual schedule, and 0.20 for an unassessed fixed trust placeholder. The trust term is removed. The remaining weights are normalized while preserving their former relative ratios:

- Category/hours proxy: 0.4375
- Textual location proxy: 0.3125
- Textual schedule proxy: 0.25
- Trust/credential evidence: excluded

The suggestion cutoff is changed from 0.30 to 0.25. This preserves the former inclusion boundary under the fixed 0.5 placeholder: `old_score = 0.8 × new_score + 0.1`. This is a compatibility transformation, **not** empirical calibration. The weights and cutoff remain unvalidated heuristics and must not be presented as SOTA or as measured care quality.

The serialized v1 `MatchFactors` shape is deliberately unchanged. Holochain records are durable shared data; changing a required numeric field to an option, enum or absent value without a versioned migration could break readers of existing records. A future `CareMatchV2` should use a versioned typed credential assessment rather than extending the meaning of the v1 float.

## 4. Required safety and product behavior

1. Show “suggested” or “possible fit,” never “approved,” “safe,” “qualified,” or “best caregiver.”
2. Make the score explainable by input and limitation; permit no-match, resident choice, correction, decline and human override.
3. Do not send resident health data to a candidate provider until the specific disclosure is authorized.
4. Treat credential states distinctly: missing, unverified, verified, expired, revoked, stale, mismatched scope, and source unavailable. “Unknown” is not “verified.”
5. Check eligibility and current revocation status at the point of service acceptance/execution. A cached suggestion is not an offline authorization.
6. Keep hard constraints (required role, task scope, valid credential, consent, availability) separate from soft preferences (language, location, schedule, continuity, resident preference).
7. Avoid inferring precise location from free text. Use explicit user-approved geographic inputs and accessible-route data only where needed and permitted.

## 5. Next technical increment

A versioned credential assessment should bind an evidence reference or digest to issuer, subject, credential type, task scope, jurisdiction, verification method, issue time, expiry, revocation status and policy version. Service eligibility should be a separate decision from ranking. It should fail closed on unavailable, stale, revoked, expired or scope-mismatched evidence where the task requires the credential.

Replace string heuristics with typed service categories, structured time intervals and privacy-preserving distance/accessibility features. Keep the explanation vector visible; do not collapse dissimilar concepts into an opaque universal “trust” score.

## 6. Evaluation plan

Do not benchmark only on a single top-k ranking metric. Use adjudicated synthetic and consented real-world cases, with a documented denominator and subgroup breakdown.

| Track | Measures | Release target (proposed, not achieved) |
|---|---|---|
| Ranking usefulness | Precision@k, Recall@k, NDCG@k, resident-rated usefulness, no-match quality | Report against current heuristic and human-curated baseline; no universal numeric target until label quality and task are fixed |
| Eligibility | Unauthorized task/disclosure attempts, stale/revoked credential acceptance | 0 successful unauthorized actions in at least 10,000 deterministic adversarial cases |
| Consent and agency | Consent validity, revocation propagation, resident choice, decline/withdrawal honored, override rate | 100% of tested revocations and refusals honored; no penalty for declining |
| Credential correctness | Missing, expired, revoked, stale, wrong scope, wrong jurisdiction, issuer unavailable, forged evidence | 0 invalid states treated as verified in the test suite |
| Fair access | Candidate exposure, opportunity distribution, false exclusion, service availability by geography/language/disability/income proxy where lawful and ethical | Publish denominators, uncertainty intervals and subgroup disparities; do not hide unequal service supply behind ranking scores |
| Operations | Time to fill, time to first suitable offer, cancellations, continuity, repair/referral completion | Compare with usual workflow and report all eligible requests, including unfilled requests |
| Reliability | p50/p95 latency, partial/offline operation, stale data, deterministic replay, audit completeness | No high-risk action while authority or required evidence is unavailable |

## 7. Interpretation

The implementation removes the unassessed trust placeholder from the ranking while retaining the v1 serialized field for compatibility. It does **not** make current matching suitable for eldercare placement, prove fairness, validate the scoring weights, or establish provider credentials. Real geographic routing, credential-aware eligibility, resident preference modeling, FHIR integration and field evaluation remain follow-on work.
