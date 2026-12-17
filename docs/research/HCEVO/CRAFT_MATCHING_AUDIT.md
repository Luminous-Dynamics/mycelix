# Craft matching audit plan

**Status:** research issue / audit proposal; no ranking implementation changed  
**Tracking:** [Mycelix issue #6910](https://github.com/Luminous-Dynamics/mycelix/issues/6910)  
**Source:** mycelix-craft/apps/leptos/src/matching.rs on main, inspected 16 December 2026

## Current implementation facts

The client-side matching engine computes:
- Required-skill overlap: intersection of candidate skill strings and required skills divided by required-skill count, weighted up to 0.6. If a job lists no required skills, a fixed 0.3 is assigned.
- Preferred skills: 0.02 per matched skill, capped at 0.2.
- Education: 0.2 when the requirement string matches case-insensitively or the candidate education string is phd; when the job has no education requirement, credential_bonus is set true, also adding 0.2.
- Score is capped at 1.0, filtered by min_score, sorted descending and truncated to limit.
- If a job has vitality_minimum and candidate average vitality is absent, rank_jobs excludes the job.
- Retained JobMatch results include matched required/preferred skills and the education bonus; excluded results do not carry a structured exclusion reason.

These describe code behavior. They do not establish that the model is biased, unfair, valid or predictive of job performance.

## Questions to test

1. What is the score intended to represent: navigation heuristic, requirement overlap, candidate capability, job performance or probability of success? It must not be described more strongly than it is validated.
2. Should a job with no education requirement receive a positive credential bonus, or should absence of a requirement be neutral?
3. Is a fixed 0.3 score for an empty required-skill list meaningful, or does it introduce an arbitrary ordering prior?
4. Does missing/unverified/expired credential evidence get confused with evidence that a criterion is unmet?
5. Does a vitality threshold exclude otherwise interested candidates solely because their profile is incomplete or their credential is not represented in this subsystem?
6. Are skill strings normalized consistently across profile creation, credential import and job postings?
7. Are score thresholds and tie handling visible and controllable by the user?
8. Can a user browse opportunities without score ranking or score-based filtering?

## Evaluation design

- Define the construct and intended use before selecting metrics.
- Create synthetic fixtures for empty, sparse, duplicated, differently-cased and partially evidenced skill profiles; missing/expired/unverified credentials; education required/not required; exact threshold boundaries; equal scores; zero limit; and non-finite min_score.
- Compare current behavior with transparent non-ranked filters and user-controlled sort choices. Do not presume a universal alternative score is better.
- Evaluate exposure and exclusion rates across missingness patterns and, only under independent lawful governance, relevant population groups. Keep evaluation data outside production profiles and do not expose it to employers.
- Do not use hiring outcomes alone as ground truth: prior decisions reflect prior selection systems and unequal access. Triangulate with task-specific evidence, candidate preference, essential role requirements and subsequent work outcomes where valid.
- Use blinded human review; report disagreement, candidate burden, group-level results and calibration where applicable.
- Provide candidate-visible reasons for inclusion/exclusion, correction, appeal and a non-ranked discovery route.

## Non-negotiable boundaries

- HCEVO meaningfulness, social contribution, productivity, worker voice, community contribution and evidence grades are never candidate features, weights, eligibility filters or adverse-decision triggers.
- Missing profile data is not proof that a person lacks a capability.
- Do not add demographic inference, covert telemetry or biometric data to matching.
- Do not call a heuristic score competence, employability, job-performance probability or objective fit without independent construct and outcome validation.
- Preserve current behavior until a reviewed implementation and migration plan are ready, unless a confirmed defect requires a separately scoped fix.

## Release gates

Document the intended construct, validate scoring/threshold semantics, add exact tests, provide explanations and a non-ranked path, complete independent privacy/disparate-impact review, and demonstrate that no HCEVO metrics enter ranking. This audit does not authorize automated hiring decisions.
