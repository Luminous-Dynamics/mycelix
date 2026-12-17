# OCE v0.1 — Industry comparison and benchmark strategy

## Existing practice

OCE should complement, not replace, mature continuity and resolution practice.

| Reference | Established contribution | OCE gap addressed |
|---|---|---|
| FSB Key Attributes and operational-continuity guidance | Resolution authority, safeguards, critical functions, funding, continuity of shared services, operational readiness | Exercise-record conformance and exact owner-evidence binding |
| CISA CRR continuity resources | Critical service prioritization, exercise design, operational continuity assessment | Pinned profile, cross-owner conformance, corrective retest binding |
| CISA exercise programme guidance | Tabletop, functional and full-scale exercise patterns; after-action review and corrective action plans | Modes are explicit categories; a record cannot claim a more demanding mode than was performed |
| EU 2026 critical-entity resilience guidance | Preparedness, workforce continuity, mutual aid, fallback, restart and after-action learning | Machine-checkable links between declared configuration, evidence, findings and retest |
| Mycelix FSRE/CivOS/MY-CAP | Recovery-option composition, service trajectories, obligation/handoff and custody lifecycle | Conformance envelope for evidence produced by exercises |

Sources:
- FSB, *Key Attributes of Effective Resolution Regimes for Financial Institutions* and operational continuity guidance: https://www.fsb.org/work-of-the-fsb/market-and-institutional-resilience/post-2008-financial-crisis-reforms/effective-resolution-regimes-and-policies/
- FSB, *Ready for crisis: Turning resolution frameworks into effective action*, 2 Dec 2026: https://www.fsb.org/2026/12/ready-for-crisis-turning-resolution-frameworks-into-effective-action/
- CISA, *Community Resilience Resources* and *Critical Infrastructure Resilience Toolkit*: https://www.cisa.gov/topics/critical-infrastructure-security-and-resilience/community-resilience-resources
- CISA, *Exercise Resources*: https://www.cisa.gov/resources-tools/resources/exercise-resources
- European Commission, 2026 critical-entity resilience guidance, C/2026/3712, 13 Jul 2026: https://eur-lex.europa.eu/eli/C/2026/3712/oj

The FSB regime is designed for financial institutions and statutory resolution authorities. CISA and EU critical-entity material have their own jurisdictional and sectoral scope. Their principles are references, not legal authority for Mycelix or a cooperative.

## Why OCE is not another readiness score

An exercise mode is categorical, not a maturity ladder. A tabletop exercise can be well conducted but cannot establish physical failover. A full failover exercise can be real but still be out of scope, stale, unauthorized or unsupported by valid upstream evidence.

Therefore report:
- record conformance;
- declared exercise mode and exact scope;
- required-step coverage;
- upstream input status;
- failed, incomplete and invalid conditions;
- corrective action and retest state;
- nonclaims.

Do not collapse these into a universal provider or service score.

## Benchmark gates

| Dimension | Acceptance criterion |
|---|---|
| Schema | 100% of frozen public fixtures validate under Draft 2020-12 |
| Prohibited mutations | Zero positive dispositions for future/stale evidence, profile downgrade, wrong owner/type, scope/config mismatch or claim promotion |
| Known failures | Required failed gate cannot yield scoped pass |
| Corrective action | Blocking/major closure requires later completed retest and post-retest evidence |
| Determinism | Fixture generation and report order reproducible |
| Differential oracle | Exact semantic report agreement across independently authored Python and Go implementations |
| Claim ceiling | Every output retains all nonclaims false |
| CI | Exact PR head tested; queued/skipped is not pass |
| External assurance | Independent reviewer and sealed challenge set before runtime use |

The public corpus is a known-answer regression corpus, not a sealed independent evaluation set. Cross-language agreement is differential consistency, not proof of truth.

## Positioning and SOTA ambition

The intended contribution is a small, composable evidence contract. It should be judged by correctness, explicit claim ceilings, non-duplication of owner logic, resistance to evidence laundering, and ease of independent reproduction—not by competing with FSRE's recovery calculations or the owner domains' authority.

Future work should add:
- authenticated provenance only through agreed owner-native identity/signature contracts;
- multi-agent conductor tests against exact owner APIs;
- independent sealed negative fixtures;
- controlled operational exercise data;
- calibration of false-acceptance and false-rejection rates;
- qualitative after-action review and corrective-action effectiveness analysis.

No SOTA superiority or real-world operational benefit is claimed at v0.1.
