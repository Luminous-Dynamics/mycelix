# Ownership Commons Benchmark Protocol V0.1

**Status:** research protocol; proposed qualification targets are not measured results.  
**Parent programme:** MYC-CAP-002 (#912).  
**Implementation slice:** PROPERTY-OWNERSHIP-INTEGRITY-001 (#6944) / PR #6946.

## 1. Benchmark objective

Evaluate whether a productive-ownership arrangement gives participants meaningful, durable, enforceable economic rights and agency while the underlying asset remains productive and responsibly maintained.

Do not benchmark ownership through account counts, token counts, nominal share percentages, market capitalization or a single inequality/welfare score.

Compose existing Mycelix research owners:
- CIV-ECON-002 #4806: power, rights, agency, dependency and non-domination.
- CIV-ECON-003 #4808: stock-flow-consistent financial, physical, ecological, human and institutional accounts.
- NRVCA-001 #5374: evidence-bound national/regional real-value and capability accounts; use the official SNA/SEEA/CWON/OECD baselines rather than a parallel macro-accounting engine.
- FIN-SYS-004 #3073: capital allocation and financial-to-real-economy bridge.
- MYC-CAP-002 #912 / #987 / #1021: stewarded capital-to-commons, anti-capture and capital-epoch conservation.
- Commons Property/Housing/Finance/Maintenance and the legal-effect work #6315/#6319.
- Craft #6715/#6682 and Economic OS #6602/#6610/#6612 for productive work, plural agreements and owner-specific effects.

## 2. Paradigm shift: effective productive ownership is a vector

For each asset, project, institution and participant cohort, report the following dimensions separately. There is no universal composite "ownership score".

| Dimension | Primary observables | Required distinction |
|---|---|---|
| Legal/beneficial position | rights holder, basis, scope, validity, external authority and encumbrance | internal record != legal title; nominal holder != beneficial holder |
| Economic participation | gross entitlement, realized distributions, in-kind/tariff benefits, fees, taxes, debt and losses | gross entitlement != net household benefit |
| Use/service access | entitlement, actual use, uptime, service quality, exclusion and waiting time | use right != ownership |
| Governance power | electorate, voting weight, agenda rights, vetoes, quorum, turnout, proposal access and appeal | economic share != vote unless constitution says so |
| Risk-bearing | debt recourse, guarantees, capital loss, maintenance liabilities, insurance and downside allocation | upside participation != risk allocation |
| Stewardship | maintenance obligations, reserve sufficiency, replacement plan, operator oversight and asset-lock integrity | nominal ownership != durable stewardship |
| Liquidity/exit | permitted transfer path, redemption windows, realized time, discount, denial and unpaid claims | transferable != liquid; no instant redemption assumption |
| Concentration/dependency | economic-unit HHI/Gini/top holders, vote concentration, asset-control centrality, substitute count and switching costs | wealth concentration != structural power concentration |
| Productive additionality | new or improved capacity, utilization, throughput, quality and service delivered | financing or asset-price increase != new productive capacity |
| Intergenerational effects | inherited asset, claim, ecological and maintenance state; replacement liability | current distributions != lifecycle sustainability |

Report asset- and cohort-level estimates with denominator, time window, coverage, missingness, source vintage and uncertainty. For private or sensitive attributes, use consented, purpose-limited and privacy-protecting aggregation; small-cell suppression is mandatory where re-identification risk is material.

## 3. Accounting and anti-double-counting rules

Compose CIV-ECON-003 and NRVCA rather than creating a new macro ledger.

1. Reconcile financial claims with counterparties where the selected instrument requires it.
2. Reconcile physical assets, output, use, inventory, depreciation, maintenance and replacement.
3. Credit asset acquisition as a change in ownership, not automatically as new productive output.
4. Credit new productive capacity only when the capacity delta is evidenced against a declared baseline.
5. Do not count market appreciation, refinancing, loan proceeds or secondary-market turnover as production.
6. Separate cash distributions, service benefits, transfers, subsidies and changes in net asset value; prevent double counting across categories.
7. Deduct participant-borne debt, mandatory fees, taxes, losses and liabilities when reporting net financial benefit.
8. Report unserved demand and excluded cohorts separately. An unserved transaction is never a completed service or a fee saving.
9. Treat missing, unavailable and unknown measurements as unknown—not zero.
10. Keep physical and monetary units separate; no arbitrary conversion of unlike services into a single welfare number.

A project's "additionality" claim must state whether it creates new capacity, improves utilization/quality, preserves an at-risk asset, changes ownership of an existing asset, or reallocates financial claims. These are different outcomes and should not be bundled.

## 4. Matched comparator designs

No comparator is universally best. Select only models relevant to the same asset class and legal context.

| Comparator | What to measure | Common false inference to avoid |
|---|---|---|
| Sole-owner/operator model | capital access, asset uptime, fees, service, owner return, externalities | one owner necessarily operates efficiently |
| Public equities | broad diversification, minimum entry, liquidity, economic exposure and fees | listed share gives local asset control or direct productive impact |
| REIT / property fund | property exposure, fees, leverage, distribution, concentration and redemption/market liquidity | fund unit equals direct title to a property |
| ESOP / employee share plan | employee participation, net value, vesting, concentration, job/firm risk and voice | shares automatically confer worker control |
| Worker cooperative | member capital, patronage/surplus, vote, employment, financing and survival | one-member-one-vote guarantees equal influence or solvency |
| Consumer/producer cooperative | use/patronage, pricing, surplus and member governance | membership automatically grants transferable asset ownership |
| Community land trust | affordability, stewardship, resale restrictions, resident voice and long-run asset condition | CLT model transfers unrestricted land appreciation |
| Community shares / asset-locked entity | entry cost, asset lock, transfer/withdrawal, member benefit and operating sustainability | community label prevents capture or guarantees returns |
| Crowdfunding / project finance | minimum entry, failure/loss, platform fees, information and rights | online fractional units necessarily confer enforceable title |
| MYC-CAP-002 capital-to-commons | return-envelope integrity, capital epochs, community accrual, asset lock and lifecycle reserves | bounded investor economics automatically equal community control |

### Matching rules

For each comparison, freeze the same:
- asset/service scope and expected useful life;
- initial capital and financing conditions;
- revenue/demand assumptions;
- debt, guarantee, tax and subsidy treatment;
- maintenance/replacement obligations;
- participant population and eligibility;
- time horizon and external shocks;
- service quality and reliability requirements;
- reporting and administrative costs.

Where legal forms, risk allocation or capital structure cannot be matched, mark the comparator non-equivalent and report the differences. Do not force a false rank.

## 5. Proposed qualification targets

These are internal research gates, not achieved results.

### Rights and integrity
- 100% create/update structural validation parity for the frozen property-interest corpus.
- 0 duplicate or over-allocated co-owner interests.
- 0 internal DHT, escrow, payment or community vote promoted to statutory registration without a qualified external authority receipt.
- 0 voting, income, use, transfer or redemption rights inferred from a different right dimension.
- 100% material rights changes bound to the applicable holder and constitutional authority before mutation (future runtime gate; not satisfied by PR #6946).
- 0 duplicate economic effects under replay.

### Economic and productive performance
- Report median and lower-decile net participant benefit after participant-borne costs and liabilities.
- Report productive capacity additionality separately from asset acquisition and ownership reallocation.
- Report lifecycle maintenance and replacement reserve coverage; no positive project conclusion if critical maintenance is unfunded.
- Report cost of administration and total intermediation/management fees as a share of project cashflow.
- Report realized exit time, discount and unresolved redemption obligations; do not substitute a quoted or theoretical price.
- Report debt-service coverage, arrears, default, loss severity and concentration risk.

### Agency, power and inclusion
- 100% of stakeholder classes named, justified and covered by the governance profile.
- 0 unreported cohorts with zero service access while the project reports aggregate benefit.
- Report participation, proposal access, vote turnout, veto/agenda concentration, appeal outcomes and subgroup distributions separately.
- Report alternative providers, switching cost and essential-service dependency; do not infer freedom from equal balances.
- No composite ownership/fairness score that compensates a hard-rights or safety failure with a high financial-return score.

## 6. Adversarial benchmark corpus

Add frozen positive, negative and metamorphic cases:
1. equal economic shares but one party controls all votes without an explicit constitution;
2. one-member-one-vote despite unequal income rights;
3. primary owner appears again as co-owner;
4. duplicate co-owner identity;
5. update accepts a share create would reject;
6. incoming primary owner already holds a co-owner interest;
7. internal deed/escrow state lacks external registration receipt;
8. legal title holder differs from beneficial-income holder under a disclosed lawful structure;
9. member use entitlement exists without ownership;
10. capital claim is mistaken for governance authority;
11. asset is acquired but no new capacity is created;
12. appreciation/revaluation is counted as production;
13. refinancing resets an already retired capital epoch;
14. investor return is accelerated by deferred maintenance;
15. community majority captures or liquidates protected public-benefit asset;
16. operator, investor or local elite captures procurement/governance;
17. a minority service-user constituency loses access despite aggregate project benefit;
18. zero-coverage cohort is counted as successful cost saving;
19. illiquid asset is marketed with an unbacked instant-redemption promise;
20. public metrics leak restricted member or community data.

Metamorphic controls should cover:
- reordering records without changing results;
- exact integer/rational conservation;
- replay/idempotency;
- correction/revocation invalidation;
- stale evidence and as-of queries;
- changes in cohort denominators;
- no retrospective look-ahead;
- no cross-currency/units arithmetic;
- rights-dimension noninterference (changing vote rules must not mutate income rights unless an explicit linked rule says so).

## 7. Evidence maturity

Report status with exact source commit and proof boundary:
- E0: design only.
- E1: versioned schema and frozen synthetic fixtures.
- E2: executable verifier, independent oracle and exact-head CI.
- E3: legal / governance / privacy review for a named legal vehicle and constituency.
- E4: real asset acquisition/commissioning, verified title/authority where applicable, and independently reconciled opening balance sheet.
- E5: at least 12 months of service, governance, maintenance, distribution and participant outcomes.
- E6: replication across assets / legal vehicles with independent evaluation.

Passing E2 does not establish legal compliance, solvency, investment suitability, improved wealth or social impact.

## 8. Pilot measurement design

Preferred first field candidate remains a productive-equipment cooperative (e.g., agricultural machinery or food-processing equipment) because utilization, bookings, maintenance, output, costs and member service can be measured. A community energy asset is a later candidate with added grid, engineering, energy-regulatory and power-purchase dependencies.

Before any money or asset rights move:
1. name the actual affected constituency;
2. select the legal vehicle with qualified South African counsel;
3. secure authoritative asset, title/tenure, finance, insurance and operating records;
4. freeze member rights disclosure, governance, transfer/exit and dispute rules;
5. run a member-comprehension and consent test;
6. shadow-reconcile the Mycelix profile against source-owner records;
7. obtain independent legal, financial, engineering, privacy and community-governance review.

Measure at baseline and 3, 6, 12 and 24 months. Publish negative results and failed cohorts. Do not imply a partner, funding commitment or approved pilot from this document.

## 9. Claim ceiling

This protocol is a benchmark design. It does not demonstrate that Mycelix outperforms public markets, cooperatives, ESOPs, CLTs or crowdfunding; does not determine the best legal vehicle; and does not create securities, property rights, title, a financial product, a return promise or an investment offer.


## 4A. Research anchors and comparator caveats (reviewed 2026-12-16)

These sources are reference points, not evidence that a single ownership vehicle is universally superior.

### South African broad-based ownership structures

The B-BBEE Commission's FY2023/24 Analysis of Major B-BBEE Transactions reports trusts, broad-based ownership schemes and ESOPs in 15 of 42 major transactions. It cautions that the relevant beneficiaries are not always the immediate/direct beneficiaries of value creation: they may only receive value later through dividends or a future sale, subject to the scheme's legal conditions and trustee obligations.

Benchmark consequence: record the beneficial-holder set, vesting/eligibility, debt funding and recourse, trustee fees, voting authority, actual distribution dates/amounts, sale conditions and beneficiary exit. A nominal trust shareholding is not a realized household benefit.

Source: [B-BBEE Commission, Analysis of Major B-BBEE Transactions FY2023/24](https://www.bbbeecommission.co.za/wp-content/uploads/2025/04/2023-2024-ANALYSIS-OF-MAJOR-B-BBEE-TRANSACTION-Final-Reprot.pdf).

A South African policy/research review of ownership inequality also raises design questions about whether employee shares are directly held or held through trusts, whether financing is highly leveraged, how long workers remain locked in, how retired workers are treated, and whether ownership is passive or accompanied by control. These are benchmark variables rather than assumptions about every South African scheme.

Source: [Ownership and inequality: Policy interventions in South Africa and possible ways forward](https://www.tandfonline.com/doi/full/10.1080/0376835X.2024.2419128).

### Worker ownership is not one model

The US Department of Labor distinguishes:
- ESOP: a federally regulated retirement plan/trust that owns company shares for participants/beneficiaries;
- worker cooperative: workers own and control the business, with membership and governance rights;
- employee ownership trust: a trust holds shares for employees, potentially on a long-term/perpetual basis.

The names do not imply equal rights or equal economic outcomes. Benchmark the actual instrument, allocation, vesting, voice, risk, exit, retirement/succession and business financing.

Source: [U.S. Department of Labor — Types of Employee Ownership](https://www.dol.gov/agencies/ebsa/about-ebsa/our-activities/programs-and-initiatives/employee-ownership-initiative/tools-and-resources/employee-ownership).

A 2026 scoping review of US ESOPs and worker cooperatives reports consistent gains in job quality and economic security in the literature it reviewed, while also identifying substantial gaps in intersectional disaggregation and evidence about whether gains extend across marginalized worker cohorts. This is not South African evidence and does not establish causal outcomes for every design.

Source: [US ESOPs, worker cooperatives, and employee outcomes through an intersectional lens (2026)](https://www.tandfonline.com/doi/full/10.1080/02692171.2026.2743857).

The OECD's 2026 work treats financial employee participation and worker voice as distinct but potentially complementary. A plan may distribute shares without giving workers meaningful influence.

Source: [OECD — Earnings Inequality as an Investor Issue (2026)](https://www.oecd.org/content/dam/oecd/en/publications/reports/2026/11/earnings-inequality-as-an-investor-issue_1f39ed48/308e86a9-en.pdf).

A 2026 Aspen Institute study of different employee-ownership forms documents variation in how financial stakes are allocated, how long ownership is intended to persist, and how governance participation works in practice. It supports measuring implementation rather than inferring employee voice from the vehicle's label.

Source: [Aspen Institute — What Employee Ownership Means to Workers (2026)](https://www.aspeninstitute.org/publications/what-employee-ownership-means-to-workers/).

### REITs and retail property access

The US SEC Investor.gov explains that REITs let individuals participate in income-producing real estate without directly buying and managing the property. It distinguishes exchange-traded REITs from non-traded REITs and warns that non-traded forms may have limited liquidity, less transparent valuations, distributions funded partly from offering proceeds or borrowing, and manager conflicts.

Benchmark consequence: compare minimum entry, diversification, fees, leverage, valuation frequency, liquidity and governance. Do not treat REIT units as direct title or local community control.

Source: [Investor.gov — Real Estate Investment Trusts (REITs)](https://www.investor.gov/introduction-investing/investing-basics/investment-products/real-estate-investment-trusts-reits).

### Community asset acquisition

The UK Community Ownership Fund interim evaluation uses mixed methods, including case studies and comparison analysis, and identifies the importance of professional support, governance and operational sustainability in community asset acquisition. These findings should be treated as jurisdiction-specific evaluation evidence, not assumed to transfer unchanged to South Africa.

Source: [UK Government — Community Ownership Fund interim evaluation (14 January 2026)](https://www.gov.uk/government/publications/community-ownership-fund-evaluation-interim-report/community-ownership-fund-evaluation-interim-report).

## 4B. What this means for Mycelix's SOTA claim

The state of the art already includes legally distinct and operationally developed vehicles for listed equity, property participation, employee ownership, worker cooperatives, community land stewardship and community asset acquisition.

Mycelix should not claim to invent those vehicles or outperform them from synthetic schemas.

The research differentiation to test is a federated, owner-native assurance composition that:
1. binds each claim to its real legal/contractual source owner;
2. keeps title, income, vote, use, stewardship, operating authority, debt and exit as separate dimensions;
3. links capital flows to verified productive-capacity and service outcomes;
4. reports realized net benefits and exclusions by cohort;
5. preserves capital-to-commons return envelopes and non-resetting capital epochs;
6. measures structural dependency and exit power alongside wealth concentration;
7. can interoperate with existing legal, cooperative, financial and service systems without asserting that a Mycelix record replaces their authority.

That claim becomes evidence-qualified only after matched real-project comparisons and independent field evaluation.
