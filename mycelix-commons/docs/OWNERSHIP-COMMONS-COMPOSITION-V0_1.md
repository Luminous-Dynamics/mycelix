# Ownership Commons Composition Profile V0.1

**Status:** research / reference profile; not a legal instrument, security, title record, issuer, exchange, custodian or production deployment.

**Parent programme:** MYC-CAP-002 (#912), stewarded capital-to-commons transition.  
**Focused integrity issue:** PROPERTY-OWNERSHIP-INTEGRITY-001 (#6945).

## 1. Purpose

Ownership Commons is not a new asset registry. It is a composition and assurance profile over the existing Mycelix owners for property assertions, external land/resource rights, housing membership and finance, cooperative governance, project/work agreements, and economic settlement.

The goal is to make effective productive ownership measurable and administrable without confusing:

- asset identity with legal title;
- title with beneficial economic interest;
- economic interest with voting power;
- voting power with stewardship or operating authority;
- member status with ownership;
- service access with ownership;
- capital repayment with permanent control;
- a Mycelix record with an external legal act;
- a token or internal share percentage with a complete rights instrument.

The system should make it possible to see who receives income, who bears losses, who uses the asset, who governs it, who maintains it, who can transfer a right, and what happens on exit or succession.

## 2. Paradigm shift: from ownership scalar to rights vector

A single percentage is not a sufficient representation of productive ownership.

A participant might hold 20% of an asset's distributable income, one vote under a cooperative constitution, no unilateral transfer right, an allocated use entitlement, and no responsibility for operator liabilities. Another entity might hold legal title while a public-benefit steward holds an asset-lock veto and an operator maintains the facility under contract.

Represent these as separate, scoped right claims:

| Dimension | Question | Authoritative owner |
|---|---|---|
| Asset identity | Which physical or productive asset? | Existing asset/property owner; Sol Atlas for spatial identity |
| Legal title / tenure | What legally recognized right exists? | Competent external registry, court, statutory or customary authority |
| Beneficial economic | Who receives surplus, appreciation or loss? | Applicable company, cooperative, trust or contract records |
| Use / service | Who may use the asset, when and under what conditions? | Asset steward/operator and governing rules |
| Governance | Who may vote on which decisions? | Applicable constitution, membership and governance owner |
| Stewardship | Who protects purpose, maintenance and lifecycle? | Steward entity / constitutional instrument |
| Operation | Who maintains and delivers the service? | Contracted operator / maintenance owner |
| Capital claim | What principal, return or redemption rights exist? | Financing instrument and Finance owner |
| Liability / encumbrance | What debts, liens, duties or restrictions attach? | Authoritative legal / financial source |
| Transfer / exit | Which rights may be transferred, redeemed, inherited or terminated? | Governing legal instrument and authority |

No dimension should be inferred from another. A shareholder is not automatically an operator, a worker is not automatically a shareholder, a community vote is not automatically title, and a title holder is not automatically the only beneficiary.

## 3. Compose existing owners; do not duplicate them

| Existing owner | Ownership Commons responsibility |
|---|---|
| Commons Property Registry / Property Transfer | Existing internal asset and transfer records; not external title adjudication |
| LAND-RRR-INTEROP #6315 / PR #6316 | LADM-aligned rights, responsibilities, restrictions and scoped source references |
| PROP-LEGAL-EFFECT #6319 | External legal-effect qualification and transfer gating |
| LAND-STEWARD #5277 | Site, measurement, access, publication consent and stewardship commitments |
| CIVOS-EVIDENCE #5709 / EPI-008 #2631 | Provenance, claim, correction, challenge, revocation and temporal frontier |
| Housing Membership / CLT / Governance / Finance / Maintenance | Membership, affordability, stewardship, governance, budgets, lifecycle reserves and work orders |
| MYC-CAP-002 #912 / #987 / #1021 | Bounded investor claims, capital epochs, purpose lock and anti-capture constitution |
| Craft #6715 / #6682 | Project formation, capability, plural work/economic agreements and member consent |
| Economic OS #6602 / #6610 / #6612 | Owner-specific economic effects, typed semantics and interoperation |
| FIN-SYS-004 #3073 | Evidence-bound link between capital allocation and observed real-economy use/outcomes |
| CIV-ECON-002 #4806 / CIV-ECON-003 #4808 | Rights/power/dependency observables and stock-flow-consistent financial/physical/intergenerational accounts |
| NRVCA-001 #5374 | Official national-account, physical-value, capability and distribution bridge; no duplicate macro-accounting engine |
| GMI | Settlement/clearing and liquidity coordination only after rights, authority and obligation are qualified |

Do not create a second title register, property GIS, membership ledger, governance ledger, finance ledger, asset maintenance database or universal ownership token.

## 4. Reference envelope

The companion `productive-asset-interest-reference-v0.schema.json` defines a versioned, non-authoritative envelope.

It contains:

- exact source-owner asset reference, schema/version and content digest;
- jurisdiction profile reference;
- independently scoped right claims;
- holder references and basis/authority references;
- rational share units where relevant (integer numerator / denominator);
- valid-time interval and disclosure classification;
- evidence references and a challenge/frontier disposition;
- fixed claim ceiling: `reference-only-no-legal-effect`.

A schema-valid envelope means only that the payload is structurally well-formed. It does not authenticate a DID, signature, title, issuer competence, legal enforceability, beneficial ownership, valuation, consent, currentness or source truth.

The example is synthetic and intentionally separates title, income, vote and use rights.

## 5. Immediate property integrity improvement

The existing Commons Property `Property` record stores a primary `owner_did` and supplemental `co_owners: Vec<CoOwner>` percentage values.

The create validator checked finite positive percentages and aggregate shares no greater than 100%. The update helper previously checked only vector length and DID string length. An update could therefore introduce a share allocation that creation would reject.

The focused fix in this branch uses one shared co-owner validator for both create and update, and additionally rejects:
- malformed / overlong DIDs;
- duplicate co-owner DIDs;
- primary owner repeated in the co-owner vector;
- non-finite, non-positive or >100 shares;
- aggregate co-owner share >100%.

The existing primary-owner remainder convention is preserved. The patch deliberately does **not** migrate `f64` share values to integer basis points or change the serialized entry schema. A structurally valid change of primary owner remains allowed through the existing explicit transfer path.

**Compatibility hold:** if the proposed new primary owner is already present in `co_owners`, this stricter invariant rejects the resulting duplicate representation. The current transfer coordinator carries the old co-owner vector forward unchanged; it must gain an explicit, auditable share-normalization transition before promoting an existing co-owner to primary owner. That transition must preserve the prior economic claims and evidence frontier; do not silently delete or fold the person's existing share. This PR chooses a fail-closed hold over ambiguous duplicate accounting.

### Known unresolved authority gap

Structural share validation is not consent validation. Current generic property updates are authorized by the current primary owner. The current data model does not prove that every affected co-owner consented to a reduction, removal, or reassignment of their interest.

A follow-on authorization gate must bind each material change to:
- current rights-holder set and exact previous revision;
- governing constitution / contract and its valid decision rule;
- consent or other lawful authority from each affected holder;
- notice, challenge/dispute state and effective time;
- a one-time mutation receipt and replay protection;
- qualified external legal-effect receipt where the relevant jurisdiction requires registration or another external act.

Do not claim this immediate PR closes that gap.

## 6. Productive capital without casino dynamics

Ownership Commons should prioritize productive asset formation and long-horizon stewardship, not continuous price trading.

That does not mean banning transfer or pretending illiquid assets can be redeemed instantly. It means:
- primary capital formation is tied to a defined asset, capacity increase or service;
- capital claims have explicit seniority, costs, risk, maturity and return ceilings;
- asset purpose / stewardship constraints are established at inception where lawful;
- capital epochs cannot re-monetize value already vested in the commons;
- maintenance, replacement and resilience reserves are visible before discretionary distributions;
- secondary transfers are constrained by the legal instrument and suitability / investor-protection rules, not used as a substitute for productive cash flow;
- exit terms state actual windows, gates, valuation methods, queues and possible discounts;
- leverage and correlated household exposure are disclosed, not hidden;
- governance is not silently sold with economic units.

A liquid market can still be useful. Liquidity is a design dimension with costs and risk, not the definition of ownership quality.

## 7. South African legal and institutional profile

The initial pilot profile is South Africa, but the model is jurisdiction-profiled rather than universal.

Relevant starting points for qualified counsel and project operators:
- Co-operatives Act 14 of 2005: [South African Government](https://www.gov.za/documents/co-operatives-act). The current amendment record includes the National Small Enterprise Amendment Act 21 of 2024; do not rely on an old unamended template.
- Companies Act 71 of 2008: [South African Government](https://www.gov.za/documents/companies-act).
- Financial Markets Act 19 of 2012: [South African Government](https://www.gov.za/documents/financial-markets-act), covering securities markets, exchanges, clearing, settlement, custody and administration of securities.
- Collective Investment Schemes Control Act 45 of 2002 and FAIS may be relevant depending on pooling, intermediation, advice, management and instrument design; obtain current legal advice.
- Communal Property Associations Amendment Act 20 of 2018 commenced 8 October 2024. The CPA framework applies to qualifying communities and land contexts; it is not a generic replacement for every housing or asset cooperative. [Official commencement notice](https://www.gov.za/documents/notices/communal-property-associations-amendment-act-20-2018-english-afrikaans-08-oct).

The platform does not determine which legal vehicle is appropriate. The pilot must choose the vehicle before onboarding contributions or issuing interests. No public offering, pooled investment, securities marketplace, deposit-taking, fund management or custody is included in this research PR.

## 8. Industry comparison and evidence

Compare on matched asset and participant profiles, not by declaring one ownership model universally superior.

| Comparator | Strength to measure | Limitation / question to test |
|---|---|---|
| Public equities | Broad access to listed company economics and secondary liquidity | Indirect influence, market volatility, valuation and concentration |
| REITs | Diversified property exposure and standardized reporting | Not necessarily local service or community control |
| ESOP / employee share plans | Employee wealth participation | Shares may provide little decision power; concentration in employer risk |
| Worker cooperatives | Member governance and surplus participation | Capital access, management capacity and growth finance |
| Community land trusts | Long-term affordability and stewardship | Financing, governance capacity and limited liquidity |
| Community shares / asset locks | Local capital participation and mission protection | Transferability, governance and ongoing operating viability |
| Crowdfunding | Lower minimum contribution and project formation | Information asymmetry, failure risk and investor protection |
| MYC-CAP-002 capital-to-commons | Bounded investor claims with stewarded control from inception | Legal enforceability, return-envelope integrity and long-term recapitalization |

Recent research cautions against treating worker ownership as automatically equal to worker voice. OECD 2026 distinguishes financial participation from meaningful influence; a 2026 scoping review also identifies gaps in subgroup-disaggregated employee-ownership outcomes:
- [OECD, Earnings Inequality as an Investor Issue (2026)](https://www.oecd.org/content/dam/oecd/en/publications/reports/2026/11/earnings-inequality-as-an-investor-issue_1f39ed48/308e86a9-en.pdf)
- [Scoping review of ESOPs and worker cooperatives (2026)](https://www.tandfonline.com/doi/full/10.1080/02692171.2026.2743857)
- [UK Community Ownership Fund interim evaluation (2026)](https://www.gov.uk/government/publications/community-ownership-fund-evaluation-interim-report/community-ownership-fund-evaluation-interim-report)

These findings motivate separate economic, governance and distributional measurements. They do not prove that one model will outperform in South Africa.

## 9. Benchmark programme

### Safety / rights integrity
- 100% exact expected disposition for frozen valid/invalid reference cases.
- 0 duplicate interests, over-allocated interests or share-validation differences between create/update.
- 0 internal escrow, DHT consensus or community vote promoted to external legal title.
- 0 governance authority inferred from an economic share without a governing rule.
- 0 income/use rights inferred from title alone.
- 0 holder rights changed without the required authority/consent once the authorization gate exists.
- 0 duplicate economic effects on replay.

### Effective ownership and distribution
Report separately:
- eligible adults / households / workers;
- participants with positive net productive interests;
- median and bottom-decile net interest after debt, fees, tax and liabilities;
- economic-unit concentration (HHI, Gini and top-holder shares);
- voting-power concentration, turnout and minority protection;
- use/service access and utilization by constituency;
- net income distributions and benefit-in-kind / tariff relief;
- new productive capacity created and utilization;
- maintenance and replacement-reserve sufficiency;
- default, loss, arrears and write-down rates;
- exit time, realized discount, gate denials and unpaid redemptions;
- administrative cost and member comprehension.

Do not combine this into one composite “ownership score.” Report denominators, missingness, confidence intervals and cohort results. Disaggregate only where legally justified, consented and privacy-safe.

### Matched operational baseline
For each pilot compare:
1. conventional sole-owner / operator contract;
2. conventional cooperative;
3. employee-share / trust / ESOP if relevant;
4. CLT / asset-locked community structure where asset class fits;
5. crowdfunding / listed exposure only where comparable;
6. Ownership Commons composition over the chosen legal vehicle.

Match asset type, asset cost, financing cost, service quality, operating duration, participant cohort, maintenance and risk. Compare actual net wealth / service value and control rights, not just nominal distributions or account count.

## 10. Benchmark protocol

The matched comparison method, effective-productive-ownership vector, accounting and anti-double-counting rules, proposed qualification gates, 20-case adversarial corpus, evidence maturity and pilot measurement design are specified in [OWNERSHIP-COMMONS-BENCHMARK-PROTOCOL-V0_1.md](OWNERSHIP-COMMONS-BENCHMARK-PROTOCOL-V0_1.md). This profile deliberately reports rights, net benefit, use, governance, risk, stewardship, exit, concentration and additionality separately; it does not create a universal ownership score.

## 11. Pilot sequence

Preferred first pilot: a shared productive equipment cooperative (e.g. agricultural machinery or food-processing equipment) because use, maintenance, bookings, utilization, revenue and distributions can be directly observed. A community energy asset is a second candidate but adds grid, energy licensing, power-purchase and engineering dependencies.

Pilot stages:
1. Choose legal vehicle and affected constituency with local counsel and participants.
2. Identify one real productive asset; obtain authoritative ownership, finance, insurance, maintenance and operating records.
3. Freeze participant rights disclosure and governance constitution before contributions.
4. Run member comprehension and consent testing before any funds or asset rights are issued.
5. Shadow-run the Mycelix reference profile against source-owner records.
6. Independently reconcile asset, rights, liabilities, costs and cashflows.
7. Only after legal, financial, privacy, operational and community-governance review may any real capital collection or rights issuance be considered.
8. Measure at 3, 6, 12 and 24 months, including failures and participants who did not benefit.

No partner, asset, capital, or pilot approval is implied by this specification.

## 12. Maturity and claim ceiling

- E0: design / architecture only.
- E1: frozen schema and synthetic fixtures with independently checked expected outcomes.
- E2: executable verifier with exact-commit reproducible results.
- E3: legal-vehicle and rights audit by qualified local professionals and affected members.
- E4: asset acquisition / service commissioning evidence and independently reconciled accounts.
- E5: at least 12 months of operating, maintenance, service, governance and distribution outcomes.
- E6: replication across different assets / legal vehicles with matched independent evaluation.

The current branch is a structural co-owner validation fix plus a reference-only composition profile. It is not E1 or E2 for the whole Ownership Commons system until its schema/corpus verifier and exact-head CI run exist; it is not a legal or field pilot.
