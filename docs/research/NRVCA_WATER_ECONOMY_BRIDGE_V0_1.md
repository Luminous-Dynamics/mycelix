# NRVCA water-service and SME economy bridge v0.1

**Tracking:** Mycelix #7100  
**Parent accounting programme:** NRVCA #5374 / #5382 / #5387  
**Evidence tier:** E0 synthetic contract; no source-data ingestion or field validation

## 1. Purpose

Define an applied crosswalk between water-service interventions, regional production and enterprise outcomes, and the existing UN environmental-economic accounting framework.

Use **SEEA-Water** and the **SEEA Central Framework** as the environmental-economic accounting references, and the **UN System of National Accounts (SNA 2025)** for production, transactions, income and balance-sheet semantics.

This bridge is an adapter profile and qualification contract. It is not a new national accounts system, national water ledger, utility water-audit method, water-quality authority, physical hydrology engine, enterprise registry or universal welfare score.

## 2. Why this is the next paradigm shift

The same intervention has several distinct accounting views:
- environmental/catchment water abstraction, return flows and water assets;
- utility production, treatment/distribution and network-loss accounting;
- point-of-use service delivered to households and businesses;
- economic output, intermediate consumption, wages, operating surplus and value added;
- financial transfers, grants, guarantees and project financing;
- rights, affordability, distribution and ecological condition.

The important shift is **not** to combine them into a single "regenerative value" number. It is to make them mutually reconcilable projections of the same real activity, while preserving their different boundaries, units, periods, statistical standards and claim ceilings.

## 3. Standards and industry baselines

### UN SEEA-Water

SEEA-Water is an internationally agreed framework that links hydrological information with economic information. It distinguishes:
1. physical water-flow accounts: abstraction, supply and use within the economy, and return flows to the environment;
2. physical water-asset accounts: opening/closing stocks and stock changes over the accounting period;
3. water-related economic accounts: water products, costs of supply/use and water-related financing.

### SEEA Central Framework and SNA

The SEEA Central Framework provides physical and monetary supply-and-use tables, environmental asset accounts and economic accounts. The SNA provides the national-accounting reference for production, intermediate consumption, value added, income, transactions and balance sheets.

Use the standards' definitions and classifications. The Luminous profile provides evidence references, owner mappings and loss reports; it does not redefine the standards.

### Utility and water-service comparators

- **IWA/AWWA water audits / AWWA Free Water Audit Software:** utility distribution-system water-loss accounting.
- **DWS Blue/Green/No Drop programme:** South African regulatory and utility-performance reporting, not a catchment economic account.
- **IBNET:** utility peer indicators and benchmarking, with utility-specific context, reporting periods and comparability filters.
- **WHO drinking-water guidelines and surveillance:** health-risk and intended-use safety basis; not inferred from the water account.
- **NRVCA source/vintage pack #5382:** Stats SA and DWS source admission, vintage, rights, coverage, and hydrological/calendar period semantics.
- **NRVCA rent/transfer/damage work #5387:** distinguish transfers, rents, real resource costs and external damage.

## 4. Three non-interchangeable accounting boundaries

### A. Environmental / catchment account

Records water flows between the environment and the economy and water resource stocks over the declared catchment / hydrological period. It may include abstraction, supply/use and return flows, with an asset-account view of stocks and stock changes.

### B. Utility / distribution account

Records a declared utility or district-metered area (DMA) water audit. It may include system input volume, billed and unbilled authorized consumption, apparent losses, real losses and an explicit balance residual under a pinned IWA/AWWA method.

NRW is system input less billed authorized consumption. NRW is not the same as catchment depletion. An unallocated water-balance residual is not a real-loss category and is not automatically physical leakage.

### C. Service and economic account

Records service actually delivered at a named point of use, and the associated economic production and transactions. An invoice, utility output, SME output, purchaser intermediate use, wage payment, grant or guarantee has its own accounting semantics.

The bridge may link these three boundaries by exact source and mapping references. It may not assert they are equivalent. Every participating account must resolve to the same period ID for a direct comparison; a different hydrological, calendar or fiscal period requires an explicit reviewed temporal transformation and loss/uncertainty report.

## 5. Exact owner map — do not duplicate

| Owner | Existing responsibility | Bridge role |
|---|---|---|
| NRVCA #5374 | National/regional real-value and capability accounts benchmark; SNA/SEEA/CWON/OECD crosswalk | Owns the national/regional accounting bridge |
| NRVCA #5382 | South African source/vintage admission for GDP, PEFA and sub-national water accounts | Owns source bytes, vintage, coverage, licences, units and time basis |
| NRVCA #5387 | Transfers, rents, resource loss and external damages | Owns decomposition and counterfactual / valuation limits |
| CIV-ECON-005 #4814 | Production, input-output and critical-supply networks | Owns firm/supplier/production topology and dependencies |
| Economic OS #6602 | Identity, authority and evidence control plane | Owns cross-domain obligation/effect and authority references |
| Water obligations #6998 | South African statutory obligation catalogue and evaluators | Owns obligation scope and compliance evaluation |
| Symtropy #5364 | Household/community water-service continuity under compound outages | Owns point-of-use service continuity benchmark |
| Mycelix #6790 | Water-service cross-core owner-native composition | Owns the repair episode, action denominator and owner evidence evaluations |
| Mycelix #6270 | Derived Johannesburg Water status history | Owns derived operator-status source admission |
| Mycelix #7017 | Global water-service dimensions | Owns service outcome semantics |
| Mycelix #7084 | Legal rights and environmental-flow evidence | Owns legal/right/authority evidence |
| Symtropy #8260 | SI-unit water-volume accounting for declared control volumes | Owns physical water-balance computation within its scope |
| Mycelix #7095 / PR #7096 | ZA water-repair-to-SME outcome profile | Owns the applied intervention-to-enterprise outcome chain |

No adapter may copy an owner's types or algorithm when an owner receipt or mapping reference is available. A missing owner response remains Unknown / Not Mappable.

## 6. Crosswalk requirements

### A. Physical flow crosswalk

Every physical flow binds:
- a period ID that resolves to the same immutable period registry entry as the account;
- source account ID and exact control-volume boundary;
- source/destination (environment, water supplier, industry, household, receiving environment);
- flow concept and SEEA mapping disposition;
- quantity, unit and measurement/estimation method;
- period and time basis (calendar, hydrological, fiscal or project interval);
- geography / spatial support;
- source vintage, status, coverage and uncertainty;
- mapping-loss note where not exact.

Distribution-system operational subaccounts may be linked to a SEEA physical flow account using an explicit, reviewed mapping. Do not silently treat DMA NRW as a SEEA environmental flow, resource depletion or catchment water deficit.

### B. Physical asset / stock crosswalk

Opening stock, closing stock and stock changes must bind:
- the named water asset and spatial extent;
- stock measurement or model method;
- period, unit, uncertainty and completeness;
- exact relationship to abstraction, returns and other stock-change terms.

Reservoir storage, catchment water-resource stocks, a utility DMA's internal inventory and household tanks are distinct assets/control volumes.

### C. Monetary / production bridge

Each production account binds industry/product classification, institutional sector, geography, accounting period, currency, unit scale, gross output, intermediate consumption and value added.

For a declared SNA-compatible account, gross value added is gross output less intermediate consumption. Keep tax/subsidy treatment and valuation basis explicit.

A supplier invoice and the purchaser's matching intermediate expenditure are two sides of one transaction, not two additive outputs. Use one transaction ID and explicit supplier/purchaser roles. Do not add gross spend, supplier output and supplier wages into one "local benefit" figure.

### D. Public support and financing

Use #956 instrument semantics:
- grant cash;
- guarantee coverage/notional;
- concessional debt;
- public/DFI first-loss;
- tax support;
- availability/revenue support.

A guarantee is not cash capital; a grant is not automatically private principal; a financing instrument is not automatically additional output. Benefit routing and additionality must be governed and evidenced.

### E. Service, rights and ecological outcomes

Keep service, quality, affordability, rights, environmental flows and ecological condition as separate outcome vectors. The physical account cannot certify statutory compliance, point-of-use drinking-water quality or causal impact.

## 6A. South African utility-performance baseline (not an environmental-economic account)

DWS released 2025 progress reports for the Blue Drop and No Drop programmes at the end of March 2026. The DWS May 2026 Budget and Policy Statement reports national NRW at approximately 47% across WSAs against a 25% DWS benchmark. This is a utility / water-conservation performance reference, not a SEEA catchment water-stock or depletion estimate, not a Johannesburg system-specific measurement, and not a current point-of-use service result.

The 2023 full No Drop report's 30% international-average comparison is a separate comparator from DWS's 25% benchmark. Never conflate the two figures. Any peer comparison should freeze the exact report edition, WSA/WSS identifier, period, denominator, estimation/extrapolation state and water-audit method.

World Bank IBNET is another utility-performance comparator. It provides standardized performance indicators, utility-specific comparisons and tariff / management-practice data. It is not a national water-resource account. Comparisons must preserve service-provider context, indicator definitions, reporting periods and the underlying data coverage.

## 7. South African source-vintage constraints

The source-vintage owner #5382 identifies:
- Stats SA D0401.4 Sub-national Water Resource Accounts 2015–2021 as experimental catchment accounts (including Breede, uMngeni and Mooi) on hydrological-year basis (October–September);
- Stats SA D0401.7 Physical Energy Flow Accounts for 2022 as an experimental discussion document;
- GDP source vintages and the 2022-base rebasing/benchmarking as separate release identities requiring direct publisher confirmation and exact artifact digests.

These are source-discovery and vintage references, not ingested source bytes in this E0 package. Never extrapolate a national water account from selected catchments without a justified sampling/aggregation design, uncertainty and coverage statement.

DWS 2025 No Drop progress reporting and IBNET utility indicators are useful utility-performance sources but are not substitutes for SEEA catchment physical flow/asset accounts. A published national NRW indicator is not a Johannesburg system measurement or natural-resource depletion estimate.

## 8. Synthetic golden fixture

The companion fixture is entirely synthetic and exists to test account-boundary and conservation semantics.

It contains:
- catchment-level abstraction, water supply to the economy, sector use and return flow;
- a separate DMA water-audit subaccount with NRW and an unallocated residual;
- physical water-asset opening/closing stock;
- supplier and SME production accounts with output, intermediate consumption and gross value added;
- one supplier-purchaser transaction ID, counted once;
- grant and guarantee records with distinct cash/notional treatment;
- a crosswalk with exact, narrower and not-mappable dispositions.

The fixture deliberately does not provide a real local water estimate, a national account, a utility compliance claim, a causal estimate or an official statistical value.

## 9. Qualification targets

E0 synthetic conformance:
- all physical-flow and asset-stock identities reconcile exactly under the declared synthetic profile;
- DMA NRW equals SIV minus billed authorized consumption; its component gap remains separate;
- all monetary GVA identities reconcile and counterpart transaction IDs are unique;
- no units, periods, geographies, vintages or source classes are silently mixed;
- exact / narrower / lossy / not-mappable crosswalk dispositions are explicit;
- no guarantee, transfer, invoice, job or supplier spend is promoted into a stronger economic claim;
- all adversarial mutations are rejected or explicitly downgraded;
- deterministic canonical replay for identical frozen inputs.

E1/E2:
- use only admitted source artifacts and rights decisions;
- independent validation of source account mapping and spatial/temporal reconciliation;
- no national aggregate from incomplete selected-catchment data without a justified statistical design;
- compare against Stats SA/SEEA published values and utility-accounting baselines only on identical boundaries and periods.

## 10. Adversarial cases

See the 16-case hostile panel. Key families include:
- catchment abstraction vs DMA input confusion;
- DMA NRW promoted to catchment depletion;
- missing return flow cast to zero;
- hydrological vs calendar vs fiscal time-basis mismatch;
- supplier invoice and buyer intermediate expenditure double counted;
- gross procurement spend promoted to local value added;
- grant/guarantee promoted to private capital or output;
- experimental source promoted to official measurement;
- selected catchment coverage promoted to national coverage;
- account-vintage splice;
- unknown mapping silently treated as exact.

## References

- UN SEEA-Water: https://seea.un.org/en/methodology/seea-water
- UN SEEA Central Framework: https://seea.un.org/en/methodology/seea-central-framework
- UN SEEA-Water manual / physical supply-use tables: https://seea.un.org/sites/default/files/seeawaterwebversion_final_en.pdf
- UN SNA 2025: https://unstats.un.org/unsd/econstats/national-accounts/sna2025
- World Bank IBNET: https://newibnet.org/about-ibnet
- DWS May 2026 Budget and Policy Statement (47% NRW vs 25% DWS benchmark): https://www.dws.gov.za/Communications/MinisterSpeeches/2026/speech%20-%20Budget%20speech%20May%202026.pdf
- South African Government announcement of 2025 Blue/No Drop progress reporting (27 March 2026): https://www.gov.za/news/media-advisories/government-activities/minister-pemmy-majodina-releases-green-drop-report-and
- AWWA Water Loss Control / Free Water Audit Software: https://www.awwa.org/resource/water-loss-control/
- Stats SA D0401.4: https://www.statssa.gov.za/?PPN=D0401.4&page_id=1854
- Stats SA D0401.7: https://www.statssa.gov.za/?PPN=D0401.7&SCH=74271&page_id=1856
- DWS 2025 Blue/No Drop progress release announcement: https://www.gov.za/news/media-advisories/government-activities/minister-pemmy-majodina-releases-green-drop-report-and
- IFC AIMM Guidance Note, March 2026: https://www.ifc.org/content/dam/ifc/doc/latest/aimm-general-guidance-note.pdf

**Claim ceiling:** synthetic crosswalk and conformance only; no official statistical status, national account estimate, field outcome, causal impact or SOTA superiority.
