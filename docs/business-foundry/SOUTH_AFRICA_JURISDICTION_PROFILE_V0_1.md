# South Africa jurisdiction profile v0.1

**Profile ID:** za.business.core.v0.1  
**Research cut-off:** 2026-12-18  
**Status:** source-backed workflow requirements; not legal/tax advice and not an executable compliance engine.

## 1. Design rule

A jurisdiction pack is a versioned collection of source-attributed process steps, applicable conditions, effective dates, authoritative handoffs and test cases. It is not a list of static threshold values embedded in UI code.

Every rule/step must carry:
- exact jurisdiction and activity scope;
- relevant entity/operating form;
- authoritative publisher and source URI;
- effective-from and (where known) effective-until date;
- retrieved-at time and source-content digest;
- applicability predicates and exceptions;
- required evidence and who can issue/verify it;
- reviewer and review status;
- next review date and expiry policy;
- unsupported cases and escalation to a qualified professional.

When the current source is unavailable, ambiguous, stale, conflicting or outside scope, the result is unknown or needs_advice, never "compliant". A passed checklist means only that listed evidence was captured or checked under the specified procedure.

## 2. Business forms and registration

CIPC/BizPortal is an existing statutory route. CIPC's public materials describe company registration, name reservation, co-operative registration, annual returns, tax services, UIF and Compensation Fund registration, B-BBEE certificates, domain registration and initiation of a business-bank-account process through BizPortal. CIPC eServices notes that some entity types and customised MOIs have different processes.

Launchpad behaviour:
1. Ask what activity is conducted, by whom, where and at what scale before suggesting an entity route.
2. Distinguish an individual conducting business, partnership, co-operative, private company, non-profit company and regulated/professional forms. Do not automatically recommend incorporation.
3. Show the CIPC/BizPortal path where it applies; preserve entered facts and handoff receipt, but do not claim registration until an authoritative CIPC result is obtained and verified.
4. Explain that name reservation, incorporation, annual returns, director changes and tax registrations are distinct processes.
5. Support pre-registration planning and record-keeping. Do not label an unregistered activity as a CIPC-registered entity.
6. If business form or liability consequences are unclear, route to an attorney/accountant/co-operative development advisor.

Sources:
- https://www.cipc.co.za/?page_id=149
- https://eservices.cipc.co.za/Default.aspx
- https://www.cipc.co.za/?page_id=3804
- https://www.bizportal.gov.za/about_bizportal.aspx

## 3. SARS tax profile — source-pinned and effective-dated

Tax rules differ by entity, activity, transaction, registration status and effective date. Launchpad should record tax status and surface official steps, not determine treatment from turnover alone.

### VAT facts checked for this profile

SARS states that, from 1 April 2026, compulsory VAT registration applies when taxable supplies exceed R2.3 million in any consecutive 12-month period, or where a written contractual obligation makes that level likely to be exceeded. Voluntary registration is generally available when taxable supplies exceed R120,000 in a prior 12-month period, subject to SARS rules and exceptions. SARS also says compulsory registration applications must be made within 21 business days after the threshold is or will be exceeded. The current general VAT rate is 15%.

These facts are not sufficient to determine whether a specific enterprise must register. The app must:
- distinguish turnover from taxable supplies;
- use consecutive 12-month periods rather than an arbitrary financial-year total;
- flag written contracts and expected supplies;
- represent exempt/zero-rated/standard-rated treatment separately;
- show exceptions and the SARS source;
- require professional review where activity or eligibility is unclear;
- never calculate an actual VAT liability until a reviewed tax profile and transaction classification exist.

Sources:
- SARS — new VAT registration threshold (updated 16 April 2026): https://www.sars.gov.za/faq/what-is-the-new-threshold-for-vat-registration/
- SARS — Register for VAT: https://www.sars.gov.za/types-of-tax/value-added-tax/register-for-vat/
- SARS — VAT and who must register: https://www.sars.gov.za/faq/what-is-vat-and-who-needs-to-register/

### Turnover Tax

SARS states that from 1 April 2026 the Turnover Tax qualifying turnover ceiling increased to R2.3 million and the first R600,000 of taxable turnover is tax-free under the published schedule. Eligibility depends on additional statutory conditions; turnover alone does not establish eligibility. Turnover Tax is based on turnover, not profit, and its relationship to VAT and other taxes must be reviewed for the exact taxpayer.

Launchpad must show the SARS eligibility route and ask the business or tax practitioner to confirm status. It must not assume Turnover Tax is always simpler or more advantageous.

Source: https://www.sars.gov.za/Types%20of%20Tax/Turnover%20Tax/

### Employer and payroll obligations

Maintain separate jurisdiction steps for PAYE, UIF, Skills Development Levy, COIDA/Compensation Fund and relevant employment obligations. Applicability depends on employees, remuneration, entity and current thresholds. Do not hardcode payroll thresholds from this static profile. Refer to current SARS and Department of Employment and Labour sources, record employer evidence and use a qualified payroll/accounting provider for calculations and returns.

## 4. Government supplier registration

The Central Supplier Database (CSD) is the government's consolidated supplier information source. The official registration guide identifies user activation/OTP, supplier identity, contact, industry classification, address, tax, director/member, association, commodity and B-BBEE fields, with registration completed when a supplier number and unique reference are assigned.

Launchpad behaviour:
- provide a readiness checklist and explain what source documents may be required;
- link to the official CSD workflow;
- import/record the resulting supplier number/reference only from user-supplied documents or an authorized verification interface;
- distinguish profile prepared, submitted, CSD number received and current details verified;
- do not guarantee tender eligibility.

Sources:
- https://secure.csd.gov.za/Home/RegistrationProcess
- https://www.gov.za/faq/finance-business/how-do-i-register-central-supplier-database-government

## 5. Enterprise and development support

On 1 October 2024, sefa, Seda and the Co-operative Banks Development Agency were combined into the Small Enterprise Development and Finance Agency (SEDFA). Its published mandate combines financial and non-financial support for MSMEs and co-operatives.

SEDFA describes non-financial support such as training, coaching, incubation, market access and export readiness, plus supplier development and Empretec. Its TREP page currently advertises finance of up to R3 million per business; fixed-rate debt pricing of 5% for loans up to R1 million and 8% for facilities above R1 million up to R3 million; terms up to 60 months; a moratorium of up to 6 months subject to cash flow; and a blended structure of 60% loan with a grant of up to 40% determined by SEDFA's grant scorecard. The page lists township/rural sectors including automotive, retail, food and artisan enterprises and also describes wider access including digital, green-economy, creative and tourism sectors. This is a dated public-programme snapshot, not a funding offer: actual eligibility, programme availability, approved amount, final rate, grant portion and conditions remain SEDFA decisions. Programme limits, rates and windows can change; do not cache them as evergreen facts.

Launchpad behaviour:
- route by actual business stage and constraint;
- show current eligibility criteria, source date, required documents, application window, public programme terms and official application link;
- distinguish referral, application, acknowledgement, decision, approval, contract and disbursement;
- never promise a grant or loan; do not create a parallel credit decision;
- obtain consent before sharing data with SEDFA or another provider.

Sources:
- https://www.sedfa.org.za/about-sedfa/
- https://www.sedfa.org.za/business-development/
- https://www.sedfa.org.za/trep/
- https://www.sedfa.org.za/technology-programme/

## 6. Municipal and sector requirements

Municipal land-use, zoning, trading, signage, health, fire, occupancy, environmental and business-specific licensing requirements vary by municipality, activity, site and operating model. National company registration is not a municipal operating permit.

For food enterprises, national Food Control Regulations include R638 general hygiene requirements for food premises and transport, but municipal health processes, premises applicability and exact activity must be checked. Automotive repair, construction, transport, health-adjacent work, financial services and other regulated activities require separately reviewed source packs.

Each pack must include municipality/authority, activity/premises applicability, required permit and issuer, inspection/renewal/expiry, source version/effective date, and escalation path.

## 7. Identity, privacy and lawful data exchange

- Use Identity/lawful-identity references for person and organization evidence; do not equate a Mycelix organization record with CIPC legal status.
- Do not expose ID numbers, director details, tax numbers, bank account numbers, payroll data or beneficial-ownership details in public DHT records.
- Use purpose-bound, revocable access for funders, JDA, buyers, accountants and support providers.
- Retain source and verification method; a screenshot or hash alone does not prove current validity.
- Keep business documents confidential by default; share a narrow claim rather than an entire evidence folder.
- Audit disclosure, correction, expiry and revocation.

## 8. Source maintenance and acceptance

This v0.1 profile is not an API integration. It is a reviewed source map and contract for future versioned adapters.

Required tests:
1. VAT boundary below/at/above R2.3m using rolling 12-month taxable-supply totals and explicit classification.
2. Voluntary VAT case above R120,000 without assuming every condition.
3. Turnover Tax profile with an unmet eligibility condition; result remains needs_advice.
4. CIPC registration submitted but no authoritative response; legal status remains pending/unknown.
5. CSD profile partially completed; supplier readiness is not represented as registered.
6. Municipal permit source expired/missing; operating permission remains unknown.
7. A source rule is superseded; historical advice remains linked to its old version and current checklist is re-evaluated.
8. User revokes consent for a support referral; no new disclosure occurs.
9. Cross-jurisdiction or regulated activity outside scope; result is needs_advice.

Before production, a South African attorney/accountant and relevant municipal/sector specialist must review the applicable packs. This is a technical design specification, not legal, tax or financial advice.
