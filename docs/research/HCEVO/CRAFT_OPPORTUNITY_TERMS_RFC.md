# RFC: Versioned opportunity terms for Mycelix Craft

**Status:** proposed; research contract only
**Version:** 0.1-draft · 16 December 2026
**Tracking:** Mycelix issue #6906

## Problem statement

Craft stores a public JobPosting with SalaryRange { min, max, currency }. The coordinator maps a complete pair of salary bounds to SAP; if either is absent it writes 0..0 SAP. The integrity check presently validates only a non-empty title. This makes it difficult to distinguish an undisclosed range, an explicitly unpaid opportunity, a missing field, a zero amount or a different form of compensation. SAP is a community token designation, not a universal legal-currency or wage basis.

The existing public entry should not be mutated in place. This RFC proposes a versioned sidecar.

## Proposed sidecar: OpportunityTermsV1

OpportunityTermsV1 references the existing posting action hash and carries a version, canonical terms digest and the public terms needed for an informed decision. It does not contain applicant data or participant survey responses.

Required dimensions:

1. **Opportunity identity:** posting action hash, terms version, terms digest, publication state and jurisdiction.
2. **Role character:** employee, independent contractor, paid or unpaid apprenticeship, paid internship, volunteer, mutual aid, cooperative member or bounded learning project.
3. **Work scope:** expected outcomes, deliverables, whether work is essential to ongoing operations and the source of the need.
4. **Time:** minimum and maximum expected hours per week, schedule-control model, on-call expectations and whether training/verification time is included.
5. **Compensation:** disclosure state; component type; amount/range; ISO currency; pay basis/period; variable terms; payment timing; reimbursements; and separate non-cash instruments.
6. **Worker data:** categories collected, purposes, controller/access roles, retention, third-party sharing, access/correction/deletion routes.
7. **Algorithmic management:** whether algorithms affect recommendation, ranking, eligibility, task allocation, scheduling, performance monitoring, pay or discipline; notice; reasons; human review; contest path.
8. **Safeguards:** safety information, accommodations, grievance/appeal, exit rights, no retaliation and a specific rationale for volunteer/unpaid work.
9. **Review state:** legal/labor review status, reviewer scope and date. This documents review; it is not a platform-issued legal-compliance certification.

## Compensation semantics

The schema must not infer cash value from SAP, MYCEL, time credits or mutual credit. Represent each as a distinct component with instrument type and issuer. A paid role requires an explicit, positive monetary component and a disclosed currency/basis. An open opportunity cannot use undisclosed compensation. An explicitly unpaid opportunity must identify its role basis, rationale, expense policy, time bound, exit route and confirmation that it is not replacing essential paid work. Jurisdiction-specific legality requires qualified local review; software must not decide legal status.

Do not collapse wage, contract fee, stipend, profit share, equity, expense reimbursement, community credit and time credit into one opaque total-compensation value.

## Algorithmic management and matching

Disclose when software is used for ranking, filtering, task allocation, scheduling, productivity/performance monitoring, pay setting or disciplinary recommendations. Where used, provide a meaningful explanation, human review and contest route.

This is not a hiring model. HCEVO worker/beneficiary evidence, social contribution, meaningfulness, productivity, time sovereignty and evidence grades are prohibited as person-level matching or adverse-decision inputs.

Craft's existing rank_jobs logic remains separate. A future audit should test skill/education/credential contributions, missing-data exclusion, threshold/tie sensitivity, candidate explanations, user-controlled filters, appropriately governed disparate-impact evaluation, correction, challenge and human review. No ranking change is proposed here.

## Versioning and application acceptance

Terms are append-only by version. A material change creates a successor version; do not rewrite an accepted version. Acceptance binds the posting action hash, terms version, terms digest, acceptance timestamp, authority/consent references and a re-consent rule. A changed digest invalidates prior acceptance for the new terms. Existing applications without versioned terms remain legacy/unverified; do not invent defaults.

## Migration sequence

1. Freeze the schema and positive/negative fixtures.
2. Add a read-only adapter from current JobPosting to legacy_terms_unverified. Never translate 0..0 SAP into wage, volunteer or undisclosed status without explicit legacy_unknown state.
3. Add OpportunityTermsV1 as a new entry type/link, preserving JobPosting fields.
4. Add coordinator functions to create, supersede and fetch terms; validate immutable digest/version binding.
5. Add ApplicationTermsAcceptanceV1 bound to the exact terms hash.
6. Add migration, replay, retention/deletion and multi-agent tests.
7. Only then expose terms in the Craft UI.

## Minimum negative tests

- Missing/partial salary converted to 0..0 and treated as disclosed pay.
- SAP/time-credit-only compensation represented as legal cash wages.
- Open role with undisclosed compensation.
- Reversed, negative or non-finite ranges.
- Missing maximum time commitment.
- Unpaid volunteering substituting for essential paid work.
- Algorithmic eligibility/ranking without notice or contest route.
- Covert keystroke/screenshot/webcam/audio/private-message/continuous-location collection.
- Acceptance bound to stale or changed terms digest.
- HCEVO worker-value/meaningfulness/social-contribution feature used in candidate ranking.

## Non-goals

Legal advice or automated labor-law determination; universal job-quality score; worker-worth/employability scoring; automatic matching/allocation; publication of private worker/applicant data; a new currency or claim that community credits replace wages.
