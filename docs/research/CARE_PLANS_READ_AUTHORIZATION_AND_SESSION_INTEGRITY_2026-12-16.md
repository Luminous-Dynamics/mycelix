# Care-Plans Read Authorization and Session Integrity Addendum

**Date:** 2026-12-16  
**Status:** source-added / exact-head CI pending  
**Canonical home:** `mycelix-commons/zomes/care-plans`

## 1. Read-side application authorization

A source audit found that the care-plans coordinator exposed broad list and session endpoints:
- `get_all_care_plans` walked the global AllPlans index without caller filtering;
- `get_plans_by_type` returned every plan under a care-type anchor;
- `get_plan_sessions` returned sessions for an arbitrary plan hash without checking whether the caller was a recipient or assigned caregiver.

The latest branch patch adds a shared `can_read_plan` predicate: caller is the plan's recipient or an explicitly assigned caregiver. It applies to:
- global plan listing;
- plan-by-type listing;
- direct plan-session retrieval;
- caregiver-session retrieval after verifying that the caller remains assigned to the referenced plan.

Recipient and caregiver index queries additionally verify each fetched record's actual recipient/caregiver fields rather than trusting that the link alone proves membership. The new test covers recipient/caregiver allow and outsider deny.

**Limit:** these checks constrain the coordinator's read APIs. They do not create confidentiality for the underlying DHT entries. CarePlan and CareSession are currently public entries; a peer with the ActionHash may still retrieve those records through general Holochain DHT APIs. Public indexes and link metadata may also reveal relationship structure. Do not describe this patch as a privacy or encryption fix.

## 2. Write-side integrity for service sessions

Previously, coordinator `log_session` checked that the submitted caregiver was assigned to the plan and the plan was active. The integrity `validate_create_session` callback only checked the session's field shape, caregiver == action author, finite positive hours, notes/task bounds and end > start. It did not resolve the referenced `plan_hash`.

The latest branch patch separates the pure field validator from the dependency-aware integrity wrapper. The wrapper loads the referenced plan with `must_get_valid_record`, rejects wrong entry types, then checks:
- the plan is Active;
- the session caregiver is in the plan's immutable caregiver list;
- session start does not predate plan creation.

This moves the key plan-assignment invariant out of the coordinator-only guard and into the integrity validation path. Holochain missing dependencies defer validation; a resolved non-CarePlan target is rejected.

New pure negative-control tests cover assigned caregiver on active plan (allow), unassigned caregiver (deny), inactive plan (deny), and session before plan creation (deny). Existing session field-shape tests now call the pure field helper so no fake dependency is assumed.

## 3. Remaining privacy migration (P0)

Do not simply flip public entry definitions to private without designing how validators, DHT dependencies and authorized readers receive the data. The migration should be versioned and backwards-compatible:
1. Introduce a new encrypted CarePlan version whose public envelope contains only minimum routing metadata and opaque encrypted payload/ciphertext digest.
2. Store keys under a person-controlled authorization model; recipient can authorize/deauthorize specific caregivers and independent verifiers with purpose and expiry.
3. Avoid permanent public recipient-to-caregiver and plan-to-session linkability. Replace public broad indexes with privacy-preserving, scoped lookup/opaque handles where feasible.
4. Keep correction/contest, revocation and key-rotation events append-only; revocation prevents future disclosure, not retrieval of plaintext already copied by a peer.
5. Migrate old public records by marking them `legacy_public`; do not claim historical erasure or retroactive confidentiality.
6. Provide assisted/offline recovery paths and accessible formats; lack of smartphone or digital identity must not block support.
7. Threat-model validators and network authorities: if validators must inspect data, they need an explicit minimum disclosure or cryptographic proof design, not a blanket promise that public DHT data is private.

## 4. Validation gates

- Exact-head rustfmt, care-plans coordinator/integrity tests and aggregate Commons tests pass.
- Multi-conductor tests prove non-participants cannot retrieve protected data through the new API paths.
- Direct generic DHT retrieval is tested and documented as a known exposure until encrypted migration is complete.
- Session creation from non-assigned caregiver and inactive plan is rejected by integrity validation, not merely by coordinator logic.
- Metadata/linkability review evaluates recipient, caregiver, type and session indexes.
- Key lifecycle, consent revocation, migration/recovery and accessibility tests pass before real sensitive data is stored.

**No live deployment is qualified by this addendum.** Application read filtering is a defence-in-depth measure, not a substitute for private data architecture.
