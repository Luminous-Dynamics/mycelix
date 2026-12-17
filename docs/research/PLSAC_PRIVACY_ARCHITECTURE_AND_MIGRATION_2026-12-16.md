# PLSAC Privacy Architecture and Migration Plan

**Status:** design proposal; not an implementation or privacy certification  
**Repository:** `Luminous-Dynamics/mycelix`  
**Canonical implementation home:** `mycelix-commons`  
**Scope:** CarePlan, CareSession, consent, provider access, continuity transfer, and related indexes

## 1. Executive decision

Do not treat a Holochain private-entry annotation as a complete care-data privacy solution. The design must account for the full observable surface: source-chain actions, public DHT entries, links and link tags, public indexes, signals, remote zome-call responses, logs, backups, exports, and the people or devices that receive plaintext.

The preferred direction is a **person-controlled, selectively disclosed care record**:

1. Keep detailed support plans, schedules, notes, tasks, and sensitive instructions local to the person or in an explicitly chosen encrypted storage boundary.
2. Share only the minimum opaque locator and policy metadata required to discover an authorized workflow.
3. Deliver plaintext only after a current, purpose-bound authorization check and an authenticated recipient session.
4. Make every disclosure a separately auditable event; a prior grant does not imply unlimited future access.
5. Make revocation stop future disclosures and invalidate future access paths; do not claim that it can erase plaintext already seen, copied, exported, backed up, or published.
6. Preserve equivalent assisted, paper, telephone, and in-person pathways. A smartphone, digital identity, or continuous connectivity must not be a condition of receiving support.

This should be implemented as a migration with explicit compatibility gates, not as an in-place visibility flip.

## 2. Holochain-specific threat model

Holochain's documented data model distinguishes private source-chain entries from public entries shared through the DHT. Importantly, source-chain actions remain public even when an entry's payload is private. Public links and their tags are also shared metadata. Therefore:

- A private entry protects its payload from ordinary DHT publication; it does not make the existence, author, timing, or action metadata of the write invisible.
- A public link, tag, index, or signal can disclose sensitive relationships even if the target payload is private or encrypted.
- Private entries are local to the author. They are not automatically a shared multi-party record for a recipient, provider, or support network.
- Remote zome calls and capability grants are an access path that must be explicitly scoped and checked; they are not a substitute for domain consent, recipient authentication, purpose limitation, or disclosure auditing.
- Holochain validation is deterministic and peer-verifiable. It is appropriate for structural and authorization invariants encoded in the operation's dependencies, but it cannot independently determine whether a care service was genuinely delivered or whether a contested human account is true.

Sources: Holochain documentation on [DHT visibility](https://developer.holochain.org/concepts/4_dht/), [working with data and privacy](https://developer.holochain.org/build/working-with-data/), [validation](https://developer.holochain.org/build/validation/), and [DHT operations](https://developer.holochain.org/build/dht-operations/).

## 3. Data classification

| Class | Examples | Default treatment |
|---|---|---|
| Directly identifying | name, address, phone, agent-to-person mapping | Off-DHT; separately protected identity vault |
| Highly sensitive support content | instructions, health details, personal routines, session notes, safety needs | Person-controlled encrypted payload; disclose by purpose and field |
| Operational coordination | availability window, service category, locality, requested support | Minimized, coarse-grained, short-lived; avoid public linkage to identity |
| Consent and authority | grantor, delegate, recipient, purpose, scope, expiry, revocation | Signed, versioned policy record; public only to the minimum extent necessary |
| Evidence and recourse | service event, attestations, correction, contest, appeal | Append-only, linked by opaque identifiers; separate allegation from finding |
| Public aggregate | service counts, response-time distributions | De-identified with minimum cohort and re-identification controls |

Classification is contextual: a time window, service category, or locality can become identifying when combined with other records.

## 4. Recommended record topology

### 4.1 Person-controlled record

The person's detailed plan is the authoritative expression of their preferences and instructions. A caregiver-authored draft remains a proposal until the person accepts it, or a valid, explicitly scoped representative acts under a separately recorded authority basis.

### 4.2 Disclosure broker

A narrow coordinator API should:

1. authenticate the caller;
2. resolve the person's current authority and delegation state;
3. evaluate purpose, recipient, field scope, operation, and expiry;
4. reject stale, revoked, ambiguous, or unavailable authority;
5. return only the authorized projection;
6. append a disclosure receipt containing the policy version, recipient, purpose, fields disclosed, time, and request correlation ID.

The broker must fail closed when authority cannot be resolved. An unavailable network must not be silently interpreted as consent.

### 4.3 Recipient-side receipt

The recipient should receive a minimal receipt proving what was disclosed and under which grant. It should not contain the underlying care content. A receipt is evidence that a disclosure operation occurred, not proof that the recipient read, understood, or complied with the data.

### 4.4 Encrypted shared payloads

Where multi-party availability is required, evaluate envelope encryption: a random per-object data key encrypts the payload; separately wrapped key material is issued to each authorized recipient. Key rotation and recipient removal must be designed before deployment. Encryption does not conceal all metadata and cannot claw back plaintext or keys already obtained.

Avoid stable public identifiers, direct agent-to-person links, precise schedules, care categories, or sensitive text in public link tags. Use opaque, purpose-specific identifiers and short-lived discovery metadata only where necessary.

## 5. Consent and authority state machine

Consent is not a boolean. Model each grant as an immutable version with:

- grantor and the authority basis under which they act;
- recipient identity or tightly defined recipient role;
- purpose and permitted operations;
- exact data classes/fields and object scope;
- start, expiry, and review conditions;
- delegation constraints and whether onward disclosure is prohibited;
- status: proposed, active, suspended, revoked, expired, superseded, or contested;
- human-readable explanation and accessible confirmation channel;
- signed grant, amendment, and revocation receipts.

A caregiver, family member, household member, or community coordinator does not gain authority merely from a relationship label. Substitute decision-making must carry its own legal or person-authorized basis, scope, duration, and review path.

For each access, evaluate the latest known grant version. If the latest version cannot be established, return no sensitive data and surface a recoverable error. Do not cache a positive authorization indefinitely.

## 6. Migration plan

### Phase 0 — Stop expanding exposure

- Do not add new public CarePlan/CareSession payload fields.
- Do not create new broad listing or search endpoints for sensitive records.
- Inventory every entry type, link type, link tag, index, signal, remote call, log, fixture, export, backup, and frontend cache.
- Identify existing published data and all consumers before changing semantics.

### Phase 1 — Establish new private-by-default types

- Introduce versioned private person-controlled plan payloads.
- Separate public/minimal routing metadata from sensitive content.
- Add explicit disclosure receipts and consent-version records.
- Keep legacy readers available only behind an explicit migration policy; never silently reinterpret old public data as private.

### Phase 2 — Dual-write only non-sensitive migration metadata

- New writes use the new schema.
- Migration records contain opaque references and migration state, not copied sensitive content.
- Reconcile per-person mappings with the person or a valid representative.
- Provide manual/offline reconciliation where the person cannot use the application.

### Phase 3 — Controlled migration and compatibility

- Migrate only with a documented authority basis and recipient confirmation.
- Preserve original records as historical evidence; mark them superseded where appropriate.
- Remove public discovery links and stop serving sensitive fields from legacy query paths.
- Rotate keys where encrypted data was previously shared under broader access.
- Do not promise retroactive erasure from peers, backups, exports, or recipient devices.

### Phase 4 — Enforce and monitor

- Disable legacy broad reads after migration coverage is measured and reviewed.
- Add continuous negative authorization tests and disclosure auditing.
- Conduct independent privacy and security review before live sensitive data.
- Retain a rollback plan that does not re-expose old public data by default.

## 7. Required adversarial tests

1. Non-party cannot read any sensitive field by guessing an action hash.
2. Former caregiver cannot read after removal, expiry, or revocation.
3. Delegated access cannot exceed the grantor's authority or the delegation's scope.
4. A stale replica or unavailable consent dependency fails closed.
5. Public links, tags, signals, and error messages do not reveal care category, precise schedule, or identity mapping.
6. A recipient cannot enumerate another person's plans through broad index endpoints.
7. A disclosure receipt cannot be replayed as an access token.
8. A revoked grant does not authorize a new disclosure, while the system accurately communicates that previously disclosed plaintext cannot be recalled.
9. A person can exercise access, correction, revocation, and recourse through a non-digital assisted path.
10. Logs, crash reports, analytics, and test fixtures contain no plaintext care notes or direct identifiers.
11. Migration does not convert historical public records into a false claim of retroactive privacy.
12. Consent changes are versioned and concurrent changes resolve deterministically without last-writer-wins authority escalation.

## 8. Non-compensatory release gates

A privacy release must not be approved on the basis of a weighted average.

- **Zero unauthorized disclosures** in the defined adversarial test suite.
- **Zero public sensitive payloads** in all new write paths.
- **Zero authority escalation** through relationship labels, stale grants, or delegated grants.
- **100% disclosure receipt coverage** for sensitive read operations.
- **100% negative-control rejection** for revoked, expired, out-of-scope, and unknown authority cases.
- **No unresolved high-severity privacy findings** from independent review.
- **No digital-only dependency** for essential access, consent, or recourse.
- **Migration completeness reported by cohort and data class**, with unknowns shown explicitly rather than counted as migrated.

These are proposed gates, not achieved measurements.

## 9. Interoperability without surrendering control

Map concepts to HL7 FHIR CarePlan, Consent, Task, Provenance, and AuditEvent where interoperability is needed. Treat FHIR as an exchange model, not as proof that a receiving system enforces consent correctly. The HL7 Consent specification explicitly distinguishes consent metadata/derivatives from the legally operative directive and describes lifecycle/versioning options. Build an adapter that preserves Mycelix authority semantics and carries the minimum necessary fields.

The WHO digital public infrastructure guidance emphasizes person access to portable records and meaningful consent, including assisted, delegated, and non-digital pathways. WHO ICOPE's 2025 second edition provides an adjacent person-centred care pathway reference; it is not a software security standard.

References:
- [HL7 FHIR CarePlan](https://hl7.org/fhir/careplan.html)
- [HL7 FHIR Consent](https://hl7.org/fhir/consent.html)
- [HL7 FHIR Provenance](https://build.fhir.org/provenance)
- [WHO digital public infrastructure for health](https://worldhealthorganization.github.io/smart-ra/en/dpi-h-ra/)
- [WHO ICOPE, second edition (2025)](https://www.who.int/publications/i/item/9789240103726)

## 10. Decision

Proceed with a privacy threat model, inventory, new private-by-default data model, and disclosure-broker prototype. Do not flip existing entry visibility or claim the current care zomes are privacy-safe until the complete data surface, migration, access paths, and historical exposure have been independently reviewed.
