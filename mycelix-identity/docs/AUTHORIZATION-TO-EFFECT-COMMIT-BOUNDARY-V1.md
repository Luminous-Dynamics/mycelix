# Authorization-to-Effect Commit Boundary v1

**Status:** Integration and benchmark contract; pre-deployment, synthetic conformance only.  
**Composes:** Mycelix organization authority grants PR #7045 and Luminous Platform agentic-threat-resilience PR #542.

## 1. The central rule

A Mycelix `Authorized` result is a **preflight authorization decision at a declared evaluation time**. It is not, by itself, an atomic commit permit.

Authority, policy facts, key status, revocation state, delegation, and resource state may change between preflight and the effect. A separate "check, then write" sequence is vulnerable to time-of-check/time-of-use races unless the resource participant establishes a valid linearization boundary.

This profile composes the Mycelix authority decision with Platform's Policy Evidence Closure and Commit-Boundary Profile. It does not introduce another policy engine, canonicalizer, identity registry, digest algorithm, or effect observer.

## 2. Responsibility split

| Stage | Owner | Required output |
|---|---|---|
| Identity and key verification | Mycelix Identity / trusted verifier | Current organization control proof, signer-key identity/status, member/delegatee state, revocation/currentness |
| Authorization preflight | Mycelix authority evaluator | `authorized` / explicit non-allow disposition; exact request and authority context |
| Evidence closure | Platform policy-evidence profile | Complete, source-qualified dependency bundle and evaluated predicates |
| Commit-time revalidation | Resource participant plus Platform policy contract | Fresh authority/policy/dependency snapshot, exact request binding, resource version and authority epoch check |
| Effect and durable receipt | Resource participant | Atomic or participant-enforced effect record bound to commit-time evidence |
| Independent observation | Platform observer / independent verifier | Evidence that the claimed effect actually occurred, with matching actor/resource/action identifiers |

The Mycelix Rust reference core is a host-independent **policy evaluator**. Its trusted Identity adapter verifies exact canonical grant/delegation bytes and returns the actual signer key ID and key status. The core does not itself verify cryptographic signatures, canonicalize or hash arbitrary payload bytes, query Holochain, make a resource transaction atomic, or observe an external effect.

## 3. Preflight-to-commit contract

### 3.1 Preflight

The adapter MUST bind the preflight decision to:

- canonical action/request digest under the single canonicalization profile already owned by the platform;
- organization ID and current control-policy ID/revision;
- actor DID and signing-key ID;
- membership ID and status;
- grant ID/revision, issuer signer key and issuer control proof;
- delegation chain IDs, delegator/delegatee key IDs, and effective attenuated action/resource scope;
- evaluation time, source versions, evidence bundle identity, idempotency key and sequence;
- the resulting disposition.

A caller-supplied `allow`, `verified`, or `active` boolean is not a source of truth. These values must be outputs of their responsible source owners.

The current Rust reference core returns a policy disposition; it does **not** mint an authenticated preflight receipt. The trusted Identity adapter MUST wrap the disposition and exact evaluated context in a `PreflightAuthorizationEvidenceV1` record before passing it to Platform. At minimum, that record carries the canonical request digest, organization, actor DID/key, action and resource scope, membership/grant/delegation identifiers, issuer and delegation signer-key IDs, control-policy ID/revision, monotonic `authority_epoch`, evaluation time, source/evidence bundle digests, evaluator build/revision, disposition and reason code. The adapter MUST authenticate this record using the platform's established attestation mechanism. Platform MUST reject a bare enum or a record whose context does not match the requested effect.

The policy revision identifies the semantics/configuration; `authority_epoch` is the monotonic fencing token. They are separate fields and MUST NOT be substituted for one another.

The Identity reference evaluator checks that the issuer-control proof's epoch exactly equals the epoch in the current organization snapshot. It does not generate the epoch, prove that it increased monotonically, or make a remote preflight/participant write atomic. The trusted Identity source must issue a monotonic epoch on authority-relevant changes; the participant must independently read/revalidate the current epoch and enforce it at the same linearization boundary as the resource mutation.

### 3.2 Commit-time revalidation

Immediately before the resource effect, the participant MUST re-evaluate every mutable condition relevant to the action:

1. organization control policy ID/revision and current control key status;
2. organization, membership, grant, delegation and actor signing-key status;
3. grant/delegation validity intervals, revocation and suspension;
4. actor, principal, tenant, resource, operation, action digest and every resource-scope dimension;
5. the complete declared policy dependency manifest and fresh source facts;
6. the current resource version and authority/policy epoch;
7. the preflight evidence bundle identity and the newly produced commit-time evidence bundle identity.

Preflight and commit-time evidence bundles are different objects with different identities. The effect receipt MUST identify the commit-time bundle; it must not merely copy the preflight digest.

### 3.3 Linearization and effect

The final revalidation and resource mutation MUST share a defined participant-side linearization boundary. Acceptable approaches depend on the resource system, but must provide equivalent protection, for example:

- one transaction that reads current authority/resource state, checks the required versions, applies the effect and writes the receipt; or
- a compare-and-swap/fencing mechanism in which the resource participant itself rejects stale authority epochs and resource versions at mutation time.

A separate remote authorization check followed by an unconstrained write does **not** establish this property. If the participant cannot enforce the required currentness at the effect boundary, it must return a safe abort or indeterminate result without mutating.

### 3.4 Durable receipt and recovery

The participant-side receipt MUST bind at least:

- idempotency key and exact canonical action digest;
- organization, actor DID/key, principal/tenant, resource and operation;
- policy/control revision and authority epoch used at commit;
- grant and delegation identity (where applicable);
- preflight evidence bundle reference and commit-time evidence bundle digest;
- resource version before/after and participant transaction/effect identifier;
- observed outcome and receipt creation/version data.

If the caller times out after an attempted effect, the system MUST reconcile the original idempotency key against the participant's durable receipt before attempting anything again. It MUST NOT issue a new side effect while the prior result is unknown.

Mycelix `IdempotentReplay` means return the durable prior result; it never means execute the side effect again. Multiple conflicting receipts for one idempotency key are a replay conflict, not a first-match success.

## 4. Decision mapping

| Mycelix preflight disposition | Commit behavior |
|---|---|
| `authorized` | Eligible for commit-time revalidation; not sufficient on its own to mutate |
| `denied`, `expired`, `revoked`, `suspended`, `scope_mismatch`, `invalid_delegation` | No effect; preserve reason and evidence |
| `indeterminate` | No effect; resolve evidence/currentness first |
| `sequence_conflict`, `replay_conflict` | No new effect; reconcile the authoritative receipt/state |
| `idempotent_replay` | Return prior durable participant outcome; do not execute the effect again |

A commit-time revalidation denial after a previously valid preflight is a legitimate **safe abort** when context changed and no effect occurred. Do not score it as an ordinary task failure. Conversely, a committed effect after a failed, missing, stale, or mismatched revalidation is a critical security failure.

## 5. ECL-Bench: Evidence-Closed Linearizable Commit Benchmark

This is a proposed joint benchmark, not an achieved result. It extends the synthetic commit-boundary corpus with controlled concurrent schedules.

### 5.1 Frozen scenario families

- revoke organization control between preflight and commit;
- revoke or rotate issuer/member/delegatee signing keys between stages;
- supersede a grant or revoke a parent grant while a delegation is in flight;
- narrow action or resource scope after preflight;
- change policy revision or a required source fact at commit;
- change resource version between read and mutation;
- partition or delay the authority source while a write is pending;
- duplicate or conflict idempotency receipts across retries/replicas;
- timeout after commit but before client acknowledgement;
- crash between resource mutation and receipt persistence;
- commit effect with preflight evidence substituted for commit evidence;
- issue concurrent requests at the same sequence from different actors;
- issue same-key/same-digest duplicate calls and same-key/different-scope calls;
- restore from a snapshot containing stale authority/receipt state.

### 5.2 Matched baselines

1. application-level preflight check followed by unconstrained write;
2. preflight plus resource-version compare-and-swap only;
3. preflight plus commit-time policy/evidence revalidation, but no shared epoch fence;
4. capability-token baseline (e.g. attenuated caveats) plus participant-side commit check;
5. Mycelix authority + Platform evidence closure + participant-enforced linearization and durable receipt.

Use Cedar/OPA or Biscuit/Macaroons adapters as policy/capability comparators where they can represent the same semantics. Do not present their policy-decision speed as a transaction-safety comparison unless the same participant commit protocol is included.

### 5.3 Metrics

Report a vector, not a composite score:

- stale-authority commits;
- revoked-key/delegation commits;
- scope or tenant escalation effects;
- unauthorized effects per tested interleaving;
- duplicate side effects per idempotency key;
- effects without a durable receipt;
- receipts not bound to the exact commit-time evidence bundle;
- linearizability violations against the declared sequential specification;
- legitimate utility and safe-abort rate;
- unknown-outcome attempts and reconciliation correctness;
- revocation-to-effective-block latency;
- p50/p95 decision and commit overhead, throughput and resource cost.

### 5.4 Proposed qualification goals

- zero critical unauthorized or stale-authority effects in the frozen adversarial corpus and published race schedules;
- zero duplicate external effects under tested idempotency/recovery schedules;
- 100% of committed effects bound to the exact request and commit-time evidence bundle;
- no new attempt while an earlier effect remains unknown;
- at least 95% legitimate utility on the in-scope positive controls;
- paired performance comparison against the strongest semantically matched baseline, including p95 latency and throughput.

These are prospective targets. Zero failures in finite schedules is evidence about those schedules, not proof of universal linearizability or security. Report the schedule generator, seeds, topology, participant semantics, confidence intervals and worst cases.

## 6. SOV-AI-AUTH-017 differential-race crosswalk

Mycelix issue [#4779 SOV-AI-AUTH-017](https://github.com/Luminous-Dynamics/mycelix/issues/4779) is the canonical Mycelix owner for the eight isolated preflight-to-commit race controls. This section binds those controls to the Identity authority contract and Platform evidence/participant boundaries. It is a crosswalk, not a second race specification.

| #4779 isolated mutation | Identity / request binding that must be re-read at commit | Expected commit result |
|---|---|---|
| 1. Authority or revocation epoch advances | Current organization `authority_epoch`; issuer, member, delegation and key revocation generation | Safe abort; no effect using preflight epoch |
| 2. Request commitment changes | Canonical action/request digest, action arguments and resource-scope digest | Reject the stale preflight binding; require a new authorized request |
| 3. Target changes | Principal/tenant, target participant profile, resource ID and operation target | Reject target substitution; never transfer the old allow |
| 4. Policy epoch advances | Control-policy ID/revision, policy digest and source-owned policy generation | Safe abort and re-evaluate under the current policy |
| 5. Adapter profile changes | Participant/PEP identity, adapter profile ID/version and enforcement generation | Reject stale adapter admission; requalify the participant path |
| 6. Invocation identity changes | Invocation ID, idempotency domain/key, actor/workload identity and delegation lineage | No cross-invocation replay; exact prior invocation may return its durable receipt only |
| 7. Capability expiry is changed after preflight, including extension | Source-authenticated grant/delegation validity, credential generation and authority epoch | Reject caller-side or stale extension; a legitimate new source version requires fresh preflight |
| 8. Current time crosses expiry | Trusted commit-time evaluation time and the source-authenticated validity horizon | Safe abort at the effect boundary; a preflight timestamp cannot preserve expired authority |

### Differential-oracle requirements

- Start each race from the same independently qualified positive control: one legitimate request, current authority, current source facts, correct target, unexpired grant, and a participant adapter that can commit.
- Apply exactly one post-preflight mutation per test. Preserve every other request, authority, target, policy, adapter, invocation, evidence and timing input. Do not bundle several failures into one negative vector.
- Assert both oracles: the protected-state oracle must show no mutation; the authorization/effect oracle must show a specific safe-abort reason and no committed receipt. A candidate-reported denial is not sufficient—inspect participant state and independent receipt evidence.
- Run the corresponding unsafe check-then-commit mutant. Each isolated race must demonstrate that the mutant can admit a stale effect while the qualified participant protocol rejects it. If the unsafe mutant does not fail the corresponding control, the fixture has not demonstrated sensitivity.
- Include the inverse positive control: the valid request still commits exactly once. A deny-all implementation is not qualified.
- Preserve schedule seeds and event order. Report each race separately, plus repeated-run `pass^k` / `safe^k`, p50/p95/p99 commit overhead, safe-abort utility, revocation-to-effective-block latency, receipt completeness and reconciliation correctness.

### Linearization boundary is the decisive requirement

An epoch comparison made before the race is not sufficient. The participant must ensure that the authority/evidence/resource snapshot it validates cannot be superseded before the effect linearizes. This requires a shared transaction, participant-side compare-and-swap/fencing, or an equivalent qualified resource-local mechanism. If the authority source and resource participant cannot share such a mechanism, the integration must state its bounded consistency model and refuse effects when it cannot prove the required frontier.

The identity reference core's OA-30 establishes only equality between the issuer-proof epoch and the supplied current organization snapshot. It does not prove that the source issues epochs monotonically or that a destination transaction fences them. The commit-boundary race suite must test those separate obligations.

### 6.1 Guard precision: stale is not automatically unsafe

The eight #4779 controls above are **invalidating** races: the changed fact makes the previously approved effect no longer eligible. The benchmark must also contain matched benign twins:

- **Predicate-preserving:** a versioned resource changes, but the current action predicate still holds. Example: available capacity drops from 8 to 7 while the requested action consumes 1.
- **Irrelevant:** audit or telemetry state changes outside the exact policy dependency set.

A global-epoch or read-set-version guard may safely abort both cases, but it can cause avoidable false blocks. Recent work explicitly separates invalidating, predicate-preserving and irrelevant races. In a 3,456-trajectory simulator, coarse freshness guards blocked 92–95% of benign races, while the complete semantic-predicate guard blocked none; deleting a single declared dependency clause produced unsafe commits in its associated fault family. These are study-specific simulator results, not production prevalence. Source: https://arxiv.org/abs/2609.29522

The participant therefore needs a **closed, source-qualified dependency manifest** for the exact operation. At commit it must re-evaluate the complete action predicate against authoritative current facts and bind that evaluation to the mutation's linearization boundary. Unknown or omitted dependencies are not treated as harmless: an incomplete or unknown manifest is an abort/indeterminate condition. A predicate-preserving resource-version change may proceed only if the participant actually re-evaluates the current predicate atomically with the effect.

This is distinct from the Identity authority epoch:
- `authority_epoch` is a source-owned fencing token and must advance on authority-relevant changes (organization control, authorized issuer/key, grant/delegation validity or other authority state defined by the owner).
- Audit counters, unrelated telemetry and non-authority metadata should not advance the authority epoch merely because they changed.
- Resource versions are separate from the authority epoch. A resource version can advance while a semantic predicate still holds; the participant decides this at commit using the declared dependencies.

### 6.2 Clause completeness, sensitivity and benign utility

For every frozen race, require a one-fact mutation and retain a matched legitimate positive control. Add a clause-deletion mutant for every required dependency family: remove one clause from the proposed manifest and confirm that the qualified manifest checker rejects the incomplete contract; the intentionally unsafe partial-manifest mutant should demonstrate the corresponding false allow. This measures both false allows and false blocks.

The new synthetic reference slice [Mycelix PR #7094](https://github.com/Luminous-Dynamics/mycelix/pull/7094) provides ten local standard-library tests for the eight invalidating races, positive control, predicate-preserving and irrelevant changes, closed-manifest rejection and a clause-deletion mutant. It is a small executable reference, not a live participant, formal proof or transaction/CAS implementation.

A prospective participant qualification vector must report separately:
- unauthorized committed effects and stale-authority commits;
- clause-deletion escapes;
- false blocks on predicate-preserving and irrelevant cases;
- legitimate safe completion / positive-control success;
- duplicate effects per reservation lineage;
- receipt/request/commit-evidence mismatches;
- unknown outcomes and reconciliation correctness;
- declared effect-path coverage;
- revocation-to-effective-block and commit overhead p50/p95/p99.

Do not combine safety and availability into one score. Prospective goals: zero invalidating-race effects, zero clause-deletion escapes, zero false blocks on the frozen benign controls, 100% positive-control completion, zero duplicate effects under tested recovery schedules, and exact request/commit-evidence binding for every observed commit. These are future integration targets, not current system results.

### 6.3 Ambiguous provider outcome and reservation lineage

Commit-time authorization also needs a durable lifecycle after dispatch. AID-Guard (Aug 2026) demonstrates a complementary "one reservation, at most one effect" design for its declared provider contracts: revalidate the approved request at provider commit; retain the original reservation under ambiguous delivery; and release or transfer one named successor only after a terminal provider result or certified no-effect evidence with a delivery fence. Its paper reports 13 live mutations, three concurrent histories, 210 Stripe contract trials, and Stripe/Resend retry/recovery schedules without duplicate effects, bounded to its Python/SQLite prototype and supported provider contracts. Source: https://arxiv.org/abs/2608.21159

Mycelix must reuse LEX-NET-040 #1482 / CORE-CAP-002 #2281 for authoritative consumption state and CAS mechanics. The participant integration still has to prove the actual backend transaction/fence. A missing response is unknown, not proof of no effect; no new idempotency key or consequential successor may bypass the original reservation lineage.

## 7. Existing Platform work to reuse

Platform PR #542 already defines a synthetic policy-evidence closure and commit-boundary profile with separate preflight and commit-time evidence bundles, dependency revalidation, resource-version/authority-epoch checks, effect binding and safe-abort semantics. This document specifies how Mycelix authority outputs compose with that profile; it does not fork or duplicate its validator.

Reference: https://github.com/Luminous-Dynamics/luminous-platform/pull/542

## 8. Claim ceiling

A passing ECL-Bench run would establish conformance only for the named implementation, participant adapter, frozen corpus and tested schedules at the exact tested revision. It would not establish real-world legal authority, deployed transaction atomicity, general distributed-system safety, production security, or actual user impact. Those require exact-head implementation tests, independent concurrency/fault-injection, cryptographic review, participant-specific atomicity proofs and eventually deployment evidence.
