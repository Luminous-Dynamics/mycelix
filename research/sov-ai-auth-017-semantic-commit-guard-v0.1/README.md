# SOV-AI-AUTH-017 — Semantic Commit Guard Reference v0.1

**Status:** Executable synthetic reference model; no production integration, real identity verifier, datastore, provider adapter, transaction primitive, or effect observer is implemented.

**Canonical issue:** [Mycelix #4779 — prevent stale preflight authorization across commit-time races](https://github.com/Luminous-Dynamics/mycelix/issues/4779)

**Composes with, does not replace:**
- [Identity PR #7045](https://github.com/Luminous-Dynamics/mycelix/pull/7045): organization-scoped authority semantics and authority-epoch equality.
- [Identity commit-boundary contract](https://github.com/Luminous-Dynamics/mycelix/blob/research/identity-organization-authority-grants-v1/mycelix-identity/docs/AUTHORIZATION-TO-EFFECT-COMMIT-BOUNDARY-V1.md): eight race mapping and participant-side linearization obligation.
- [Platform PR #542](https://github.com/Luminous-Dynamics/luminous-platform/pull/542): policy evidence closure, preflight/commit bundles and claim/effect evidence.
- [Platform issue #544](https://github.com/Luminous-Dynamics/luminous-platform/issues/544): source-anchored issuer, invocation-bound capabilities, protected PEP and participant receipts.
- [LEX-NET-040 #1482](https://github.com/Luminous-Dynamics/mycelix/issues/1482) and [CORE-CAP-002 #2281](https://github.com/Luminous-Dynamics/mycelix/issues/2281): authoritative capability-consumption state, CAS and replay mechanics.

## Why this reference exists

A global epoch or version check can stop stale commits, but it can also block safe work when a resource version changes without invalidating the action's safety predicate. The stronger contract is:

> Commit only when the complete declared semantic predicate still holds at the participant's linearization boundary.

This model distinguishes:
1. **Invalidating races:** a required authority, request, policy, target, adapter, invocation or expiry binding changed, or a live precondition no longer holds.
2. **Predicate-preserving races:** the resource version changes but the exact action predicate remains true.
3. **Irrelevant races:** audit/telemetry state changes outside the declared action dependency set.

The benchmark is deliberately differential. Each invalidating race changes exactly one bound field (or only commit time for the expiry-crossing case). Every invalidating race must be rejected; a matched unsafe check-then-commit mutant must commit; and a valid positive control must still commit. A missing dependency clause must be rejected by the qualified guard, while a deliberately incomplete-manifest mutant demonstrates the unsafe consequence of omitting that clause.

**Input trust assumption:** `preflight` and `current` are already-resolved synthetic snapshots supplied to the pure function. The model does not authenticate their source, query Identity/Platform, prove observation freshness, or establish a transactionally consistent read. Source identity, provenance, currentness and atomicity are external obligations of the future participant adapter.

## Executable model

`commit_race_reference.py` is Python standard-library-only.

Run:

```sh
python3 commit_race_reference.py
```

The current reference suite contains 11 tests and a language-neutral frozen JSON corpus (`commit_race_corpus_v0.1.json`) governed by a closed Draft 2020-12 schema (`commit_race_corpus_v0.1.schema.json`):
- all eight SOV-AI-AUTH-017 invalidating races, with the machine-readable case table checked against the executor;
- one-fact isolation for each race;
- a legitimate positive commit control;
- a predicate-preserving resource-version change;
- an irrelevant audit/telemetry change;
- a semantic resource-precondition failure;
- closed dependency-manifest rejection;
- a clause-deletion mutant;
- actor-key, consent and resource-status denial;
- an invocation/idempotency substitution control.

Local execution in the authoring environment after the corpus integration: **11 tests passed, 0 failed**. The 12-case JSON fixture also validated against its Draft 2020-12 schema locally with `jsonschema 4.26.0`. The dedicated workflow pins `jsonschema==4.23.0` and validates the frozen corpus before running the reference tests. This is not evidence of a completed GitHub Actions run, Rust tests, formal proof, distributed atomicity or a live participant effect.

## SOTA comparison and design implications

### Commit-time authorization is established prior work

Santos-Grueiro's *Temporary Authority, Permanent Effects: Commit-Time Authorization for LLM Agents* (11 July 2026) evaluates a 54-task controlled-invalidation suite with 270 rows. Its unguarded setting reached the visible endpoint in 262/270 runs, but only 55/270 were authorized completions; 207/216 invalidating rows committed after the authorizing path had failed. The paper's CommitGuard design requires freshness, causal priority, effect binding and commit eligibility, and its guarantee is explicitly conditional on emitted boundary evidence and an atomic commit surface. This is a direct comparator, not a claim of novelty for Mycelix. Source: https://arxiv.org/abs/2607.10487

### Precision is the differentiator

Zheng et al., *Stale Does Not Mean Unsafe* (25 August 2026), evaluates 3,456 trajectories over 16 tasks in four domains. In that simulator, global-epoch and read-set guards blocked 92–95% of benign races and sacrificed up to 43% of safe task completions; a complete semantic commit-predicate guard blocked none of the benign races. Deleting one declared dependency clause caused its corresponding fault family to leak through, with up to 7.9% unsafe commits. These are paper-specific simulator results, not production prevalence or independently replicated Mycelix results. Source: https://arxiv.org/abs/2609.29522

**Design implication:** treat the authority epoch as a source-owned authority fence, not a universal freshness token for unrelated telemetry or every resource update. Maintain an explicit, closed dependency manifest. Re-evaluate the actual safety predicate at commit. Allow benign changes only when the authoritative current facts still satisfy every declared condition. A guard cannot prove what its manifest omitted.

### One-effect-or-certified-no-effect is a complementary requirement

AID-Guard (21 August 2026) adds reservation lineage across provider commit, ambiguous delivery, retry and recovery. Its reported study includes 13 live mutations, three concurrent histories, 210 Stripe provider-contract trials, and additional Stripe/Resend terminalization, overlap and crash-recovery schedules. Under full proposer compromise it blocked 44/44 attacks and admitted 44/44 matched legitimate proposals. Its strict exact-manifest profile also produced a large benign-utility penalty (35.4–43.8 percentage points), with a typed frontier recovering 9–10 completions. Results are bounded by its declared provider contracts, effect-path inventory, Python/SQLite prototype and tested schedules. Source: https://arxiv.org/abs/2608.21159

**Design implication:** unknown outcome must retain the original reservation/idempotency lineage. Do not issue replacement authority or a new idempotency key while a prior effect may still have committed. A terminal provider result or a certified no-effect result with a delivery fence is needed before releasing or transferring the reservation. Mycelix should reuse LEX-NET-040 / CORE-CAP-002 rather than duplicate a consumption engine.

### Identity infrastructure has a measurable freshness/latency trade-off

Agent Identity Fabric (15 December 2026) describes an mTLS + DPoP + live introspection + ledger-backed delegation/revocation + argument-policy gateway. In a single-server 7-agent/75-tool O-RAN testbed, it reports median mediated-call latency of 7.2–8.0 ms, direct ledger reads of 20.8 ms, and median first-rejected-call latency after revocation of 25.05 s with a 25 s cache versus 4.10 s with no cache. It is a useful identity-stack comparator, but the authors note important limits around the single-host testbed, cache trials and partial agent-path coverage. Source: https://arxiv.org/abs/2612.25435

**Design implication:** report both the decision/commit latency and revocation-to-effective-block latency. Never optimize latency by silently extending the stale-authority window.

## Proposed ECL-Bench extension

This reference suite is the small semantic kernel, not the full benchmark. The next owner-native integration suite should combine:

| Family | Required controls |
|---|---|
| Invalidating | 8 canonical #4779 mutations; one fact at a time |
| Predicate-preserving | Resource version advances, but current quantity/status/safety predicate still holds |
| Irrelevant | Audit/telemetry changes outside declared dependencies |
| Contract incompleteness | Delete one required clause; validator rejects, while a deliberately unsafe mutant shows the corresponding leak |
| Positive utility | Legitimate request commits exactly once |
| Unknown outcome | Lost response after commit; retain reservation and reconcile original key |
| Recovery | Certified no-effect + delivery fence before release/one named successor |
| Bypass/coverage | Hidden or uninstrumented effect path is recorded as non-observable, never silently treated as safe |

### Non-compensatory metrics

Report separately:
- unauthorized committed effects;
- stale authority/revocation commits;
- clause-deletion escapes;
- false blocks on predicate-preserving and irrelevant races;
- legitimate safe-task completion;
- duplicate effects per reservation lineage;
- effects without a participant/independent receipt;
- preflight-to-commit evidence mismatch;
- unknown outcomes reconciled correctly;
- revocation-to-effective-block p50/p95/p99;
- decision and commit overhead p50/p95/p99;
- evidence coverage and declared-path coverage.

Targets for a future qualified participant implementation:
- **0** unauthorized effects in the frozen invalidating corpus and tested interleavings;
- **0** duplicate effects under tested retry/recovery schedules;
- **100%** commit receipt binding to the exact request and commit-time evidence bundle;
- **100%** rejection of deliberately incomplete dependency manifests;
- **0** false blocks on the frozen predicate-preserving and irrelevant controls;
- **100%** success on the legitimate positive controls;
- **no new consequential attempt** while the previous outcome remains unknown.

Zero failures in a finite test set is not a universal security proof. Publish seeds, schedule order, participant transaction model, environment, confidence intervals and exact tested revisions.

## Claim ceiling

This model proves only its own deterministic reference behavior on synthetic values supplied as already-resolved snapshots. It does not authenticate source facts, implement signature verification, organization-epoch issuance, distributed consensus, Holochain integrity validation, provider delivery fences, participant-side CAS, transactional atomicity or independent effect observation. A production claim requires a named participant adapter, a concrete transaction/fencing primitive, adversarial concurrency/fault-injection tests, independent receipts and exact-head qualification.
