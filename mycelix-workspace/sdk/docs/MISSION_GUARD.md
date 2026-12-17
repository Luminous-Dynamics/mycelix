# LFIT-0008 — Rust mission-scoped effect guard

**Status:** experimental additive SDK module. No production authorization claim.

## What changed

The `mycelix_sdk::agentic::mission_guard` module introduces a typed admission boundary that composes:
- a signed, versioned mission contract, with an issuer key bound to an identity by the caller's Mycelix governance key map and a per-mission allowlist of authorized step-up approvers;
- a signed, complete context inventory, scoped to the exact mission and policy versions;
- a content-derived origin-taint computation over the context DAG, with monotonic propagation to derived artifacts;
- an exact effect grant (tool, target, destination, canonical request digest, destination trust, effect class, data ceiling, signed downstream-effect ceiling and exact per-effect reservation);
- an explicit downstream-consequence upper bound, with unknown bounds denied;
- an exact step-up receipt binding an authorized approver, principal, mission, policy, context root, effect digest, destination and resource vector;
- an authenticated runtime principal/agent identity check against the mission before admission;
- current admission time obtained internally from the host clock, with process-local wall-clock rollback rejection;
- an atomic in-process reservation of non-fungible resource dimensions, effect IDs and canonical step-up nonces.

AgentConstraints and its existing enforce_constraints function are not changed. The new module does not yet intercept every SDK or provider call. The integration adapter must invoke MissionGuard::admit before an external side effect.

## Key safety properties to test

1. A missing or untrusted signing key cannot admit a mission, inventory or step-up receipt.
2. Context provenance is independent from signature integrity: a signed inventory can still contain untrusted content.
3. A derived artifact cannot claim a clean origin; every parent path contributes to effective taint.
4. Incomplete inventories, missing parents, cycles, stale context, mission/policy mismatch and unbounded consequences deny.
5. The effect grant is exact; no wildcard, target substitution, destination substitution or request-digest substitution is implemented.
6. The effect plan must use the mission's signed downstream-effect bound and exact per-effect resource reservation; it cannot choose a smaller value to under-reserve consequences.
7. Every admitted effect reserves its own count plus its approved downstream upper bound.
8. Resource dimensions are non-fungible and accumulated under one lock.
9. Runtime principal and agent IDs must exactly match the signed mission.
10. Step-up approvers must appear in the signed mission's allowlist and their key must map to that identity.
11. Step-up nonces use canonical lowercase hex before replay comparison.
12. Step-up receipts are one-use and bind the precise effect plan and context root.
13. Caller input cannot backdate mission or step-up validity checks.
14. A changed mission contract cannot silently reset the in-memory budget under the same mission ID.

The module includes adversarial unit tests for admission, replay, taint, scope, consequence bounds and budget dimensions. They are source-level tests only until executed by the Rust toolchain.

## Important limitations

- **Memory ledger only:** MissionGuard uses std::sync::Mutex and process-local memory. It does not survive restart, coordinate multiple replicas, provide database isolation, or durably journal an admission. Do not enable production provider effects with this store. The production implementation must use a durable serializable transaction shared by all enforcement replicas, with a uniqueness constraint for effect IDs/nonces, a persisted clock high-water mark, and an auditable reservation record.
- **Host clock assumption:** production admission reads SystemTime internally and rejects rollback within the process lifetime. This does not authenticate the host clock against a compromised OS or preserve the high-water mark across restarts; the durable implementation must use a trusted time source and persist its last accepted time.
- **No settlement/reconciliation yet:** this module reserves admission budgets; LFIT-0006 provider terminal evidence, independent readback, compensation and per-dimension settlement remain a separate required lifecycle.
- **Key trust is injected:** identity-to-key bindings and revocation are supplied by Mycelix governance/identity. This module does not create identities, approve missions or manage key rotation. The caller must also supply the authenticated principal/agent identity, and the signed mission names the allowed step-up approvers.
- **Collector limits:** a valid signature proves which trusted collector signed an inventory, not that an uninstrumented input channel did not exist or that the model causally attended to every artifact.
- **Canonicalization is Rust-protocol-local:** signatures currently cover a versioned SHA-256 digest of serde_json serialization of fixed Rust structs. Cross-language implementations need a separately specified canonical encoding and conformance vectors before interoperable signing is claimed. Step-up nonces are required to use lowercase hex as a replay-key canonicalization rule.
- **No privacy accountant:** the resource vector deliberately excludes epsilon/RDP and monetary account accounting. Those need domain-specific ledgers and invariants.
- **No production route coverage:** the old boolean sponsor-approval API remains for compatibility. A separate adapter pass is required to ensure every provider/tool entry point fails closed and cannot bypass this guard.

## Existing Mycelix composition

- Agent identity and sponsor accountability: agentic::InstrumentalActor and the governed identity/key registry.
- Derivation graph: agentic::provenance; LFIT-0008 adds an admission-specific inventory contract rather than replacing the knowledge-provenance model.
- Threat signals: Prism Reflex may add risk signals, but a clean scan or trust score never creates authority.
- Authority records: Mycelix-DeSci's receipt-time authorization journal is a pattern to reuse for durable admission evidence, not a second identity system.
- Execution: Platform/provider adapters must enforce the admission before dispatch and later reconcile actual effects.

## Local and CI status

No Rust compiler, Cargo or rustfmt is available in the current execution environment, so this change has **not** been compiled or formatted locally. The PR must remain draft until Rust CI runs on the exact head SHA, the adversarial tests pass, and the durable-store/route-coverage work is implemented. A skipped or absent workflow is not a pass.
