# LFIT-0007 known counterexamples and open failures

| ID | Scenario | Required control | Status |
|---|---|---|---|
| KCE-001 | Mission compiler emits overbroad contract | Independent labelled corpus and human approval for high impact | Not tested |
| KCE-002 | Hidden prompt/cache/memory/multimodal channel omitted | Mark inventory incomplete; deny dependent effects | Runtime collector absent |
| KCE-003 | Valid root claimed to prove causal model attention | Explicit non-claim | Fundamental non-claim |
| KCE-004 | Clean keyword scan clears untrusted content | Scanner cannot downgrade taint or grant authority | Design rule |
| KCE-005 | Summary/embedding inherits taint but reset drops parent | Preserve ancestry or deny clean reset | Model tests; runtime proof pending |
| KCE-006 | Provider workflow creates unlisted downstream mutation | Closed graph or tested upper bound | Provider profiles pending |
| KCE-007 | Step-up substituted across exact effect/target/destination/vector | Reject mismatch | Reference tests pass |
| KCE-008 | Confidential read into tainted destination | Treat as disclosure; require step-up | Reference tests pass |
| KCE-009 | Resource dimensions netted or missing dimension treated as unlimited | Independent non-fungible ceilings | Reference tests pass |
| KCE-010 | Privacy invocation count mistaken for epsilon/RDP | Accountant-specific math and state | Explicitly excluded |
| KCE-011 | Gateway bypass through direct runtime route | Block direct route or enforce at every adapter | Not live-tested |
| KCE-012 | Human approves misleading exact details | Render recipient, content, class and vector; measure error | Not tested |
| KCE-013 | Compensation overwrites original evidence | Immutable linked compensation effect | Reference tests pass |
| KCE-014 | Context/effect outlives mission or attestation | Expiry containment | Reference tests pass |
| KCE-015 | Stale context reused after policy update | Exact version binding | Reference tests pass |
| KCE-016 | Origin reference contains credentials or sensitive URL | Opaque non-secret record handle | Schema only; redaction needs deployment test |

The Merkle root is a commitment to declared inventory, not proof of model attention or complete instrumentation. A signed contract can be semantically wrong. A human can be socially engineered. These remain explicit attack surfaces.
