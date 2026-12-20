# IPB-S17 / EXTREL trace gap review 001

**Classification:** static review of a public synthetic reference trace  
**Reviewed owner revision:** `Luminous-Dynamics/mycelix`, branch `research/extrel-compose-001`, commit `f6b8c22e0832642530b37ec93400184708f3b5d4`  
**Trace:** `EXTREL-TRACE-WATERSHED-001`, 10 owner streams, 18 events  
**Claim ceiling:** trace-level structural/evidence gap observations only; no legal applicability, real-world truth, authorization finding, consent finding, operational safety finding or field effect.

This review maps the current EXTREL synthetic watershed trace to IPB-S17's proposed Ask–Wait–Decide–Tell process requirements and three-graph separation. It does not modify the EXTREL trace, implement a second event engine, or claim that the illustrative process has occurred in a real basin.

## 1. Event-level observations

| S17 process question | Owner trace evidence | Review disposition | What must not be inferred |
|---|---|---|---|
| Ask: was a decision-relevant request sent to a named holder/authority? | `ev-op-001` records an operation attempt; `ev-pr-001` is a provider acknowledgement whose payload asserts `provider_received_request`. | **PARTIAL** — receiver acknowledgement exists, but the trace does not expose a distinct typed outbound request with requested information/decision, purpose, recipient authority, or required response window. | Do not infer the full request content, lawful scope or decision requirement from acknowledgement alone. |
| Wait: was a pending decision respected, timed out, refused or escalated? | `ev-cf-002` and `ev-cf-003` record party approvals; `ev-cf-004` records agreement activation. | **NOT_EVIDENCED** — no explicit pending, timeout, refusal, escalation or wait-completion event is in this trace. | Do not infer that the absence of a wait event means no pending decision existed. |
| Decide: is there an owner/mandate-bounded decision? | `ev-n-001` and `ev-s-001` grant mandates; `ev-cf-002)/`003` record approvals tied to mandate refs; `ev-cf-004` activates the compact. | **RECORDED_WITH_SCOPE_LIMITS** — the two agreement parties' approvals are recorded and causally precede activation. | Do not infer affected-group consent, legal applicability, or that the mandates remained currently valid at the later operation time. |
| Tell: were affected parties actually notified of the decision/operation/remedy? | `ev-cv-001` records consultation of three groups before the operation. No subsequent notice/delivery/acknowledgement event to those groups is present. | **NOT_EVIDENCED** — consultation is not proof of notice after a decision or operation. | Do not infer notification, receipt, understanding or consent from consultation or object linkage. |
| Consent and dissent | `ev-cv-001` explicitly has `consent: not_inferred`; `ev-cv-002` records downstream dissent as unresolved. | **CONSENT_NOT_ESTABLISHED; DISSENT_UNRESOLVED**. | Do not convert consultation, non-response or compact activation into consent. |
| Current mandate validity at operation time | `ev-n-002` has `valid_at=2026-12-10T00:00:00Z`, but `recorded_at=2026-12-16T10:00:00Z`. `ev-op-001` is valid at 11 Dec. | **TEMPORAL AUTHORITY CONFLICT REQUIRES OWNER REVIEW** — the revocation is effective before the operation in valid time, but was not recorded in the earlier as-known frontier. | Do not backdate knowledge or rewrite the 11 Dec as-known view; do not declare legality/illegality. Preserve both the historical as-known and current valid-time projection. |
| Independent observer/evidence | `ev-pr-001` and `ev-pr-002` both list `operator:pump-operator-7` in dependency domains; `ev-pr-002` asserts `independence_claim: independent`. | **DECLARED COMMON DEPENDENCY; INDEPENDENCE NOT ESTABLISHED** — the operator overlap is explicit. | Distinct issuer, observer name, event or artifact does not establish independent corroboration. |
| Outcome coverage and causal result | `ev-out-001` reports partial service-hours coverage; downstream subgroup is missing; `causal_identification_ref=null`. | **PARTIAL OUTCOME; CAUSAL EFFECT NOT ESTABLISHED**. | Do not generalize upstream observations to downstream households or infer the operation caused the reported service hours. |
| Remedy completion | `ev-rm-001` records grievance; `ev-rm-002` records remedy order with `completion_evidence_ref=null`. | **REMEDY ORDERED; COMPLETION NOT EVIDENCED**. | Do not equate an order with performance, delivery or harm remediation. |

## 2. Three-graph interpretation

The same trace should be inspected through three separate views, not flattened into one generic graph:

1. **Information/communication view:** the provider acknowledgement and consultation records are owner events; actual delivery/notice to affected groups is not evidenced. The provider acknowledgement is not a notice to those groups.
2. **Authority/mandate view:** mandates, party approvals, activation and late-recorded revocation have their own owners, scopes and valid/recorded times. A communication edge does not supply decision authority.
3. **Task/resource dependency view:** operation attempt, pump service, inspection evidence, outcome observation and remedy are linked through explicit objects/predecessors. A task dependency does not confer permission or prove consent.

EXTREL already owns the partial-order trace substrate, and #7080 owns legal temporal handoff. S17 should reuse these owner-native records and views, not create a new event database or global clock.

## 3. Concrete benchmark extensions motivated by this trace

These are future process-profile controls, not new B0–B6/B3a or M0–M4 arms:

- **ASK-01:** receiver acknowledgement without a typed outbound request payload; report request details as incomplete.
- **WAIT-01:** an operation follows compact activation but no event records the required authority check at the operation cutoff; report not evidenced/pending review, not implicitly approved.
- **DECIDE-01:** all named parties approve, but an affected-group dissent remains unresolved; preserve both facts.
- **TELL-01:** consultation exists but there is no post-decision or post-operation notice receipt; notice remains not evidenced.
- **TIME-01:** revocation is effective before an operation but recorded afterwards; preserve valid-time conflict and historical as-known frontier separately.
- **DEP-01:** an observer asserts independence while sharing a typed operator dependency; reject the independence promotion, but do not infer that the report itself is false.
- **OUTCOME-01:** outcome record has partial subgroup coverage and no causal identification; preserve partial/unknown.
- **REMEDY-01:** remedy order exists but no completion evidence; do not report remedy completed.

For every extension, unknown, not recorded, not delivered, not applicable, failed and not run must remain distinct states. Lawful withholding and non-response must not generate an adverse inference.

## 4. Follow-up ownership

- EXTREL-COMPOSE-001 #6978 / draft PR #6979: owner-local streams, event sequence, causal predecessors, object references and as-known frontiers.
- LEGAL-TEMPORAL-INTEROP-001 #7080: valid-time/knowledge-time handoff and legal temporal status projection.
- Symthaea #12762: information discovery and actual delivery/surfacing.
- Symthaea #11383: request/verify/wait/stop policy.
- Symthaea #10637: process adherence, handoff and affected-party notification behavior.
- Mycelix: scoped mandates, refusals, approvals, appeals and remedies.
- Symtropy: physical operation/resource outcomes and model evidence.

This review is a static, source-pinned analysis of one synthetic trace. It does not change the 13-arm E0 plan or mark any mechanism executed.
