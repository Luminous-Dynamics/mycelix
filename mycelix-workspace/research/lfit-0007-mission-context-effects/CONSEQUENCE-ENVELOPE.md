# Consequence envelope

The effect profile defines the direct operation and its complete downstream consequence cone, or a tested upper bound. It includes event handlers, serverless functions, webhooks, async workflows, data writes, notifications, costs, physical actuation and compensation options.

## Closure contract

Every node binds a node ID, parent edge, provider-profile digest and per-dimension footprint. The root is the requested provider operation. The graph must be acyclic and closed. An operation with unknown downstream mutation is denied by default; an approver cannot make an unknown footprint safe by accepting a dialog.

Where a provider supports only a measured worst-case upper bound, reserve that bound. Reconcile actual downstream effects independently. Provider acceptance is not completion.

## Resource vector

Use non-fungible units with independent ceilings:
- money: currency, tenant/account and billing period;
- compute: resource kind, project and time unit;
- egress: destination and bytes;
- storage: bytes, records, reads/writes/deletes;
- invocation count: all calls including reads;
- privacy: named accountant, dataset, adjacency and mechanism;
- actuation: device, mode, force/energy/cycles/duration;
- delegation: child count, depth, concurrency and lifetime.

Unknown outcomes retain the maximum reserved vector. There is no netting across dimensions or scalar "risk score" in place of individual limits.

## Compensation

Compensation is a new effect linked to the original effect ID. The original event remains immutable and auditable. A refund, rollback or reversal is not proof the original effect never occurred.

## Privacy note

Counting calls to a privacy accountant is a quota, not an epsilon or RDP bound. Actual differential privacy accounting must use correct mechanism-specific composition and validated accountant state. The reference model does not calculate privacy guarantees.
