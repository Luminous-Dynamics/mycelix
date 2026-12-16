# DWPA relationship to Mycelix

## Appropriate boundary

DWPA is a research and evidence-evaluation profile. Mycelix may provide governance, evidence-custody, finance and audit primitives, but must not become an automated wealth classifier or public registry.

The initial contribution is documentation and JSON Schemas only. No runtime, zome, DHT, identity, finance or governance behavior changes are proposed.

## Existing work to reuse

- \`docs/research/INSTITUTIONAL_AUTHORIZATION_ASSURANCE_PROFILE.md\`: claim–obligation–enforcement–evidence–effect framing.
- \`docs/research/IPB_FINALITY_CONFORMANCE.md\`: effectuation evidence boundaries and scenario-based conformance.
- \`docs/finance/FIN_SYS_SOURCE_PROFILE_V1.md\`: source identity, provenance families, acquisition and revision semantics.
- \`mycelix-finance/benchmarks/accounting-evidence-v1/\`: versioned accounting-evidence schemas.
- \`mycelix-finance/\`: account, treasury and currency mechanics; not a sovereign fiscal authority.
- \`mycelix-governance/ANTI_TYRANNY_DESIGN.md\`: governance counterbalances; its own status distinctions remain authoritative.

DWPA extends these concepts without duplicating source-profile or authorization-assurance systems.

## Potential future interfaces (not implemented)

- Source-release/digest attestations binding exact public datasets and terms.
- Reproducible transformation receipts for published aggregates.
- Governance records for authority and scope of research decisions.
- Accounting receipts for capital-account pilots with explicit owner/liability semantics.
- Appeal records preserving challenged observations and corrected successors.

Any future interface requires a separate data contract, security review, threat model, privacy assessment, owner approval and adversarial tests.

## Privacy and authority

Do not put personal balance sheets, beneficial-owner identifiers, HNWI flags, tax records, bank data, addresses or identifiable firm-level tax records on a public Holochain DHT. Keep identifiable microdata in approved secure environments. Publish aggregates only after disclosure-risk review.

A source adapter may attest what it retrieved; it cannot decide legal ownership. A research model may estimate; it cannot authorize a tax assessment or transfer. Governance may record a valid decision; consensus does not make the underlying economic claim true. A finance zome may record a supported transfer; it must not initiate one from a screening signal.

Research output, legal determination, authorization, execution and observed effect remain distinct.
