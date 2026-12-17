# Standards and prior-art sources

Pinned/reviewed on 2026-12-17.

1. A2A Protocol v1.0.0 rendered specification: <https://a2a-protocol.org/v1.0.0/specification/>.
   Relevant sections: AgentCard and AgentInterface (4.4), security schemes (4.5), extensions (4.6),
   task identifier semantics (3.4.2), Task/Message/Artifact (4.1), and protocol-version negotiation (3.6).
2. A2A v1.0.1 release: <https://github.com/a2aproject/A2A/releases/tag/v1.0.1>.
   The Mycelix fixture profile pins release tag `v1.0.1` and A2A interface `protocolVersion` `1.0`,
   while citing the rendered 1.0.0 data-model document as the schema reference used by this narrow
   projection suite.
3. Official A2A TCK: <https://github.com/a2aproject/a2a-tck>.
   It is the upstream transport/protocol conformance gate and is deliberately not reimplemented here.
4. Mycelix issue #889, MYC-COM-001A: <https://github.com/Luminous-Dynamics/mycelix/issues/889>.
   Parent contract requires a non-authoritative, effects-disabled interoperability TCK.
5. Mycelix AGENT roadmap issue #805: <https://github.com/Luminous-Dynamics/mycelix/issues/805>.
   Authoritative protocol adapters remain downstream of the AGENT core. This package is only the
   explicitly permitted non-authoritative A2A candidate-evidence adapter.

## Explicit limitations

- This package does not issue HTTP requests or test a live A2A endpoint.
- It does not execute the official A2A TCK.
- It does not verify JWS signatures, OAuth tokens, mTLS peer identities, SPIFFE IDs or WIMSE claims.
- It does not establish Mycelix `PrincipalId`, `AuthorityGrant`, current authority or exact-action qualification.
- It does not verify artifacts or external effects.
