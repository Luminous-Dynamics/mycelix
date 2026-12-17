# Standards Crosswalk

| Reference | Existing contribution | Proposed reuse | Mycelix-specific composition |
|---|---|---|---|
| [W3C VC Data Model 2.0](https://www.w3.org/TR/vc-data-model-2.0/) | Credential model and credentialStatus extension point | Keep interoperable VC/status references | Join issuer credential ID to Commons durable action hash and holder |
| [W3C Bitstring Status List v1.0](https://www.w3.org/TR/vc-bitstring-status-list/) | Compact issuer status for revocation/suspension; holder-stapled delivery | Use issuer-signed status list/snapshot | Require freshness, issuer/ID binding and recheck before protected use |
| [OpenFGA consistency](https://openfga.dev/docs/interacting/consistency) | Per-query MINIMIZE_LATENCY vs HIGHER_CONSISTENCY | Choose consistency by effect risk | Preserve INDETERMINATE and effect-gate semantics |
| [OAuth 2.0 Token Revocation, RFC 7009](https://www.rfc-editor.org/rfc/rfc7009) | Revocation and propagation limitations | Treat revocation as distributed propagation, not a single RPC | Tie revocation freshness to the care task and separate consent |

This is a crosswalk, not a certification or superiority claim. The candidate contribution is exact cross-record binding, explicit uncertainty, independent consent and a testable effect-level conjunction.