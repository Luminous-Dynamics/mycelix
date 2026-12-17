# Mission and context contract

## Mission contract

A contract binds:
- mission ID and immutable version;
- accountable principal and sponsor;
- original request digest and outcome-contract digest;
- allowed tools, concrete targets, destinations and effect classes;
- maximum data classification, destination trust and region policy;
- mandatory effect-count unit and non-fungible resource vector;
- child count/depth, concurrency and lifetime;
- required step-up classes and disallowed outcomes;
- issuer identity, policy version and signature.

A model-generated plan is a proposal. Only a policy-authorized issuer or accountable human signs the contract. Scope widening is a new version, not a prompt edit.

## Context collector

Each source node binds an opaque source reference, content digest, origin classification and collector observation. Each derived node binds parent references and an ordered transformation chain. The collector inventory binds mission version, policy version, context epoch, parent roots, system/developer prompt digests and an explicit inventory_complete claim.

The inventory root commits to declared source/transform content and ancestry. A separate attestation-payload digest commits to collector identity, timestamp, completeness and signature metadata. This prevents the content root changing when only attestation status changes.

A child context can inherit a parent root only if the parent inventory is complete, verified, current at collection time, in the same mission, and not ahead of the child in mission/policy/epoch version. The same rules apply at effect admission. Unknown or omitted context channels make inventory completeness false.

## Step-up receipt

Step-up is a signed independent decision, not a Boolean. It binds:
- principal, mission ID/version, mission-contract digest and policy version;
- outcome-contract digest and exact context root;
- exact effect-plan digest, target and destination;
- approved effect class and data classification;
- exact reserved resource vector;
- approver identity, issuer key, unique decision ID and expiry.

Any mismatch denies. A generic approval or approval of a different conversation/effect does not transfer. The reference model treats signature verification as an external Boolean stand-in.

## Taint policy

Origin taint and attestation integrity are orthogonal. Trusted origin is not evidence completeness. A valid signature does not make untrusted material trusted. Taint is monotonic across summaries, embeddings, caches and derived tool outputs. Confidential reads into tainted destinations are disclosure effects and require step-up.

A reset is clean only when an external supervisor proves the old context material, cache, credentials and derived artifacts are not available. Otherwise all used ancestry carries forward.

## Non-claims

- A root hash does not prove model attention or causal influence.
- A signed inventory does not prove collector completeness unless runtime instrumentation covers every active-context path.
- An approved mission contract does not prove semantic understanding by the compiler.
- Prism scanning and trust/reputation metrics do not provide authorization.
- The reference vector's privacy-accountant count is not a DP guarantee.
