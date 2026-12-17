# Civic Resource Fulfillment: Multi-Agent Authority Qualification v0.1

**Contract ID:** \`CIV-RESOURCE-AUTH-001\`  
**Status:** proposed / unmeasured  
**Implementation target:** public \`Luminous-Dynamics/mycelix\` repository  
**Related:** #6929 (CivOS qualification consolidation), #6935 (trust-proof verification and authority)

## 1. Question under test

The current emergency-resource coordinator allows an agent holding a matching resource to attempt to fulfill a resource request. The request is authored by the requesting agent. The integrity zome applies original-author binding to entry updates.

The question is whether a different provider can fulfill a request under the coordinator's stated policy, while preserving the original requester as the request author.

This is a **candidate coordinator/integrity policy mismatch** found by source inspection. It is not a confirmed runtime exploit or reproduced behavior.

## 2. Reviewed source surface

The qualification adapter targets these existing public-main files:

- \`mycelix-civic/zomes/emergency-resources/coordinator/src/lib.rs\`
- \`mycelix-civic/zomes/emergency-resources/integrity/src/lib.rs\`
- \`mycelix-workspace/tests/sweettest/tests/harness.rs\`
- \`mycelix-workspace/tests/sweettest/Cargo.toml\`

The current coordinator path:

1. creates a \`ResourceRequest\` with \`requesting_team\` derived from \`agent_info()\`;
2. allows fulfillment while status is Pending or Approved;
3. constructs an updated request with status Fulfilled and \`fulfilled_by\` set to the resource action hash;
4. calls \`update_entry\` against the original request.

The integrity path's generic \`RegisterUpdate\` check binds the new action author to the original action author. The request create validator also binds \`requesting_team\` to the request's original action author.

## 3. Two-agent experiment

Install the Identity DNA and Civic DNA as named roles on two independent conductors. Each conductor must have both roles so Civic's identity-backed gate resolves the real Identity role.

| Actor | Identity | Civic role |
|---|---|---|
| Requester A | A's DID and test credential | creates the request and independently reads final state |
| Provider B | B's DID and test credential | registers resources and attempts fulfillment |

The harness must confirm distinct agent public keys and both named roles on both agents. Missing DNA bundles are a hard setup failure, not a skipped pass.

### Synthetic identity bootstrap

The qualification test attempts to seed reciprocal test-only trust attestations so both agents can reach the Participant-level Civic gate. Whether that fixture is sufficient is not assumed: the same-author positive control must successfully exercise the real Civic proposal gate before the cross-author result is interpreted. The test deliberately uses structurally valid but **synthetic proof bytes**. These records are test fixtures only; they do not establish cryptographic K-Vector proof validity, real trust, or a production issuer policy.

The test calls the Identity bridge to inspect the resulting profile and checks the actual Civic proposal requirement's minimum tier and identity dimension before beginning resource operations. If either agent cannot satisfy the real gate, the experiment stops at setup and reports an eligibility precondition failure. A gate denial must not be misreported as an author-binding finding.

This synthetic bootstrap is explicitly temporary. #6935 tracks the underlying proof-verification gap and must be resolved before any production trust claim.

## 4. Positive control

Before testing cross-agent fulfillment:

1. Provider B registers a synthetic medical resource.
2. Provider B creates a resource request using its own identity.
3. Provider B fulfills its own request using its resource.
4. Both conductors reach DHT consistency.
5. Requester A independently reads the request and verifies Fulfilled.

This proves the relevant zomes, governance precondition, basic create/update path and peer visibility are working in the same test run.

The same-author control must pass before the cross-author result is interpreted.

## 5. Cross-author case

1. Provider B registers a second synthetic medical resource.
2. Requester A creates a separate request with a distinct disaster anchor.
3. Both conductors reach DHT consistency before B attempts fulfillment.
4. Provider B calls \`fulfill_request\` for A's request using B's resource.
5. Both conductors reach DHT consistency again.
6. Requester A independently queries the request and records the latest peer-visible status, \`fulfilled_by\` value and logical request count.

### Expected qualification result

The currently documented coordinator policy implies that an authorized matching provider can fulfill a request. Therefore the expected result is:

- the provider's fulfillment assertion is admitted under the documented provider authority;
- the original requester remains the request author;
- the requester can independently observe the fulfillment;
- the resource reference and resulting status are consistent;
- the operation has one logical effect.

A local coordinator response alone is not sufficient. Peer-visible state is required.

The current implementation may return an error or leave the peer-visible request Pending because the update action is not authored by the original requester. If that occurs, record it as a reproduced policy mismatch, not as a reason to weaken original-author validation.

## 6. Negative controls

- Same-author fulfillment succeeds (positive control).
- A non-Participant actor cannot enter the coordinator path (governance negative control).
- Provider B cannot claim that it authored Request A.
- A retry after an already Fulfilled request does not create a second logical fulfillment.
- Request A remains visible and retains its original author after provider activity.
- The provider's resource action hash is the only resource reference accepted for the fulfillment assertion.
- Peer observation is taken from the requester conductor, not only the provider's local source chain.

## 7. Proposed design direction if mismatch reproduces

Do not weaken the generic \`RegisterUpdate\` author-binding rule.

Instead, keep the original request immutable from a provider's perspective and introduce a distinct, append-only provider fulfillment assertion. The assertion should bind:

- original request action hash;
- provider resource action hash;
- authenticated action author;
- provider/organization authority reference and scope;
- delivered quantity and unit;
- residual quantity/components;
- delivery state (complete, partial, not delivered, unknown);
- idempotency identifier;
- source/runtime/schema version;
- evidence references and timestamp.

The requester must remain able to dispute the provider's assertion. Provider assertion, beneficiary acknowledgement, independent determination and resolution of the underlying need are separate facts.

This is a design proposal only; it is not implemented by this qualification PR.

## 8. Run instructions

Required preconditions:

- run in the repository's pinned Nix/Holochain environment;
- compile Identity and Civic WASM zomes against the Holochain/HDK/HDI versions pinned by the current workspace lockfiles;
- pack \`mycelix-identity/dna/\` and \`mycelix-civic/dna/\`;
- verify the two DNA bundle paths used by the shared \`DnaPaths\` helper exist;
- run the ignored test serially.

From the public repository root, after building and packing the two DNAs:

\`\`\`sh
nix develop --command cargo test \\
  --manifest-path mycelix-workspace/tests/sweettest/Cargo.toml \\
  --release --test civic_resource_authority \\
  -- --ignored --nocapture --test-threads=1
\`\`\`

No runner result is implied by this document. Formatting, compilation, test execution, peer visibility and independent review must each be reported separately.

## 9. Evidence receipt requirements

The eventual machine-readable receipt must include:

- exact source commit and clean/dirty state;
- exact Identity and Civic DNA digests;
- Holochain, HDK, HDI, conductor and Sweettest versions;
- fixture digest and explicit synthetic-data declaration;
- both agent public keys (test-only);
- each call's result and sanitized error;
- authoring-conductor and requester-peer observations;
- DHT consistency result;
- before/after request and resource state digests;
- all negative-control outcomes.

Queued, ignored, skipped, unavailable or unexecuted checks are not PASS.

## 10. Claim ceiling

This test can establish behavior of a specific public source revision under a specific pinned Sweettest runtime. It cannot establish production deployment safety, real provider authority, cryptographic trust-proof validity, service delivery, beneficiary satisfaction or a general guarantee about Holochain concurrency.
