# Praxis Linux pilot — host observation and attempt receipt protocol

**Status:** partial implementation. The native Rust receipt verifier, CLI, contract-aware receipt-to-manifest binding method and CI-only production-VM QMP smoke supervisor exist. Durable host-supervisor operation, signing-key custody, real signed attempt capture, independent assessor custody and production pipeline/Holochain integration do not. This is not a security certification or an assessment-ready evidence channel.

## 1. Purpose

The lab must distinguish four things that are easy to conflate:

1. what the candidate submitted or explained;
2. what the guest operating system reports about its own current state;
3. what the host supervisor independently knows about the VM launch, lifecycle and evidence custody;
4. what an authorized human assessor concludes against the versioned rubric.

A digest proves that bytes have not changed relative to that digest. It does not prove who produced the bytes, whether the observed state was true, or whether the candidate authored the work. Every receipt must state its observation boundary.

## 2. Trust domains and claim limits

| Domain | Controls | May support | Must not be treated as |
|---|---|---|---|
| Candidate | Candidate-visible shell, task actions, explanations and submitted work | Work-product and explanation evidence | Independent observation or host integrity |
| Guest OS | Guest kernel, systemd, processes, filesystems, interfaces and in-guest validator output | Guest-state observations under the stated guest-kernel trust assumption | Host attestation or proof against a guest-root adversary |
| Host supervisor | QEMU process, launch arguments, VM lifecycle, host-side artifact storage, monotonic event order and supervisor key | Host-observed launch/device/reset/custody facts | Proof that every guest-reported fact is true |
| Independent verifier | Receipt parsing, digest recomputation, policy comparison and chain validation | Whether receipts are internally complete and match the declared policy | Scheme accreditation, candidate identity or assessor authority |
| Human assessor | Criterion judgement, rationale, uncertainty, accommodations and appeal record | Rubric-based interpretation of qualified evidence | Cryptographic verification or host-state attestation |

The current candidate account has wheel/passwordless administration inside a disposable guest. The guest OS is therefore not an independent adversarial boundary against a malicious guest-root candidate. The first pilot is a bounded capability study, not a red-team exercise against the guest kernel or hypervisor. Any future claim that must withstand guest-root tampering requires a stronger measurement design and a separately reviewed threat model.

## 3. Evidence classes

### A. Host launch and lifecycle receipt

Produced outside the guest by the supervisor. It should record:

- attempt ID, one-time attempt nonce, monotonic sequence number and previous-event digest;
- exact environment, blueprint, task and tool-policy digests;
- QEMU binary/version and normalized launch-argument digest;
- configured machine type, CPU/memory, storage devices, network devices, forwarded ports, shared-folder devices and guest-agent configuration;
- whether the root is ephemeral and whether the guest store is a read-only image;
- VM start, stop, reset and control-channel lifecycle outcomes;
- supervisor build/version and host-side capture method.

The host receipt is the authority for VM launch topology. A guest command such as `ip link` is not evidence that QEMU attached no network device. Likewise, static Nix evaluation proves the declared configuration, not that a particular QEMU process was actually launched with it.

Do not store unnecessary host identifiers, user account data, unrelated host process lists or secrets. Host paths may be redacted from the human-readable receipt while remaining covered by an access-controlled digest.

### B. Guest-state observation

Produced by a pinned, read-only validator invoked through a host-controlled channel after candidate input is closed. It may report:

- service state and main process identity;
- effective systemd security properties;
- service mount-namespace observations;
- writable-path probes;
- loopback health response and listener address;
- guest-visible interface and route state;
- relevant systemd journal excerpts and sanitized configuration state.

The validator must be addressed by an immutable Nix-store path and versioned with the environment. It must not accept candidate-selected commands, paths or scripts. It must emit structured output with a schema version and the supervisor-supplied one-time nonce.

This remains a guest-kernel observation. The host supervisor records the exact bytes received and their digest, but must label the result as guest-reported under the declared guest trust assumption. A valid nonce prevents accidental replay across attempts; it does not make a compromised guest truthful.

### C. Candidate evidence

Candidate work products and explanations are untrusted inputs until independently evaluated. Preserve only the minimum necessary artifacts, with explicit ownership, capture time, storage scope and retention policy. Command history is not a competence score. Keystroke, screen, webcam, microphone and biometric surveillance are outside this protocol by default.

### D. Human assessor record

The assessor records criterion-level outcomes, rationale, evidence references, uncertainty, accommodations and any disagreement. The host supervisor must not silently convert validator output into a capability decision.

## 4. Attempt lifecycle

The host supervisor should enforce this state machine:

| State | Required condition | Failure behavior |
|---|---|---|
| `prepared` | Contract, environment, blueprint and policy digests agree | Hold before VM launch |
| `reset_verified` | Fresh disposable instance created; no prior attempt state reused | Invalidate/reschedule |
| `launched` | Host-observed QEMU arguments and device topology match the launch policy | Stop VM; invalidate |
| `candidate_active` | Candidate session opened and permitted tools disclosed | Record only declared, purpose-limited activity |
| `candidate_closed` | Candidate input channel closed before final observation | Invalidate if the channel cannot be closed or ordering is unknown |
| `observed` | Required host and guest observations captured with the current nonce | Abstain or invalidate on missing/ambiguous observations |
| `sealed` | All artifacts rehashed, event chain checked and receipt bundle closed | No adjudication if any digest or sequence check fails |

A terminal `invalidated` state is available from every active state. Reasons include reset failure, VM boot failure, unexpected devices, QMP/serial control loss, host interruption, observer error, timeout caused by infrastructure, artifact substitution, nonce mismatch or incomplete event ordering.

Infrastructure invalidation is not a candidate failure. Do not assign a performance level to an attempt whose validity is unknown.

## 5. Event-chain and receipt rules

The v1 Rust receipt profile now enforces:

- fixed typed-struct JSON serialization with declared Rust field order and domain-separated SHA-256 event hashes; this is an implementation-defined v1 encoding, **not** W3C RDFC, general-purpose JCS or a cross-language canonical JSON profile;
- SHA-256 recomputation over caller-supplied artifact bytes; the exact bundle verifier rejects missing, extra or substituted artifacts;
- monotonically increasing event sequence numbers, strictly increasing host-monotonic timestamps and previous-event digest links;
- a 32-byte lowercase-hex attempt nonce bound to every artifact and event; the host supervisor must generate it with a CSPRNG, but nonce generation/custody is not yet implemented;
- explicit producer domain (`host`, `guest`, `candidate`, `assessor`) and compatible capture method, plus lifecycle-phase restrictions on candidate, guest and assessor artifact references;
- RFC 3339 wall-clock timestamps plus host monotonic ordering; wall-clock timestamps alone do not establish event order;
- Ed25519 signature over the versioned receipt payload, including artifact digest metadata, with the public key selected by verifier policy; the signature does not sign raw artifact bytes directly, so callers must also use the complete artifact-byte verifier;
- caller-side verification of signature, chain, nonce, actual artifact bytes, offline launch policy and required event set.

A supervisor signature authenticates the supervisor's receipt under the key supplied by verifier policy. The Rust verifier checks the caller-selected key ID and Ed25519 signature. It does not establish the supervisor's independence, the scheme issuer's authority, assessor accreditation, candidate identity or truth of guest-reported state. Those remain separate assurance dimensions. Do not reuse the credential issuer key as a runtime-observation key.

Implemented in the workspace-integrated `praxis-core::attempt_receipt` module:
- strict v1 types for environment binding, host launch observation, launch policy, producer-domain-labeled artifacts, lifecycle events and Ed25519 signature;
- fixed offline-pilot launch requirements that cannot be weakened by changing policy flags inside the receipt;
- contiguous lifecycle sequencing, host-monotonic event ordering, attempt-nonce binding, previous-event hash links and event payload digest recomputation;
- artifact digest recomputation from caller-supplied bytes, with a bundle verifier that rejects missing, substituted and extra artifacts;
- a preferred `verify_integrity` entry point that requires both Ed25519 signature verification and complete artifact-bundle byte verification;
- `verify_against_manifest`, which requires the source `AssessmentContract`, calls `EvidenceManifest::validate_against`, binds the exact attempt ID and all environment/runtime/task/policy fields, and requires a unique `EnvironmentRecord` artifact with an `IndependentCustodian` storage scope and a digest over the exact serialized signed receipt bytes;
- invalidated-receipt binding rules: overall outcome must be `invalidated` or `insufficient_evidence`, and no criterion may contain a graded outcome (`demonstrated`, `partially_demonstrated`, or `not_demonstrated`);
- signature generation and verification over the exact typed receipt payload, with the trusted key ID and public key supplied by the caller;
- a native `praxis-attempt-receipt-verify` CLI that accepts an explicit receipt, verifier-selected key ID/public key, and explicit artifact-ID-to-file mappings, then calls the combined integrity verifier.

The native tests include lifecycle-prefix invalidation, producer-phase ordering, receipt mutation, replay, self-weakened policy, launch-topology negative controls, missing/extra/substituted artifact bytes, and valid/invalid Ed25519 key/signature cases.

The JSON Schema fixture is schema-only: its example signature and event digests are placeholders and are not cryptographically valid. Rust unit tests construct and sign a synthetic receipt and exercise mutation, replay, policy weakening, chain, launch topology and artifact-byte negative controls.

A bounded CI smoke supervisor now launches the production VM, observes the QEMU process command line through `/proc`, queries QMP status/network/PCI/block topology (including the inserted block image's read-only flag), observes the NixOS serial welcome banner, and emits an explicitly unsigned `ci-launch-smoke-not-attempt-evidence` report. Its Python validators have negative controls for network backends, forwarding, shared filesystems, unexpected PCI networking, extra/persistent block images and path-prefix confusion. The new exact-head workflow is validating this production-launch path; until that workflow passes, no production-launch runtime success is claimed.

The Rust binding API now references the receipt from an existing Evidence Manifest as an `EnvironmentRecord`; it does not change the v1 manifest schema or add a required field. The caller still has to add the receipt artifact before computing/attesting the manifest's own integrity digest. The API is not yet called by a durable capture pipeline or Holochain zome.

Not yet implemented: a durable host supervisor for real candidate attempts, CSPRNG nonce generation, supervisor key custody and rotation, trusted key distribution/rotation policy, protected artifact storage and retrieval, reset/attempt lifecycle capture integrated with `PraxisAttemptReceiptV1`, Evidence Manifest persistence/integrity-digest production, and independently administered assessor observation. The CLI is only a verifier: it trusts the key ID/public key supplied by the operator and is not a key registry or authority service. The CI smoke report is not a signed receipt and must not be converted into candidate evidence. The `PraxisAttemptReceiptV1` sidecar remains separately versioned; the caller must bind it to the manifest through the explicit Rust method and retain private artifact bytes under independent custody.

## 6. Production offline VM versus NixOS test harness

The NixOS integration test boots the shared guest service module through the NixOS test framework. That harness provides its own control transport and tests service behavior. It does not boot the production QEMU `vmVariant` with `-nic none`, no host-store mount and no shared directories. A separate CI-only production launcher smoke script has now been added to inspect the actual QEMU process and QMP topology. Until its exact-head workflow passes, its checks are implementation and test coverage, not a successful production-boot result. Even after a pass, it proves only the observed launch topology and boot marker for that CI run—not candidate integrity, a fully sealed attempt or hypervisor security.

Production launch isolation requires a separate host-launched test that:

1. evaluates the exact pinned flake and records the resulting launch command;
2. starts the production VM with host-controlled QMP and serial capture only;
3. verifies the configured QEMU device topology and absence of network/shared-folder/forwarded-port devices from the host side;
4. performs the attempt lifecycle and final observation without mounting a host directory or Nix store into the guest;
5. destroys the VM and confirms that candidate state does not persist into the next attempt.

Until that test exists, report production offline isolation as statically evaluated and built, not runtime verified.

## 7. Negative controls

Before using receipts for a candidate study, test at least:

- replay of a valid guest observation from another attempt;
- a missing, duplicated, reordered or substituted event;
- wrong environment, blueprint, task or tool-policy digest;
- unexpected QEMU network, shared-folder or writable-store device;
- missing host receipt despite plausible guest output;
- guest validator output with the wrong nonce or schema version;
- guest-reported healthy service with a root-owned or incorrectly sandboxed process;
- a service that passes HTTP health but listens on a wildcard interface;
- a writable system path outside the declared state directory;
- VM reset that accidentally retains a prior attempt's writable state;
- control-channel loss during candidate execution or final observation;
- assessor decision referencing an artifact absent from the sealed bundle.

Report rejection rates by attack class. A single aggregate negative-control count can hide a completely uncovered failure class.

## 8. Non-goals and issuance boundary

This protocol and the current Rust receipt verifier do not create a credential, prove identity, accredit an issuer or assessor, establish psychometric validity, or authorize employment decisions. A valid receipt signature establishes that the payload was signed by the private key corresponding to the verifier-supplied public key. It does not make host observations true, attest the host kernel, defeat guest-root tampering, or prove assessor independence. Host receipts establish bounded execution provenance; guest observations establish bounded runtime facts under an explicit trust assumption; human assessors interpret demonstrated capability. None can substitute for another.

Credential issuance remains held until the separate cryptographic proof, credential-status, identity, issuer-authority, assessor-authority, challenge and appeal obligations are implemented and independently validated.
