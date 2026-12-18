# LISE durable effect sandbox v0.1

## Purpose

This is a test-only fault harness around the actual ResourceOwnerV1 admission path in effect_boundary.rs. It tests the boundary the in-memory reference does not cover: durable owner reservation, process restart, local writer exclusion, provider-side deduplication and uncertain outcomes.

No production capability minting path is introduced. The harness uses only the existing cfg(test) owner-grant constructor.

## Mechanism

- The owner journal is append-only JSONL. Each reservation record binds the owner, exact request, owner sequence and capability nonce.
- A successful Reserved result is returned only after the record has been appended and File::sync_all has completed. A persistence error poisons the current harness instance and returns Indeterminate; callers must not dispatch on that result.
- A same-host POSIX flock(LOCK_EX | LOCK_NB) prevents a second process from opening the same journal as another writer. A torn or malformed journal tail fails closed rather than silently dropping a possibly-consumed nonce.
- The fake provider maintains a separate durable idempotency journal in an independently spawned OS process. The race test uses the explicit key `capability|operation_id|fingerprint`; the stored fingerprint covers the full immutable request. The provider process commits and syncs the effect record, writes an out-of-band marker only for the fault controller, and deliberately does not write the requester's acknowledgement file.
- Tests kill a child process after durable owner reservation but before provider dispatch, and after provider application but before the caller can record/receive the acknowledgement.

## Exact-head test expectations

The tests check that:

1. Abrupt process death after reservation preserves the operation; restart can complete the pending approved operation once.
2. Abrupt process death after provider application but before acknowledgement is recovered through the same provider idempotency key, without a second simulated effect.
3. A second local process cannot acquire the same owner journal while its writer is alive.
4. A torn owner WAL tail cannot be interpreted as an empty or valid journal.
5. A provider idempotency key cannot be reused with a changed operation fingerprint.
6. Two replicas with separate local journals can both reserve the same nonce. This is a deliberate KNOWN COUNTEREXAMPLE, not a passing distributed-safety result.
7. Two independently spawned contender processes are released from one start barrier against the same owner WAL. One reserves durably; the other encounters the held writer lock and keeps the same logical request open until the winner dies. The winning reservation response and the losing retry response have overlapping invocation/response intervals recorded with Linux CLOCK_MONOTONIC.
8. The winning requester sends the stable operation/key to a separate fake-provider OS process and blocks waiting for an acknowledgement. The provider process durably applies the effect, writes only an out-of-band marker for the fault controller, and exits without writing an acknowledgement. The controller kills the still-blocked requester. The waiting contender reopens the owner journal, receives AlreadyReserved for the same operation identity, and performs a read-only provider-journal query that confirms the original effect. A third fresh process independently repeats the read-only owner/provider queries. The final observed reservation and fake-provider effect counts are both one; no second provider mutation is sent after UNKNOWN.
9. At the injected lost-ack boundary, the parent explicitly asserts that the acknowledgement file does not exist and the winning requester process is still alive/blocked after the provider's durable commit marker appears. Only then does it kill the requester. This rules out a false-positive test where the requester had already received an acknowledgement before the crash.

The process-race test emits a machine-readable LISE-PROCESS-RACE-HISTORY-1 JSON artifact when LISE_PROCESS_HISTORY_OUT is set. It includes the raw process events plus a native lise-effect-history-v1 history that is run through the exact pinned #6971 independent checker in CI.

## Semantics and claim ceiling

The durable reservation is the one-shot admission linearization point in this harness. Once reservation has succeeded, that exact approved operation is a pending obligation; a later retry may finish dispatch using the same idempotency key. This is necessary to avoid dropping approved work after a crash. Revocation/cancellation of already-reserved work requires a separately specified cancellation protocol; this harness does not invent one.

This demonstrates real independent OS-process contention on one host, recovery from a killed writer, and the behavior of a simulated provider with durable idempotency. The new race test checks overlapping invocation/response intervals across the two contenders. It does NOT test two physical hosts, network filesystems, cross-host partitions, consensus, leader election, a real provider, power-loss durability, or independent physical observation. POSIX flock semantics are local-host assumptions. A shared local filesystem path is not a replicated or consensus-backed store. Two isolated replica journals intentionally demonstrate that local durability and local writer exclusion do not provide global one-shot uniqueness.

Provider idempotency is a prerequisite for safe ambiguous-outcome retries in this fake path. Without a real provider's documented idempotency contract, an unknown result must remain blocked for reconciliation; do not infer exactly-once effects from this test.

The harness is compiled only under cfg(test). It is not a production storage adapter, provider client, credential issuer, or certification.


## Multi-process shared-journal race extension

The multi-process test is a deliberately intermediate qualification between the previous single-writer crash test and a true distributed deployment. Two separately spawned Rust test processes race for the same owner journal after a parent-controlled barrier. The journal's process lock prevents both from becoming writers. The winner performs the durable owner reservation and waits for the competing process to invoke the same logical request and encounter the held lock. Once the overlap is established, it sends the same exact operation and provider key to a separate fake-provider OS process. The provider process persists the effect and writes a controller-only marker, but never writes the acknowledgement path the requester is waiting on. The parent observes the controller marker, kills the still-blocked requester, releases the waiting process to recover the same reservation and read-only query the provider journal, and starts a third independent verification process.

Expected evidence:

- one reservation response: RESERVATION_GRANTED;
- one initial lock-wait event: OWNER_LOCK_WAITING_FOR_RETRY (not treated as a completed API response);
- one requester event: PROVIDER_REQUEST_SENT;
- one separate provider-process event: PROVIDER_APPLIED_ACK_DROPPED;
- waiting contender response after recovery: RESERVATION_EXISTING_AND_PROVIDER_RECONCILED_APPLIED;
- third-process read-only verification: RECOVERED_ALREADY_RESERVED_AND_PROVIDER_RECONCILED_APPLIED;
- one durable owner reservation and one fake-provider effect;
- no replacement operation ID or new idempotency key after uncertainty.

The waiting contender does not blind-retry the provider mutation. It reopens the owner journal to confirm the same reservation and calls the fake provider's read-only `query_once_with_key` method, which reads the original provider idempotency record without appending or changing provider state. The provider mutation and durable record write occur in a separate OS process; the controller marker is not sent to the blocked requester. The third process also uses only read-only queries.

The actual owner capability nonce, provider idempotency key and checker history all use the same capability identity (`cap-shared-race`), operation ID and fingerprint. Those identifiers are retained in every raw process event.

The test embeds an exact `lise-effect-history-v1` checker input in the emitted `LISE-PROCESS-RACE-HISTORY-1` artifact. The raw event stream contains seven events: one owner grant, one pending competing invocation, one provider request, one separate provider-process commit with dropped acknowledgement, one fault-controller observation that the acknowledgement is absent while the requester remains blocked, one read-only reconciliation response and one third-process verification. The provider event PID must differ from both contenders, and the controller event PID must differ from the provider and both contenders; neither event is an acknowledgement returned to the blocked requester. The GitHub workflow fetches the #6971 checker source from immutable commit `4b5709a132043461df0ab6f1fa150b0411e59cff`, verifies SHA-256 `1587ba5aad55ffaaa684547ad7b62b8445ad39fee26edda0a1627a5b6a10f86b`, and executes `check_history` on the captured concurrent reservation and effect history. The helper also checks that the two invocation/response intervals overlap and that exactly one call is `granted` while the exact retry is `existing`.

Before the Rust integration workflow, the adapter contract was exercised offline against the actual pinned #6971 checker source using the same history structure and synthetic monotonic timestamps. The positive history returned no violations. Four mutated histories were rejected as intended: `E_BLIND_RETRY_AFTER_UNKNOWN`, `E_RETRY_AFTER_CONFIRMED_APPLIED`, `E_NON_LINEARIZABLE_RESERVATION_HISTORY`, and `E_IDEMPOTENCY_KEY_MISMATCH`. This validates the native history shape and its oracle semantics; it is not a Rust process-execution or exact-head CI pass.

The checker result qualifies this captured same-host process history against #6971's bounded abstract reservation/effect contract. Its timestamps are meaningful only within the shared Linux host/kernel that produced them. The artifact keeps a separate top-level `runtime_mapping` object so the independent checker receives only its native `lise-effect-history-v1` schema. That metadata makes the limits explicit: `cap-shared-race` is the test-only one-shot nonce mapped to the abstract checker capability key, not a signed or authenticated credential; r1/r2 are labels for two local processes; `term=1` and `fencing_token=1` are fixed single-writer fixture constants, not measured consensus/provider fences; the dispatch event maps the harness IPC request to a separate fake-provider process after reservation, not a production dispatch gate; and the reconciliation query reads a fake provider journal, not external settlement or physical-world state. This is not proof of a general implementation linearizability property, two-host behavior, consensus, or real-provider semantics; those require the separately specified two-host protocol and exact artifact evidence.


## Next qualification: two independent hosts

The next real distributed experiment is specified in [TWO_HOST_FAULT_INJECTION_PROTOCOL_V0_1.md](TWO_HOST_FAULT_INJECTION_PROTOCOL_V0_1.md). It requires independent host kernels and disks, a real replicated owner/quorum adapter, a separately hosted provider simulator, controlled partitions and clock-uncertainty-aware event capture. This protocol is proposed, not executed. The same-host process-race test in this document does not satisfy it.
