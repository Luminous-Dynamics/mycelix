//! Test-only filesystem fault harness around the real ResourceOwnerV1 admission path.
//!
//! The journal is single-host, single-writer and process-durable. flock excludes a
//! second writer of the same local file. It is not a replicated store or consensus.
//! The fake provider has a durable idempotency ledger so the harness can distinguish
//! owner reservation from provider application and lost acknowledgement.

use super::*;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdout, Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant};

#[cfg(unix)]
use std::os::fd::AsRawFd;

#[cfg(unix)]
unsafe extern "C" {
    fn flock(fd: i32, operation: i32) -> i32;
}

#[cfg(unix)]
fn lock_exclusive(file: &File) -> io::Result<()> {
    const LOCK_EX: i32 = 2;
    const LOCK_NB: i32 = 4;
    // SAFETY: flock only observes the live file descriptor and does not retain
    // or mutate Rust memory. The descriptor remains owned by the File.
    let result = unsafe { flock(file.as_raw_fd(), LOCK_EX | LOCK_NB) };
    if result == 0 {
        Ok(())
    } else {
        Err(io::Error::last_os_error())
    }
}

#[cfg(not(unix))]
fn lock_exclusive(_file: &File) -> io::Result<()> {
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        "the local crash harness requires POSIX flock",
    ))
}

#[cfg(target_os = "linux")]
#[repr(C)]
struct LinuxTimespec {
    tv_sec: i64,
    tv_nsec: i64,
}

#[cfg(target_os = "linux")]
unsafe extern "C" {
    fn clock_gettime(clock_id: i32, time: *mut LinuxTimespec) -> i32;
}

/// Linux CLOCK_MONOTONIC is shared by all processes on this host, making these
/// timestamps suitable for checking overlap between independent child processes.
#[cfg(target_os = "linux")]
fn monotonic_timestamp_ns() -> u128 {
    const CLOCK_MONOTONIC: i32 = 1;
    let mut now = LinuxTimespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: now is a valid writable timespec and clock_gettime does not retain it.
    let result = unsafe { clock_gettime(CLOCK_MONOTONIC, &mut now) };
    assert_eq!(result, 0, "CLOCK_MONOTONIC must be readable");
    (now.tv_sec as u128) * 1_000_000_000 + (now.tv_nsec as u128)
}

#[cfg(not(target_os = "linux"))]
fn monotonic_timestamp_ns() -> u128 {
    // CI qualification runs on Linux. This fallback uses wall-clock time only.
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .expect("system clock must be after UNIX epoch")
        .as_nanos()
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct ProcessAttemptEventV1 {
    schema: String,
    node_id: String,
    process_id: u32,
    capability_id: String,
    provider_idempotency_key: String,
    operation_id: String,
    fingerprint: String,
    invocation_monotonic_ns: u128,
    response_monotonic_ns: u128,
    outcome: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct ProviderApplyCommandV1 {
    idempotency_key: String,
    request: EffectRequestV1,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct ProcessRaceHistoryV1 {
    schema: String,
    scope: String,
    operation_id: String,
    fingerprint: String,
    events: Vec<ProcessAttemptEventV1>,
    checker_history: serde_json::Value,
    runtime_mapping: serde_json::Value,
    observed_reservation_count: usize,
    observed_provider_effect_count: usize,
    claim_ceiling: Vec<String>,
}

fn emit_process_event(event: &ProcessAttemptEventV1) {
    println!(
        "LISE_PROCESS_EVENT {}",
        serde_json::to_string(event).expect("process event must serialize")
    );
    io::stdout().flush().expect("process event must flush");
}

fn read_process_event(reader: &mut std::io::BufReader<ChildStdout>) -> ProcessAttemptEventV1 {
    use std::io::BufRead;
    let marker = "LISE_PROCESS_EVENT ";
    loop {
        let mut line = String::new();
        assert!(
            reader.read_line(&mut line).expect("read process event") > 0,
            "child exited before emitting its process event"
        );
        let Some(marker_offset) = line.find(marker) else {
            continue;
        };
        let payload = &line[marker_offset + marker.len()..];
        let json_end = payload
            .find('}')
            .expect("process event JSON must have a closing brace");
        return serde_json::from_str(&payload[..=json_end])
            .expect("process event must be valid JSON");
    }
}

fn wait_for_file(path: &Path, description: &str) {
    let deadline = Instant::now() + Duration::from_secs(15);
    while !path.exists() {
        assert!(
            Instant::now() < deadline,
            "timed out waiting for {description}"
        );
        thread::sleep(Duration::from_millis(2));
    }
}

fn persist_process_history_if_requested(history: &ProcessRaceHistoryV1) -> io::Result<()> {
    let Ok(path) = std::env::var("LISE_PROCESS_HISTORY_OUT") else {
        return Ok(());
    };
    let path = PathBuf::from(path);
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let bytes = serde_json::to_vec_pretty(history)
        .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error))?;
    fs::write(path, bytes)
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct OwnerJournalRecordV1 {
    schema: u32,
    owner_id: String,
    request: EffectRequestV1,
    receipt: EffectReceiptV1,
}

#[derive(Debug)]
enum DurableReserveOutcome {
    Reserved,
    AlreadyReserved,
    Denied,
    Indeterminate,
}

/// A process-locked append-only journal around ResourceOwnerV1.
///
/// A successful Reserved result means the owner admission record was appended
/// and sync_all completed before a caller may dispatch to the provider. Any
/// persistence error poisons this instance and returns Indeterminate; it never
/// grants permission to dispatch from an uncertain write.
struct JournaledOwnerV1 {
    owner: ResourceOwnerV1,
    journal: File,
    poisoned: bool,
}

impl JournaledOwnerV1 {
    fn open(path: &Path, owner_id: &str, current_authority_epoch: u64) -> io::Result<Self> {
        let mut journal = OpenOptions::new()
            .create(true)
            .read(true)
            .append(true)
            .open(path)?;
        lock_exclusive(&journal)?;

        let mut contents = String::new();
        journal.read_to_string(&mut contents)?;
        if !contents.is_empty() && !contents.ends_with('\n') {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "torn owner journal tail; refusing to recover or authorize",
            ));
        }

        let mut owner = ResourceOwnerV1::new(owner_id, current_authority_epoch);
        for line in contents.lines() {
            let record: OwnerJournalRecordV1 = serde_json::from_str(line).map_err(|error| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("invalid owner record: {error}"),
                )
            })?;
            if record.schema != 1
                || record.owner_id != owner_id
                || record.request.scope.owner_id != owner_id
                || record.request.scope != record.receipt.scope
                || record.receipt.capability_nonce.trim().is_empty()
                || record.receipt.effect_units != record.request.effect_units
                || record.receipt.owner_sequence != owner.next_sequence
                || owner
                    .operations
                    .contains_key(&record.request.scope.operation_id)
                || owner
                    .consumed_nonces
                    .contains(&record.receipt.capability_nonce)
            {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "owner journal invariant failed; refusing recovery",
                ));
            }
            owner
                .consumed_nonces
                .insert(record.receipt.capability_nonce.clone());
            owner.operations.insert(
                record.request.scope.operation_id.clone(),
                (record.request, record.receipt),
            );
            owner.next_sequence = owner.next_sequence.checked_add(1).ok_or_else(|| {
                io::Error::new(io::ErrorKind::InvalidData, "owner sequence exhausted")
            })?;
        }

        Ok(Self {
            owner,
            journal,
            poisoned: false,
        })
    }

    fn reserve(
        &mut self,
        capability: &EffectCapabilityV1,
        request: &EffectRequestV1,
        now_unix: i64,
    ) -> DurableReserveOutcome {
        if self.poisoned {
            return DurableReserveOutcome::Indeterminate;
        }
        match self.owner.commit(capability, request, now_unix) {
            CommitOutcome::Committed(receipt) => {
                let record = OwnerJournalRecordV1 {
                    schema: 1,
                    owner_id: request.scope.owner_id.clone(),
                    request: request.clone(),
                    receipt: receipt.clone(),
                };
                let mut bytes = match serde_json::to_vec(&record) {
                    Ok(bytes) => bytes,
                    Err(_) => {
                        self.poisoned = true;
                        return DurableReserveOutcome::Indeterminate;
                    }
                };
                bytes.push(b'\n');
                if self
                    .journal
                    .write_all(&bytes)
                    .and_then(|()| self.journal.sync_all())
                    .is_err()
                {
                    self.poisoned = true;
                    return DurableReserveOutcome::Indeterminate;
                }
                DurableReserveOutcome::Reserved
            }
            CommitOutcome::AlreadyCommitted(_) => DurableReserveOutcome::AlreadyReserved,
            CommitOutcome::Denied(_) => DurableReserveOutcome::Denied,
        }
    }

    fn reserved_count(&self) -> usize {
        self.owner.committed_effect_count()
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct ProviderJournalRecordV1 {
    schema: u32,
    idempotency_key: String,
    operation_fingerprint: String,
    operation_id: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ProviderApplyOutcome {
    Applied,
    AlreadyApplied,
    Conflict,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ProviderQueryOutcome {
    ConfirmedApplied,
    NotFound,
    Conflict,
}

/// Deterministic fake provider with its own durable idempotency ledger.
/// This does not model any real provider or independently observed effect.
struct IdempotentFakeProviderV1 {
    journal: File,
    records: BTreeMap<String, ProviderJournalRecordV1>,
}

impl IdempotentFakeProviderV1 {
    fn open(path: &Path) -> io::Result<Self> {
        let mut journal = OpenOptions::new()
            .create(true)
            .read(true)
            .append(true)
            .open(path)?;
        lock_exclusive(&journal)?;

        let mut contents = String::new();
        journal.read_to_string(&mut contents)?;
        if !contents.is_empty() && !contents.ends_with('\n') {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "torn provider journal tail; refusing provider recovery",
            ));
        }

        let mut records = BTreeMap::new();
        for line in contents.lines() {
            let record: ProviderJournalRecordV1 = serde_json::from_str(line).map_err(|error| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("invalid provider record: {error}"),
                )
            })?;
            if record.schema != 1 {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "unknown provider journal schema",
                ));
            }
            if let Some(existing) = records.get(&record.idempotency_key) {
                if existing != &record {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "provider idempotency key was reused with a different operation",
                    ));
                }
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "duplicate provider journal record",
                ));
            }
            records.insert(record.idempotency_key.clone(), record);
        }

        Ok(Self { journal, records })
    }

    fn apply_once(
        &mut self,
        owner_id: &str,
        request: &EffectRequestV1,
    ) -> io::Result<ProviderApplyOutcome> {
        let idempotency_key = format!("{}:{}", owner_id, request.scope.operation_id);
        self.apply_once_with_key(&idempotency_key, request)
    }

    fn apply_once_with_key(
        &mut self,
        idempotency_key: &str,
        request: &EffectRequestV1,
    ) -> io::Result<ProviderApplyOutcome> {
        let operation_fingerprint = serde_json::to_string(request)
            .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error))?;
        if let Some(existing) = self.records.get(idempotency_key) {
            return Ok(if existing.operation_fingerprint == operation_fingerprint {
                ProviderApplyOutcome::AlreadyApplied
            } else {
                ProviderApplyOutcome::Conflict
            });
        }

        let record = ProviderJournalRecordV1 {
            schema: 1,
            idempotency_key: idempotency_key.to_owned(),
            operation_fingerprint,
            operation_id: request.scope.operation_id.clone(),
        };
        let mut bytes = serde_json::to_vec(&record)
            .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error))?;
        bytes.push(b'\n');
        self.journal.write_all(&bytes)?;
        self.journal.sync_all()?;
        self.records.insert(idempotency_key.to_owned(), record);
        Ok(ProviderApplyOutcome::Applied)
    }

    /// Read-only lookup of the provider-owned idempotency record for one
    /// original logical operation. This is the reconciliation path: callers
    /// must not resubmit a mutation merely because its acknowledgement was lost.
    fn query_once(
        &self,
        owner_id: &str,
        request: &EffectRequestV1,
    ) -> io::Result<ProviderQueryOutcome> {
        let idempotency_key = format!("{}:{}", owner_id, request.scope.operation_id);
        self.query_once_with_key(&idempotency_key, request)
    }

    fn query_once_with_key(
        &self,
        idempotency_key: &str,
        request: &EffectRequestV1,
    ) -> io::Result<ProviderQueryOutcome> {
        let operation_fingerprint = serde_json::to_string(request)
            .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error))?;
        Ok(match self.records.get(idempotency_key) {
            Some(existing) if existing.operation_fingerprint == operation_fingerprint => {
                ProviderQueryOutcome::ConfirmedApplied
            }
            Some(_) => ProviderQueryOutcome::Conflict,
            None => ProviderQueryOutcome::NotFound,
        })
    }

    fn effect_count(&self) -> usize {
        self.records.len()
    }
}

fn scope(operation_id: &str, digest: &str) -> OperationScopeV1 {
    OperationScopeV1 {
        owner_id: "owner-1".into(),
        principal_id: "principal-1".into(),
        actor_id: "agent-1".into(),
        workload_id: "workload-1".into(),
        action: "write".into(),
        resource: "resource-1".into(),
        purpose: "approved-change".into(),
        operation_id: operation_id.into(),
        operation_digest: digest.into(),
        recipient: "destination-1".into(),
        unit: "mutation".into(),
        authority_epoch: 7,
    }
}

fn capability(nonce: &str, operation_id: &str, digest: &str) -> EffectCapabilityV1 {
    let grant = VerifiedOwnerGrantV1::from_owner_verified_facts(
        scope(operation_id, digest),
        5,
        100,
        200,
        nonce.into(),
    )
    .expect("test-only owner grant must be structurally valid");
    EffectCapabilityV1::from_verified_owner_grant(grant)
}

fn request(operation_id: &str, digest: &str) -> EffectRequestV1 {
    EffectRequestV1 {
        scope: scope(operation_id, digest),
        effect_units: 3,
    }
}

static NEXT_TEMP_ID: AtomicU64 = AtomicU64::new(1);

struct TempArea {
    path: PathBuf,
}

impl TempArea {
    fn new(label: &str) -> Self {
        let id = NEXT_TEMP_ID.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "lise-effect-boundary-{label}-{}-{id}",
            std::process::id()
        ));
        // A prior abruptly terminated test may have left this PID-scoped path
        // behind. Remove it before creating files so stale markers (especially
        // the deliberately absent provider-ack path) cannot affect the next run.
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("temporary test directory must be created");
        Self { path }
    }

    fn file(&self, name: &str) -> PathBuf {
        self.path.join(name)
    }
}

impl Drop for TempArea {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

const CHILD_MODE: &str = "LISE_DURABLE_SANDBOX_CHILD_MODE";
const CHILD_OWNER_PATH: &str = "LISE_DURABLE_SANDBOX_OWNER_PATH";
const CHILD_PROVIDER_PATH: &str = "LISE_DURABLE_SANDBOX_PROVIDER_PATH";
const CHILD_START_PATH: &str = "LISE_DURABLE_SANDBOX_START_PATH";
const CHILD_LOSER_DONE_PATH: &str = "LISE_DURABLE_SANDBOX_LOSER_DONE_PATH";
const CHILD_RETRY_PATH: &str = "LISE_DURABLE_SANDBOX_RETRY_PATH";
const CHILD_PROVIDER_REQUEST_PATH: &str = "LISE_DURABLE_SANDBOX_PROVIDER_REQUEST_PATH";
const CHILD_PROVIDER_START_PATH: &str = "LISE_DURABLE_SANDBOX_PROVIDER_START_PATH";
const CHILD_PROVIDER_APPLIED_PATH: &str = "LISE_DURABLE_SANDBOX_PROVIDER_APPLIED_PATH";
const CHILD_PROVIDER_ACK_PATH: &str = "LISE_DURABLE_SANDBOX_PROVIDER_ACK_PATH";
const CHILD_NODE_ID: &str = "LISE_DURABLE_SANDBOX_NODE_ID";

fn child_process_until_killed(mode: &str, owner_path: &Path, provider_path: &Path) -> Child {
    let executable = std::env::current_exe().expect("test executable path");
    Command::new(executable)
        .arg("--exact")
        .arg("effect_boundary::durable_sandbox::subprocess_fault_hook")
        .arg("--nocapture")
        .env(CHILD_MODE, mode)
        .env(CHILD_OWNER_PATH, owner_path)
        .env(CHILD_PROVIDER_PATH, provider_path)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("fault-injection child must start")
}

fn child_process_for_shared_race(
    mode: &str,
    owner_path: &Path,
    provider_path: &Path,
    start_path: &Path,
    loser_done_path: &Path,
    retry_path: &Path,
    provider_request_path: &Path,
    provider_start_path: &Path,
    provider_applied_path: &Path,
    provider_ack_path: &Path,
    node_id: &str,
) -> Child {
    let executable = std::env::current_exe().expect("test executable path");
    Command::new(executable)
        .arg("--exact")
        .arg("effect_boundary::durable_sandbox::subprocess_fault_hook")
        .arg("--nocapture")
        .env(CHILD_MODE, mode)
        .env(CHILD_OWNER_PATH, owner_path)
        .env(CHILD_PROVIDER_PATH, provider_path)
        .env(CHILD_START_PATH, start_path)
        .env(CHILD_LOSER_DONE_PATH, loser_done_path)
        .env(CHILD_RETRY_PATH, retry_path)
        .env(CHILD_PROVIDER_REQUEST_PATH, provider_request_path)
        .env(CHILD_PROVIDER_START_PATH, provider_start_path)
        .env(CHILD_PROVIDER_APPLIED_PATH, provider_applied_path)
        .env(CHILD_PROVIDER_ACK_PATH, provider_ack_path)
        .env(CHILD_NODE_ID, node_id)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("shared-journal child must start")
}

fn child_process_for_fake_provider(
    owner_path: &Path,
    provider_path: &Path,
    request_path: &Path,
    provider_start_path: &Path,
    applied_path: &Path,
) -> Child {
    let executable = std::env::current_exe().expect("test executable path");
    Command::new(executable)
        .arg("--exact")
        .arg("effect_boundary::durable_sandbox::subprocess_fault_hook")
        .arg("--nocapture")
        .env(CHILD_MODE, "provider_apply_drop_ack")
        .env(CHILD_OWNER_PATH, owner_path)
        .env(CHILD_PROVIDER_PATH, provider_path)
        .env(CHILD_PROVIDER_REQUEST_PATH, request_path)
        .env(CHILD_PROVIDER_START_PATH, provider_start_path)
        .env(CHILD_PROVIDER_APPLIED_PATH, applied_path)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("separate fake-provider process must start")
}

fn wait_for_child_line(reader: &mut std::io::BufReader<ChildStdout>, expected_marker: &str) {
    use std::io::BufRead;
    loop {
        let mut line = String::new();
        assert!(
            reader.read_line(&mut line).expect("read child readiness") > 0,
            "child exited before readiness marker {expected_marker}"
        );
        // libtest may prefix stdout with its own test-name/status text.
        if line.contains(expected_marker) {
            return;
        }
    }
}

fn wait_for_child_ready(child: &mut Child) {
    use std::io::{BufRead, BufReader};
    let stdout = child.stdout.take().expect("child stdout is piped");
    let mut reader = BufReader::new(stdout);
    let mut ready = false;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).expect("child stdout read") == 0 {
            break;
        }
        if line.contains("LISE_READY") {
            ready = true;
            break;
        }
    }
    assert!(ready, "child did not reach the declared fault point");
}

#[test]
fn subprocess_fault_hook() {
    let Ok(mode) = std::env::var(CHILD_MODE) else {
        return;
    };
    let owner_path = PathBuf::from(std::env::var(CHILD_OWNER_PATH).expect("child owner path"));
    let provider_path =
        PathBuf::from(std::env::var(CHILD_PROVIDER_PATH).expect("child provider path"));

    match mode.as_str() {
        "provider_apply_drop_ack" => {
            let request_path = PathBuf::from(
                std::env::var(CHILD_PROVIDER_REQUEST_PATH).expect("provider request path"),
            );
            let provider_start_path = PathBuf::from(
                std::env::var(CHILD_PROVIDER_START_PATH).expect("provider start path"),
            );
            let applied_path = PathBuf::from(
                std::env::var(CHILD_PROVIDER_APPLIED_PATH).expect("provider applied marker path"),
            );
            wait_for_file(
                &provider_start_path,
                "requester's provider-dispatch barrier",
            );
            wait_for_file(&request_path, "provider apply request");
            let command: ProviderApplyCommandV1 =
                serde_json::from_slice(&fs::read(&request_path).unwrap())
                    .expect("provider request must be valid JSON");
            assert_eq!(
                command.idempotency_key,
                "cap-shared-race|op-shared-race|digest-shared-race"
            );
            assert_eq!(command.request.scope.operation_id, "op-shared-race");
            assert_eq!(command.request.scope.operation_digest, "digest-shared-race");
            let provider_invocation_ns = monotonic_timestamp_ns();
            let mut provider = IdempotentFakeProviderV1::open(&provider_path).unwrap();
            assert_eq!(
                provider
                    .apply_once_with_key(&command.idempotency_key, &command.request)
                    .unwrap(),
                ProviderApplyOutcome::Applied
            );
            drop(provider);

            // This out-of-band marker is visible only to the fault controller.
            // The requester's acknowledgement path is deliberately never written.
            let provider_event = ProcessAttemptEventV1 {
                schema: "LISE-PROCESS-ATTEMPT-1".into(),
                node_id: "provider-p".into(),
                process_id: std::process::id(),
                capability_id: "cap-shared-race".into(),
                provider_idempotency_key: command.idempotency_key,
                operation_id: "op-shared-race".into(),
                fingerprint: "digest-shared-race".into(),
                invocation_monotonic_ns: provider_invocation_ns,
                response_monotonic_ns: monotonic_timestamp_ns(),
                outcome: "PROVIDER_APPLIED_ACK_DROPPED".into(),
            };
            let bytes = serde_json::to_vec_pretty(&provider_event).unwrap();
            fs::write(&applied_path, bytes).unwrap();
        }
        "shared_journal_race" => {
            let start_path =
                PathBuf::from(std::env::var(CHILD_START_PATH).expect("child start path"));
            let loser_done_path =
                PathBuf::from(std::env::var(CHILD_LOSER_DONE_PATH).expect("child loser-done path"));
            let retry_path =
                PathBuf::from(std::env::var(CHILD_RETRY_PATH).expect("child retry path"));
            let node_id = std::env::var(CHILD_NODE_ID).expect("child node id");
            println!("LISE_WAITING_FOR_START {node_id}");
            io::stdout().flush().unwrap();
            wait_for_file(&start_path, "shared race start signal");
            let invocation_monotonic_ns = monotonic_timestamp_ns();
            let operation = request("op-shared-race", "digest-shared-race");

            match JournaledOwnerV1::open(&owner_path, "owner-1", 7) {
                Ok(mut owner) => {
                    assert!(matches!(
                        owner.reserve(
                            &capability("cap-shared-race", "op-shared-race", "digest-shared-race",),
                            &operation,
                            120
                        ),
                        DurableReserveOutcome::Reserved
                    ));

                    // Keep the winning reserve response open until the other
                    // process has invoked the same operation and encountered the
                    // writer lock. This creates a real overlapping history.
                    wait_for_file(&loser_done_path, "competing process lock attempt");
                    let reserve_event = ProcessAttemptEventV1 {
                        schema: "LISE-PROCESS-ATTEMPT-1".into(),
                        node_id: node_id.clone(),
                        process_id: std::process::id(),
                        capability_id: "cap-shared-race".into(),
                        provider_idempotency_key: "cap-shared-race|op-shared-race|digest-shared-race".into(),
                        operation_id: "op-shared-race".into(),
                        fingerprint: "digest-shared-race".into(),
                        invocation_monotonic_ns,
                        response_monotonic_ns: monotonic_timestamp_ns(),
                        outcome: "RESERVATION_GRANTED".into(),
                    };
                    emit_process_event(&reserve_event);

                    let provider_request_path = PathBuf::from(
                        std::env::var(CHILD_PROVIDER_REQUEST_PATH).expect("provider request path"),
                    );
                    let provider_ack_path = PathBuf::from(
                        std::env::var(CHILD_PROVIDER_ACK_PATH).expect("provider ack path"),
                    );
                    let provider_command = ProviderApplyCommandV1 {
                        idempotency_key:
                            "cap-shared-race|op-shared-race|digest-shared-race".into(),
                        request: operation.clone(),
                    };
                    fs::write(
                        &provider_request_path,
                        serde_json::to_vec(&provider_command).unwrap(),
                    )
                    .expect("provider apply request must be written");
                    let request_event = ProcessAttemptEventV1 {
                        schema: "LISE-PROCESS-ATTEMPT-1".into(),
                        node_id,
                        process_id: std::process::id(),
                        capability_id: "cap-shared-race".into(),
                        provider_idempotency_key:
                            "cap-shared-race|op-shared-race|digest-shared-race".into(),
                        operation_id: "op-shared-race".into(),
                        fingerprint: "digest-shared-race".into(),
                        invocation_monotonic_ns,
                        response_monotonic_ns: monotonic_timestamp_ns(),
                        outcome: "PROVIDER_REQUEST_SENT".into(),
                    };
                    emit_process_event(&request_event);
                    let provider_start_path = PathBuf::from(
                        std::env::var(CHILD_PROVIDER_START_PATH).expect("provider start path"),
                    );
                    fs::write(&provider_start_path, b"dispatch\n")
                        .expect("provider dispatch barrier must be released");

                    // The independent provider process applies and persists the
                    // effect, but its response is fault-dropped. This requester
                    // remains blocked until the parent kills it at that boundary.
                    wait_for_file(
                        &provider_ack_path,
                        "provider acknowledgement deliberately withheld",
                    );
                }
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                    // This is an internal retry wait, not a completed call. The
                    // logical reserve invocation remains open until the same
                    // operation is retried after the winner process is killed.
                    fs::write(
                        &loser_done_path,
                        b"contender invoked and observed owner lock\n",
                    )
                    .unwrap();
                    let waiting_event = ProcessAttemptEventV1 {
                        schema: "LISE-PROCESS-ATTEMPT-1".into(),
                        node_id: node_id.clone(),
                        process_id: std::process::id(),
                        capability_id: "cap-shared-race".into(),
                        provider_idempotency_key:
                            "cap-shared-race|op-shared-race|digest-shared-race".into(),
                        operation_id: "op-shared-race".into(),
                        fingerprint: "digest-shared-race".into(),
                        invocation_monotonic_ns,
                        response_monotonic_ns: monotonic_timestamp_ns(),
                        outcome: "OWNER_LOCK_WAITING_FOR_RETRY".into(),
                    };
                    emit_process_event(&waiting_event);
                    wait_for_file(&retry_path, "parent release after winner crash");

                    let mut owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7)
                        .expect("same-host owner lock must be released after winner death");
                    assert!(matches!(
                        owner.reserve(
                            &capability(
                                "cap-shared-race",
                                "op-shared-race",
                                "digest-shared-race",
                            ),
                            &operation,
                            120
                        ),
                        DurableReserveOutcome::AlreadyReserved
                    ));
                    let provider = IdempotentFakeProviderV1::open(&provider_path).unwrap();
                    assert_eq!(
                        provider
                            .query_once_with_key(
                                "cap-shared-race|op-shared-race|digest-shared-race",
                                &operation,
                            )
                            .unwrap(),
                        ProviderQueryOutcome::ConfirmedApplied
                    );
                    let retry_event = ProcessAttemptEventV1 {
                        schema: "LISE-PROCESS-ATTEMPT-1".into(),
                        node_id,
                        process_id: std::process::id(),
                        capability_id: "cap-shared-race".into(),
                        provider_idempotency_key:
                            "cap-shared-race|op-shared-race|digest-shared-race".into(),
                        operation_id: "op-shared-race".into(),
                        fingerprint: "digest-shared-race".into(),
                        invocation_monotonic_ns,
                        response_monotonic_ns: monotonic_timestamp_ns(),
                        outcome: "RESERVATION_EXISTING_AND_PROVIDER_RECONCILED_APPLIED".into(),
                    };
                    emit_process_event(&retry_event);
                }
                Err(error) => panic!("shared owner journal open failed unexpectedly: {error}"),
            }
        }
        "recover_shared_journal_race" => {
            let node_id = std::env::var(CHILD_NODE_ID).expect("child node id");
            let invocation_monotonic_ns = monotonic_timestamp_ns();
            let mut owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7).unwrap();
            assert!(matches!(
                owner.reserve(
                    &capability(
                        "cap-shared-race",
                        "op-shared-race",
                        "digest-shared-race",
                    ),
                    &request("op-shared-race", "digest-shared-race"),
                    120
                ),
                DurableReserveOutcome::AlreadyReserved
            ));
            let provider = IdempotentFakeProviderV1::open(&provider_path).unwrap();
            assert_eq!(
                provider
                    .query_once_with_key(
                        "cap-shared-race|op-shared-race|digest-shared-race",
                        &request("op-shared-race", "digest-shared-race"),
                    )
                    .unwrap(),
                ProviderQueryOutcome::ConfirmedApplied
            );
            let event = ProcessAttemptEventV1 {
                schema: "LISE-PROCESS-ATTEMPT-1".into(),
                node_id,
                process_id: std::process::id(),
                capability_id: "cap-shared-race".into(),
                provider_idempotency_key: "cap-shared-race|op-shared-race|digest-shared-race"
                    .into(),
                operation_id: "op-shared-race".into(),
                fingerprint: "digest-shared-race".into(),
                invocation_monotonic_ns,
                response_monotonic_ns: monotonic_timestamp_ns(),
                outcome: "RECOVERED_ALREADY_RESERVED_AND_PROVIDER_RECONCILED_APPLIED".into(),
            };
            emit_process_event(&event);
        }
        "reserved_before_dispatch" => {
            let mut owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7).unwrap();
            assert!(matches!(
                owner.reserve(
                    &capability("nonce-1", "op-1", "digest-1"),
                    &request("op-1", "digest-1"),
                    120
                ),
                DurableReserveOutcome::Reserved
            ));
            println!("LISE_READY reserved_before_dispatch");
            io::stdout().flush().unwrap();
            loop {
                thread::sleep(Duration::from_secs(1));
            }
        }
        "provider_applied_before_ack" => {
            let mut owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7).unwrap();
            assert!(matches!(
                owner.reserve(
                    &capability("nonce-1", "op-1", "digest-1"),
                    &request("op-1", "digest-1"),
                    120
                ),
                DurableReserveOutcome::Reserved
            ));
            let mut provider = IdempotentFakeProviderV1::open(&provider_path).unwrap();
            assert_eq!(
                provider
                    .apply_once("owner-1", &request("op-1", "digest-1"))
                    .unwrap(),
                ProviderApplyOutcome::Applied
            );
            println!("LISE_READY provider_applied_before_ack");
            io::stdout().flush().unwrap();
            loop {
                thread::sleep(Duration::from_secs(1));
            }
        }
        "second_writer" => {
            assert!(
                JournaledOwnerV1::open(&owner_path, "owner-1", 7).is_err(),
                "a second process must not open the same single-writer journal"
            );
        }
        other => panic!("unknown child mode: {other}"),
    }
}

#[test]
fn two_contending_processes_share_one_durable_reservation_and_recover_one_provider_effect() {
    let area = TempArea::new("shared-process-race");
    let owner_path = area.file("owner.wal");
    let provider_path = area.file("provider.wal");
    let start_path = area.file("go");
    let loser_done_path = area.file("loser-done");
    let retry_path = area.file("retry");
    let provider_request_path = area.file("provider-request.json");
    let provider_start_path = area.file("provider-start");
    let provider_applied_path = area.file("provider-applied.json");
    let provider_ack_path = area.file("provider-ack-deliberately-withheld");

    let mut provider_child = child_process_for_fake_provider(
        &owner_path,
        &provider_path,
        &provider_request_path,
        &provider_start_path,
        &provider_applied_path,
    );

    let mut child_a = child_process_for_shared_race(
        "shared_journal_race",
        &owner_path,
        &provider_path,
        &start_path,
        &loser_done_path,
        &retry_path,
        &provider_request_path,
        &provider_start_path,
        &provider_applied_path,
        &provider_ack_path,
        "worker-a",
    );
    let mut child_b = child_process_for_shared_race(
        "shared_journal_race",
        &owner_path,
        &provider_path,
        &start_path,
        &loser_done_path,
        &retry_path,
        &provider_request_path,
        &provider_start_path,
        &provider_applied_path,
        &provider_ack_path,
        "worker-b",
    );

    let mut stdout_a = std::io::BufReader::new(child_a.stdout.take().unwrap());
    let mut stdout_b = std::io::BufReader::new(child_b.stdout.take().unwrap());
    wait_for_child_line(&mut stdout_a, "LISE_WAITING_FOR_START worker-a");
    wait_for_child_line(&mut stdout_b, "LISE_WAITING_FOR_START worker-b");

    // Release both independent OS processes against one shared durable owner WAL.
    fs::write(&start_path, b"go\n").unwrap();
    let first_a = read_process_event(&mut stdout_a);
    let first_b = read_process_event(&mut stdout_b);

    assert_ne!(
        first_a.process_id, first_b.process_id,
        "the contenders must be distinct operating-system processes"
    );
    assert_ne!(first_a.node_id, first_b.node_id);

    let (winner_event, loser_wait_event, winner_stdout, loser_stdout, winner_child, loser_child) =
        if first_a.outcome == "RESERVATION_GRANTED"
            && first_b.outcome == "OWNER_LOCK_WAITING_FOR_RETRY"
        {
            (
                first_a,
                first_b,
                &mut stdout_a,
                &mut stdout_b,
                &mut child_a,
                &mut child_b,
            )
        } else if first_b.outcome == "RESERVATION_GRANTED"
            && first_a.outcome == "OWNER_LOCK_WAITING_FOR_RETRY"
        {
            (
                first_b,
                first_a,
                &mut stdout_b,
                &mut stdout_a,
                &mut child_b,
                &mut child_a,
            )
        } else {
            panic!(
                "expected exactly one granted process and one lock-waiting process; got {} and {}",
                first_a.outcome, first_b.outcome
            );
        };

    assert_eq!(winner_event.operation_id, "op-shared-race");
    assert_eq!(loser_wait_event.operation_id, "op-shared-race");
    assert_eq!(winner_event.fingerprint, "digest-shared-race");
    assert_eq!(loser_wait_event.fingerprint, "digest-shared-race");
    assert!(
        loser_wait_event.invocation_monotonic_ns < winner_event.response_monotonic_ns,
        "the losing logical request must have been invoked before the winner's reserve response"
    );

    // The winner sent the operation to a separately spawned provider process.
    // That provider durably applied it and wrote only the fault-controller marker;
    // no provider acknowledgement is delivered back to the blocked winner.
    let request_event = read_process_event(winner_stdout);
    assert_eq!(request_event.outcome, "PROVIDER_REQUEST_SENT");
    assert_eq!(request_event.process_id, winner_event.process_id);
    assert_eq!(request_event.operation_id, winner_event.operation_id);
    wait_for_file(
        &provider_applied_path,
        "separate provider's durable apply marker",
    );
    let provider_event: ProcessAttemptEventV1 =
        serde_json::from_slice(&fs::read(&provider_applied_path).unwrap())
            .expect("provider applied marker must be valid JSON");
    assert_eq!(provider_event.outcome, "PROVIDER_APPLIED_ACK_DROPPED");
    assert_ne!(provider_event.process_id, winner_event.process_id);
    assert_ne!(provider_event.process_id, loser_wait_event.process_id);
    assert_eq!(provider_event.operation_id, winner_event.operation_id);
    assert!(
        provider_child
            .wait()
            .expect("separate provider exits after durable apply")
            .success(),
        "provider child must exit after writing its applied marker"
    );
    assert!(
        !provider_ack_path.exists(),
        "provider must not write an acknowledgement to the requester"
    );
    assert!(
        winner_child
            .try_wait()
            .expect("query blocked requester status")
            .is_none(),
        "requester must still be blocked after provider commit because its acknowledgement was dropped"
    );
    let acknowledgement_drop_event = ProcessAttemptEventV1 {
        schema: "LISE-PROCESS-ATTEMPT-1".into(),
        node_id: "fault-controller".into(),
        process_id: std::process::id(),
        capability_id: "cap-shared-race".into(),
        provider_idempotency_key:
            "cap-shared-race|op-shared-race|digest-shared-race".into(),
        operation_id: "op-shared-race".into(),
        fingerprint: "digest-shared-race".into(),
        invocation_monotonic_ns: provider_event.response_monotonic_ns,
        response_monotonic_ns: monotonic_timestamp_ns(),
        outcome: "PROVIDER_ACK_ABSENT_REQUESTER_STILL_BLOCKED".into(),
    };

    // Crash the blocked winner after provider commit but before its response.
    // Release the waiting contender to recover the reservation and query the
    // provider's durable ledger without repeating the mutation.
    winner_child
        .kill()
        .expect("kill blocked requester after provider commit and dropped ack");
    let _ = winner_child.wait().expect("reap killed requester");
    fs::write(&retry_path, b"retry\n").unwrap();

    let loser_retry_event = read_process_event(loser_stdout);
    assert_eq!(
        loser_retry_event.outcome,
        "RESERVATION_EXISTING_AND_PROVIDER_RECONCILED_APPLIED"
    );
    assert_eq!(loser_retry_event.process_id, loser_wait_event.process_id);
    assert_eq!(
        loser_retry_event.invocation_monotonic_ns,
        loser_wait_event.invocation_monotonic_ns
    );
    assert!(loser_retry_event.response_monotonic_ns > winner_event.response_monotonic_ns);
    assert!(
        loser_child
            .wait()
            .expect("reap recovered contender")
            .success(),
        "the recovering contender must complete successfully"
    );

    // A third, fresh process independently reopens both journals and verifies
    // that no second reservation or provider effect is present.
    let executable = std::env::current_exe().expect("test executable path");
    let mut recovery = Command::new(executable)
        .arg("--exact")
        .arg("effect_boundary::durable_sandbox::subprocess_fault_hook")
        .arg("--nocapture")
        .env(CHILD_MODE, "recover_shared_journal_race")
        .env(CHILD_OWNER_PATH, &owner_path)
        .env(CHILD_PROVIDER_PATH, &provider_path)
        .env(CHILD_NODE_ID, "recovery-worker")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("third recovery process must start");
    let mut recovery_stdout = std::io::BufReader::new(recovery.stdout.take().unwrap());
    let recovery_event = read_process_event(&mut recovery_stdout);
    assert!(
        recovery
            .wait()
            .expect("reap third recovery process")
            .success()
    );
    assert_eq!(
        recovery_event.outcome,
        "RECOVERED_ALREADY_RESERVED_AND_PROVIDER_RECONCILED_APPLIED"
    );
    assert!(
        recovery_event.invocation_monotonic_ns > loser_retry_event.response_monotonic_ns,
        "third-process verification must follow contender recovery"
    );

    let owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7).unwrap();
    assert_eq!(owner.reserved_count(), 1);
    drop(owner);
    let provider = IdempotentFakeProviderV1::open(&provider_path).unwrap();
    assert_eq!(provider.effect_count(), 1);
    drop(provider);

    let winner_replica = if winner_event.node_id == "worker-a" {
        "r1"
    } else {
        "r2"
    };
    let loser_replica = if loser_wait_event.node_id == "worker-a" {
        "r1"
    } else {
        "r2"
    };
    let checker_history = serde_json::json!({
        "schema": "lise-effect-history-v1",
        "id": "H-runtime-two-process-shared-journal-race",
        "initial": {
            "now": 120,
            "owner_epoch": 7,
            "term": 1,
            "leader": winner_replica,
            "connected": ["r1", "r2"],
            "alive": ["r1", "r2"],
            "revoked": [],
            "capabilities": {
                "cap-shared-race": {
                    "epoch": 7,
                    "not_before": 100,
                    "expires_at": 200
                }
            },
            "approved_operations": [{
                "op_id": "op-shared-race",
                "capability": "cap-shared-race",
                "fingerprint": "digest-shared-race",
                "expected_outcome": "applied"
            }],
            "durable_seq": 0
        },
        "concurrent_reservations": [
            {
                "call_id": winner_event.node_id,
                "capability": "cap-shared-race",
                "complete": winner_event.response_monotonic_ns,
                "coordination_available": true,
                "durable": true,
                "epoch": 7,
                "fencing_token": 1,
                "fingerprint": "digest-shared-race",
                "invoke": winner_event.invocation_monotonic_ns,
                "op_id": "op-shared-race",
                "replica": winner_replica,
                "result": "granted",
                "term": 1
            },
            {
                "call_id": loser_wait_event.node_id,
                "capability": "cap-shared-race",
                "complete": loser_retry_event.response_monotonic_ns,
                "coordination_available": true,
                "durable": true,
                "epoch": 7,
                "fencing_token": 1,
                "fingerprint": "digest-shared-race",
                "invoke": loser_wait_event.invocation_monotonic_ns,
                "op_id": "op-shared-race",
                "replica": loser_replica,
                "result": "existing",
                "term": 1
            }
        ],
        "events": [
            {
                "kind": "reserve",
                "decision": "grant",
                "durable": true,
                "epoch": 7,
                "fencing_token": 1,
                "fingerprint": "digest-shared-race",
                "op_id": "op-shared-race",
                "replica": winner_replica,
                "sequence": 1,
                "term": 1,
                "capability": "cap-shared-race"
            },
            {
                "kind": "reserve",
                "decision": "existing",
                "durable": true,
                "epoch": 7,
                "fencing_token": 1,
                "fingerprint": "digest-shared-race",
                "op_id": "op-shared-race",
                "replica": loser_replica,
                "sequence": 1,
                "term": 1,
                "capability": "cap-shared-race"
            },
            {
                "kind": "dispatch",
                "decision": "allow",
                "epoch": 7,
                "fencing_token": 1,
                "fingerprint": "digest-shared-race",
                "op_id": "op-shared-race",
                "replica": winner_replica,
                "term": 1,
                "capability": "cap-shared-race"
            },
            {
                "kind": "delivery",
                "fingerprint": "digest-shared-race",
                "idempotency_key": "cap-shared-race|op-shared-race|digest-shared-race",
                "op_id": "op-shared-race",
                "capability": "cap-shared-race"
            },
            {
                "kind": "provider_observation",
                "op_id": "op-shared-race",
                "status": "unknown"
            },
            {
                "kind": "reconcile",
                "effect_observed": true,
                "independent": true,
                "op_id": "op-shared-race",
                "status": "applied"
            }
        ],
        "expected_violations": []
    });

    let history = ProcessRaceHistoryV1 {
        schema: "LISE-PROCESS-RACE-HISTORY-1".into(),
        scope: "same-host independent processes sharing one local filesystem journal".into(),
        operation_id: "op-shared-race".into(),
        fingerprint: "digest-shared-race".into(),
        events: {
            let mut events = vec![
                winner_event,
                loser_wait_event,
                request_event,
                provider_event,
                acknowledgement_drop_event,
                loser_retry_event,
                recovery_event,
            ];
            events.sort_by_key(|event| event.response_monotonic_ns);
            events
        },
        checker_history,
        runtime_mapping: serde_json::json!({
            "capability_identity": "cap-shared-race maps to the test-only one-shot nonce used as the abstract #6971 capability key; no signed or authenticated capability token is minted or verified",
            "replica_labels": "worker-a and worker-b are same-host process labels mapped to r1/r2 only for the #6971 checker input; no leader election is implemented",
            "term_and_fencing_token": "constant value 1 for the single-writer reference trace; not a measured consensus term or provider-enforced fencing token",
            "dispatch_event": "test-harness IPC request to a separate fake-provider OS process after a durable owner reservation; not a production dispatch authorization adapter",
            "provider_reconciliation": "read-only query of the fake provider's separate durable idempotency journal; not independent physical settlement observation"
        }),
        observed_reservation_count: 1,
        observed_provider_effect_count: 1,
        claim_ceiling: vec![
            "Exercises real independent OS processes contending on one shared local filesystem journal and POSIX flock.".into(),
            "Checks overlapping invocation/response intervals using Linux CLOCK_MONOTONIC on the same kernel.".into(),
            "Exercises a separate fake-provider OS process that durably applies the effect while its acknowledgement path is withheld from the requester.".into(),
            "Records the fault controller's observation that the acknowledgement file is absent while the requester process remains alive, then kills that blocked requester.".into(),
            "Exercises abrupt requester death after provider commit and before any provider response is returned to that requester; the same contender then performs read-only reconciliation.".into(),
            "The generated concurrent history must pass the pinned independent #6971 checker.".into(),
            "The checker adapter uses replica labels r1/r2 and fixed term/fencing_token=1 as single-writer fixture constants; it does not measure consensus leadership or provider-side generation fencing.".into(),
            "The cap-shared-race checker identity maps to a test-only one-shot nonce; signed/authenticated capability issuance and verification are not exercised.".into(),
            "The dispatch event maps a test-harness IPC request to the fake provider after reservation; production dispatch authorization is not exercised.".into(),
            "Provider reconciliation is a read-only query of the fake provider's separate journal, not external settlement or physical observation.".into(),
            "Does not establish separate physical hosts, network partitions, distributed consensus, NFS semantics, power-loss durability, or real-provider behavior.".into(),
        ],
    };
    persist_process_history_if_requested(&history)
        .expect("machine-readable process history must persist when requested");
}

#[test]
fn abrupt_process_death_after_reservation_recovers_and_completes_once() {
    let area = TempArea::new("reservation-crash");
    let owner_path = area.file("owner.wal");
    let provider_path = area.file("provider.wal");

    let mut child =
        child_process_until_killed("reserved_before_dispatch", &owner_path, &provider_path);
    wait_for_child_ready(&mut child);
    child
        .kill()
        .expect("kill child at reservation/dispatch boundary");
    let _ = child.wait().expect("reap killed child");

    let mut owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7).unwrap();
    assert!(matches!(
        owner.reserve(
            &capability("nonce-1", "op-1", "digest-1"),
            &request("op-1", "digest-1"),
            120
        ),
        DurableReserveOutcome::AlreadyReserved
    ));
    let mut provider = IdempotentFakeProviderV1::open(&provider_path).unwrap();
    assert_eq!(
        provider
            .apply_once("owner-1", &request("op-1", "digest-1"))
            .unwrap(),
        ProviderApplyOutcome::Applied
    );
    assert_eq!(provider.effect_count(), 1);
    assert_eq!(owner.reserved_count(), 1);
}

#[test]
fn abrupt_process_death_after_provider_apply_before_ack_retries_by_same_key() {
    let area = TempArea::new("provider-crash");
    let owner_path = area.file("owner.wal");
    let provider_path = area.file("provider.wal");

    let mut child =
        child_process_until_killed("provider_applied_before_ack", &owner_path, &provider_path);
    wait_for_child_ready(&mut child);
    child
        .kill()
        .expect("kill child after durable provider apply");
    let _ = child.wait().expect("reap killed child");

    let mut owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7).unwrap();
    assert!(matches!(
        owner.reserve(
            &capability("nonce-1", "op-1", "digest-1"),
            &request("op-1", "digest-1"),
            120
        ),
        DurableReserveOutcome::AlreadyReserved
    ));
    let mut provider = IdempotentFakeProviderV1::open(&provider_path).unwrap();
    assert_eq!(
        provider
            .apply_once("owner-1", &request("op-1", "digest-1"))
            .unwrap(),
        ProviderApplyOutcome::AlreadyApplied
    );
    assert_eq!(provider.effect_count(), 1);
}

#[test]
fn provider_read_only_lookup_distinguishes_absent_match_and_changed_fingerprint() {
    let area = TempArea::new("provider-read-only-query");
    let mut provider = IdempotentFakeProviderV1::open(&area.file("provider.wal")).unwrap();
    let provider_key = "cap-query|op-query|digest-query";

    assert_eq!(
        provider
            .query_once_with_key(provider_key, &request("op-query", "digest-query"))
            .unwrap(),
        ProviderQueryOutcome::NotFound
    );
    assert_eq!(
        provider
            .apply_once_with_key(provider_key, &request("op-query", "digest-query"))
            .unwrap(),
        ProviderApplyOutcome::Applied
    );
    assert_eq!(
        provider
            .query_once_with_key(provider_key, &request("op-query", "digest-query"))
            .unwrap(),
        ProviderQueryOutcome::ConfirmedApplied
    );
    assert_eq!(
        provider
            .query_once_with_key(provider_key, &request("op-query", "different-digest"))
            .unwrap(),
        ProviderQueryOutcome::Conflict
    );
    assert_eq!(provider.effect_count(), 1);
}

#[test]
fn same_host_second_process_cannot_open_the_owner_journal() {
    let area = TempArea::new("writer-lock");
    let owner_path = area.file("owner.wal");
    let provider_path = area.file("provider.wal");
    let _owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7).unwrap();

    let status = child_process_until_killed("second_writer", &owner_path, &provider_path)
        .wait()
        .expect("second-writer child exits");
    assert!(status.success(), "second writer should fail closed");
}

#[test]
fn isolated_replica_journals_expose_the_split_brain_counterexample() {
    let area = TempArea::new("split-brain");
    let cap = capability("shared-nonce", "op-1", "digest-1");
    let req = request("op-1", "digest-1");

    let mut replica_a = JournaledOwnerV1::open(&area.file("replica-a.wal"), "owner-1", 7).unwrap();
    let mut replica_b = JournaledOwnerV1::open(&area.file("replica-b.wal"), "owner-1", 7).unwrap();

    assert!(matches!(
        replica_a.reserve(&cap, &req, 120),
        DurableReserveOutcome::Reserved
    ));
    assert!(matches!(
        replica_b.reserve(&cap, &req, 120),
        DurableReserveOutcome::Reserved
    ));
    assert_eq!(replica_a.reserved_count(), 1);
    assert_eq!(replica_b.reserved_count(), 1);
}

#[test]
fn torn_owner_journal_tail_fails_closed_instead_of_resurrecting_nonce() {
    let area = TempArea::new("torn-tail");
    let owner_path = area.file("owner.wal");
    {
        let mut owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7).unwrap();
        assert!(matches!(
            owner.reserve(
                &capability("nonce-1", "op-1", "digest-1"),
                &request("op-1", "digest-1"),
                120
            ),
            DurableReserveOutcome::Reserved
        ));
    }
    let mut journal = OpenOptions::new().append(true).open(&owner_path).unwrap();
    journal.write_all(b"{partial").unwrap();
    journal.sync_all().unwrap();

    assert!(JournaledOwnerV1::open(&owner_path, "owner-1", 7).is_err());
}

#[test]
fn same_provider_key_with_changed_operation_fingerprint_is_a_conflict() {
    let area = TempArea::new("provider-key-conflict");
    let mut provider = IdempotentFakeProviderV1::open(&area.file("provider.wal")).unwrap();

    assert_eq!(
        provider
            .apply_once("owner-1", &request("op-1", "digest-1"))
            .unwrap(),
        ProviderApplyOutcome::Applied
    );
    assert_eq!(
        provider
            .apply_once("owner-1", &request("op-1", "substituted-digest"))
            .unwrap(),
        ProviderApplyOutcome::Conflict
    );
    assert_eq!(provider.effect_count(), 1);
}
