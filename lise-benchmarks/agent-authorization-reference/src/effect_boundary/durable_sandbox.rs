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
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::Duration;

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

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
struct OwnerJournalRecordV1 {
    schema: u32,
    owner_id: String,
    request: EffectRequestV1,
    receipt: EffectReceiptV1,
}

#[derive(Debug)]
enum DurableReserveOutcome {
    Reserved(EffectReceiptV1),
    AlreadyReserved(EffectReceiptV1),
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
                DurableReserveOutcome::Reserved(receipt)
            }
            CommitOutcome::AlreadyCommitted(receipt) => {
                DurableReserveOutcome::AlreadyReserved(receipt)
            }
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
        let operation_fingerprint = serde_json::to_string(request)
            .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error))?;
        if let Some(existing) = self.records.get(&idempotency_key) {
            return Ok(if existing.operation_fingerprint == operation_fingerprint {
                ProviderApplyOutcome::AlreadyApplied
            } else {
                ProviderApplyOutcome::Conflict
            });
        }

        let record = ProviderJournalRecordV1 {
            schema: 1,
            idempotency_key: idempotency_key.clone(),
            operation_fingerprint,
            operation_id: request.scope.operation_id.clone(),
        };
        let mut bytes = serde_json::to_vec(&record)
            .map_err(|error| io::Error::new(io::ErrorKind::InvalidData, error))?;
        bytes.push(b'\n');
        self.journal.write_all(&bytes)?;
        self.journal.sync_all()?;
        self.records.insert(idempotency_key, record);
        Ok(ProviderApplyOutcome::Applied)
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
        "reserved_before_dispatch" => {
            let mut owner = JournaledOwnerV1::open(&owner_path, "owner-1", 7).unwrap();
            assert!(matches!(
                owner.reserve(
                    &capability("nonce-1", "op-1", "digest-1"),
                    &request("op-1", "digest-1"),
                    120
                ),
                DurableReserveOutcome::Reserved(_)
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
                DurableReserveOutcome::Reserved(_)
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
        DurableReserveOutcome::AlreadyReserved(_)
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
        DurableReserveOutcome::AlreadyReserved(_)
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
        DurableReserveOutcome::Reserved(_)
    ));
    assert!(matches!(
        replica_b.reserve(&cap, &req, 120),
        DurableReserveOutcome::Reserved(_)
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
            DurableReserveOutcome::Reserved(_)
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
