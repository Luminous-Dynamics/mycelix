#!/usr/bin/env python3
"""Boot the production NixOS VM launcher and inspect its host-visible topology.

This is a smoke test, not a candidate assessment or a signed attempt receipt.
It uses a host-local QMP socket, /proc command-line inspection, and the guest
serial boot banner. No host directory, Nix store mount, or network device is
exposed to the guest by this test.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import queue
import socket
import subprocess
import tempfile
import threading
import time
from typing import Any
from datetime import datetime, timezone

LAB_DIR = Path(__file__).resolve().parents[1]
BOOT_MARKER = b"Reached target Multi-User System"
MAX_LOG_BYTES = 2 * 1024 * 1024


def canonical_json(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode("utf-8")


def read_qmp_message(reader: Any) -> dict[str, Any]:
    line = reader.readline()
    if not line:
        raise RuntimeError("QMP connection closed before a response")
    try:
        message = json.loads(line)
    except json.JSONDecodeError as error:
        raise RuntimeError(f"invalid QMP JSON line: {line[:200]!r}") from error
    if not isinstance(message, dict):
        raise RuntimeError("QMP returned a non-object message")
    return message


def qmp_command(sock: socket.socket, reader: Any, command: str, request_id: int) -> Any:
    payload = {"execute": command, "id": request_id}
    sock.sendall(canonical_json(payload) + b"\r\n")
    while True:
        message = read_qmp_message(reader)
        if "event" in message:
            continue
        if message.get("id") != request_id:
            continue
        if "error" in message:
            raise RuntimeError(f"QMP {command} failed: {message['error']}")
        if "return" not in message:
            raise RuntimeError(f"QMP {command} returned no result")
        return message["return"]


def path_is_within(path: str | Path, directory: Path) -> bool:
    """Resolve path components before checking containment; string prefixes are unsafe."""
    try:
        Path(path).resolve().relative_to(directory.resolve())
        return True
    except (OSError, ValueError):
        return False


def validate_qemu_argv(argv: list[str], temp_dir: Path, qmp_path: Path) -> None:
    if not argv or "qemu-system-x86_64" not in Path(argv[0]).name:
        raise RuntimeError("launcher did not exec qemu-system-x86_64")

    nic_values = [argv[index + 1] for index, value in enumerate(argv[:-1]) if value == "-nic"]
    if nic_values != ["none"]:
        raise RuntimeError(f"expected exactly one '-nic none', got {nic_values!r}")

    forbidden_flags = {"-net", "-netdev", "-virtfs", "-fsdev"}
    present = [value for value in argv if value in forbidden_flags]
    if present:
        raise RuntimeError(f"unexpected network or shared-filesystem QEMU flags: {present!r}")

    lowered = [value.lower() for value in argv]
    forbidden_tokens = (
        "hostfwd=",
        "guestfwd=",
        "virtio-net",
        "e1000",
        "virtio-9p",
        "vhost-user-fs",
        "virtiofs",
        "org.qemu.guest_agent.0",
    )
    for token in forbidden_tokens:
        if any(token in value for value in lowered):
            raise RuntimeError(f"unexpected QEMU device/forwarding token: {token}")

    qmp_values = [argv[index + 1] for index, value in enumerate(argv[:-1]) if value == "-qmp"]
    if len(qmp_values) != 1 or str(qmp_path) not in qmp_values[0]:
        raise RuntimeError("expected exactly one host-local QMP Unix socket")

    drive_values = [argv[index + 1] for index, value in enumerate(argv[:-1]) if value == "-drive"]
    if len(drive_values) != 1:
        raise RuntimeError(
            "expected exactly one QEMU block image (the generated Nix store image); "
            f"got {drive_values!r}"
        )
    drive_file = next(
        (token[5:] for token in drive_values[0].split(",") if token.startswith("file=")),
        None,
    )
    if not drive_file or not path_is_within(drive_file, temp_dir):
        raise RuntimeError("Nix store image is not confined to the supervisor temp directory")
    if Path(drive_file).name != "store.img":
        raise RuntimeError(f"unexpected QEMU block image path: {drive_file!r}")


def walk_pci_devices(value: Any):
    if isinstance(value, dict):
        if "class_info" in value:
            yield value
        for child in value.values():
            yield from walk_pci_devices(child)
    elif isinstance(value, list):
        for child in value:
            yield from walk_pci_devices(child)


def network_pci_devices(pci_topology: Any) -> list[dict[str, Any]]:
    found: list[dict[str, Any]] = []
    for device in walk_pci_devices(pci_topology):
        info = device.get("class_info")
        if not isinstance(info, dict):
            continue
        class_value = info.get("class")
        try:
            numeric_class = int(class_value, 0) if isinstance(class_value, str) else int(class_value)
        except (TypeError, ValueError):
            numeric_class = -1
        description = str(info.get("desc", "")).lower()
        if (numeric_class >= 0 and (numeric_class & 0xFF00) == 0x0200) or any(
            word in description for word in ("ethernet", "network controller")
        ):
            found.append(device)
    return found


def store_block_files(block_devices: Any) -> list[str]:
    if not isinstance(block_devices, list):
        raise RuntimeError("QMP query-block returned a non-list")
    files: list[str] = []
    for device in block_devices:
        if not isinstance(device, dict):
            continue
        inserted = device.get("inserted")
        if isinstance(inserted, dict) and inserted.get("file"):
            files.append(str(inserted["file"]))
    return files


def validate_block_layout(block_devices: Any, temp_dir: Path) -> list[str]:
    files = store_block_files(block_devices)
    inserted_images = [
        device["inserted"]
        for device in block_devices
        if isinstance(device, dict)
        and isinstance(device.get("inserted"), dict)
        and device["inserted"].get("file")
    ]
    if len(files) != 1 or len(inserted_images) != 1:
        raise RuntimeError(f"unexpected block image topology: {files!r}")
    if not path_is_within(files[0], temp_dir):
        raise RuntimeError("QEMU store image escaped the host supervisor temp directory")
    if Path(files[0]).name != "store.img":
        raise RuntimeError(f"unexpected block image topology: {files!r}")
    if inserted_images[0].get("ro") is not True:
        raise RuntimeError("QEMU store image is not read-only")
    return files


def read_proc_argv(pid: int) -> list[str]:
    raw = Path(f"/proc/{pid}/cmdline").read_bytes()
    return [item.decode("utf-8", errors="replace") for item in raw.split(b"\0") if item]


def wait_for_qmp(process: subprocess.Popen[bytes], qmp_path: Path, timeout: float) -> socket.socket:
    deadline = time.monotonic() + timeout
    last_error: OSError | None = None
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"QEMU exited before QMP became available (exit {process.returncode})")
        candidate = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        candidate.settimeout(5)
        try:
            candidate.connect(str(qmp_path))
            return candidate
        except OSError as error:
            last_error = error
            candidate.close()
            time.sleep(0.2)
    raise RuntimeError(f"QMP socket did not become available: {last_error}")


def require_tmpfs_store_overlay() -> dict[str, bool]:
    """Read the evaluated NixOS VM profile; the image remains read-only."""
    config = ".#nixosConfigurations.linux-admin-lab.config.virtualisation.vmVariant.virtualisation"
    values: dict[str, bool] = {}
    for attribute in ("writableStore", "writableStoreUseTmpfs", "useNixStoreImage", "mountHostNixStore"):
        result = subprocess.run(
            ["nix", "eval", "--json", f"{config}.{attribute}"],
            cwd=LAB_DIR,
            check=True,
            capture_output=True,
            text=True,
        )
        value = json.loads(result.stdout)
        if not isinstance(value, bool):
            raise RuntimeError(f"Nix option {attribute} did not evaluate to a boolean")
        values[attribute] = value
    expected = {
        "writableStore": True,
        "writableStoreUseTmpfs": True,
        "useNixStoreImage": True,
        "mountHostNixStore": False,
    }
    if values != expected:
        raise RuntimeError(f"unexpected Nix store isolation profile: {values!r}")
    return values


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout-seconds", type=int, default=180)
    args = parser.parse_args()
    if not 30 <= args.timeout_seconds <= 600:
        parser.error("--timeout-seconds must be between 30 and 600")

    build = subprocess.run(
        ["nix", "build", ".#linux-admin-vm", "--no-link", "--print-out-paths"],
        cwd=LAB_DIR,
        check=True,
        capture_output=True,
        text=True,
    )
    output_paths = [line.strip() for line in build.stdout.splitlines() if line.strip().startswith("/nix/store/")]
    if not output_paths:
        raise RuntimeError(f"nix build emitted no output path; stderr={build.stderr[-2000:]!r}")
    vm_path = Path(output_paths[-1])
    launchers = sorted((vm_path / "bin").glob("run-*-vm"))
    if len(launchers) != 1:
        raise RuntimeError(f"expected one generated VM launcher, got {launchers!r}")
    launcher = launchers[0]

    profile = json.loads((LAB_DIR / "profile.json").read_text(encoding="utf-8"))
    receipt: dict[str, Any]
    start = time.monotonic()

    with tempfile.TemporaryDirectory(prefix="praxis-production-vm-") as temp_name:
        temp_dir = Path(temp_name)
        qmp_path = temp_dir / "qmp.sock"
        env = os.environ.copy()
        env.update(
            {
                "TMPDIR": str(temp_dir),
                "USE_TMPDIR": "1",
                "NIX_DISK_IMAGE": "",
                "QEMU_OPTS": f"-qmp unix:{qmp_path},server=on,wait=off",
            }
        )

        process = subprocess.Popen(
            [str(launcher)],
            cwd=LAB_DIR,
            env=env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            bufsize=0,
            start_new_session=True,
        )

        log = bytearray()
        log_lock = threading.Lock()

        def capture_serial() -> None:
            assert process.stdout is not None
            while True:
                chunk = process.stdout.read(8192)
                if not chunk:
                    return
                with log_lock:
                    log.extend(chunk)
                    if len(log) > MAX_LOG_BYTES:
                        del log[: len(log) - MAX_LOG_BYTES]

        reader_thread = threading.Thread(target=capture_serial, daemon=True)
        reader_thread.start()
        qmp_sock: socket.socket | None = None
        qmp_reader: Any = None
        try:
            qmp_sock = wait_for_qmp(process, qmp_path, timeout=45)
            qmp_reader = qmp_sock.makefile("rb")
            greeting = read_qmp_message(qmp_reader)
            if "QMP" not in greeting:
                raise RuntimeError("QMP greeting was missing its protocol marker")

            qmp_command(qmp_sock, qmp_reader, "qmp_capabilities", 1)

            boot_deadline = time.monotonic() + args.timeout_seconds
            while time.monotonic() < boot_deadline:
                if process.poll() is not None:
                    raise RuntimeError(
                        f"QEMU exited before the guest boot marker (exit {process.returncode})"
                    )
                with log_lock:
                    booted = BOOT_MARKER in bytes(log)
                if booted:
                    break
                time.sleep(0.25)
            else:
                with log_lock:
                    tail = bytes(log[-12000:]).decode("utf-8", errors="replace")
                raise RuntimeError(f"guest boot marker not observed within timeout; serial tail:\\n{tail}")

            status = qmp_command(qmp_sock, qmp_reader, "query-status", 2)
            netdevs = qmp_command(qmp_sock, qmp_reader, "query-netdev", 3)
            pci_topology = qmp_command(qmp_sock, qmp_reader, "query-pci", 4)
            block_devices = qmp_command(qmp_sock, qmp_reader, "query-block", 5)

            if not isinstance(status, dict) or status.get("status") != "running":
                raise RuntimeError(f"unexpected QEMU run state: {status!r}")
            if not isinstance(netdevs, list) or netdevs:
                raise RuntimeError(f"expected zero QEMU network backends, got {netdevs!r}")

            network_devices = network_pci_devices(pci_topology)
            if network_devices:
                raise RuntimeError(f"unexpected PCI network devices: {network_devices!r}")

            block_files = validate_block_layout(block_devices, temp_dir)
            argv = read_proc_argv(process.pid)
            validate_qemu_argv(argv, temp_dir, qmp_path)

            qemu_version_result = subprocess.run(
                [argv[0], "--version"], check=True, capture_output=True, text=True
            )
            normalized_argv = [value.replace(str(temp_dir), "$TMPDIR") for value in argv]
            normalized_argv = [
                value.replace(str(qmp_path), "$TMPDIR/qmp.sock") for value in normalized_argv
            ]

            receipt = {
                "schemaVersion": "praxis-production-vm-smoke.v1",
                "receiptKind": "ci-launch-smoke-not-attempt-evidence",
                "createdAt": datetime.now(timezone.utc).isoformat(),
                "environment": profile,
                "observationBoundary": {
                    "hostObserved": [
                        "QEMU process command line from /proc",
                        "QMP query-status",
                        "QMP query-netdev",
                        "QMP query-pci",
                        "QMP query-block",
                    ],
                    "guestReported": ["serial console boot banner"],
                    "notEstablished": [
                        "candidate performance",
                        "guest truth against a malicious guest-root candidate",
                        "cryptographic attestation",
                        "host/guest hypervisor security",
                        "independent assessor authority",
                    ],
                },
                "observations": {
                    "guestBootMarkerObserved": True,
                    "qemuStatus": status.get("status"),
                    "qemuNicNoneArgument": True,
                    "qemuNetworkBackendCount": len(netdevs),
                    "pciNetworkDeviceCount": len(network_devices),
                    "sharedFilesystemQemuFlagsAbsent": True,
                    "forwardedPortArgumentsAbsent": True,
                    "qemuGuestAgentDeviceAbsent": True,
                    "blockImageBasenames": [Path(value).name for value in block_files],
                    "onlyGeneratedNixStoreImageAttached": True,
                    "storeImageReadOnly": True,
                    "storeOverlayEnabled": True,
                    "storeOverlayBacking": "tmpfs",
                    "storeOverlayConfiguration": require_tmpfs_store_overlay(),
                    "qemuVersion": qemu_version_result.stdout.strip(),
                    "qemuArgvSha256": hashlib.sha256(canonical_json(normalized_argv)).hexdigest(),
                    "vmOutputPathDigest": hashlib.sha256(str(vm_path).encode()).hexdigest(),
                    "bootElapsedSeconds": round(time.monotonic() - start, 3),
                },
                "signature": None,
                "signed": False,
            }

            qmp_command(qmp_sock, qmp_reader, "quit", 6)
            exit_code = process.wait(timeout=15)
            if exit_code != 0:
                raise RuntimeError(f"QEMU exited unsuccessfully after QMP quit: {exit_code}")
        finally:
            if qmp_reader is not None:
                qmp_reader.close()
            if qmp_sock is not None:
                qmp_sock.close()
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)
            reader_thread.join(timeout=5)
            if process.stdin is not None:
                process.stdin.close()
            if process.stdout is not None:
                process.stdout.close()

    print(json.dumps(receipt, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, subprocess.CalledProcessError, RuntimeError, json.JSONDecodeError) as error:
        raise SystemExit(f"ERROR: {error}") from error
