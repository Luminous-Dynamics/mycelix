#!/usr/bin/env python3
"""Host-side smoke test of the production, no-NIC NixOS QEMU launcher.

This is deliberately separate from runNixOSTest: it starts the exact
linux-admin-vm flake app, observes the host QEMU process and QMP topology,
and captures the guest serial console. It does not grade a candidate.
"""

from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any


BOOT_TIMEOUT_SECONDS = 300
QMP_CONNECT_TIMEOUT_SECONDS = 240
POLL_SECONDS = 0.5


class LaunchTestError(RuntimeError):
    pass


def read_process_args(pid: int) -> list[str]:
    raw = Path(f"/proc/{pid}/cmdline").read_bytes()
    return [part.decode(errors="replace") for part in raw.split(b"\0") if part]


def find_qemu_process(qmp_path: str) -> tuple[int, list[str], str] | None:
    proc = Path("/proc")
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        try:
            args = read_process_args(pid)
            exe = os.path.basename(os.readlink(f"/proc/{pid}/exe"))
        except (FileNotFoundError, PermissionError, ProcessLookupError, OSError):
            continue
        if exe.startswith("qemu-system-x86_64") and any(qmp_path in arg for arg in args):
            return pid, args, os.readlink(f"/proc/{pid}/exe")
    return None


def qmp_read_response(stream: Any, expected_id: int, timeout: float = 10.0) -> dict[str, Any]:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = stream.readline()
        if not line:
            raise LaunchTestError("QMP closed before the expected response")
        try:
            message = json.loads(line)
        except json.JSONDecodeError as exc:
            raise LaunchTestError(f"invalid QMP JSON: {line!r}") from exc
        if message.get("id") == expected_id:
            if "error" in message:
                raise LaunchTestError(f"QMP command failed: {message['error']}")
            return message.get("return", {})
    raise LaunchTestError(f"timed out waiting for QMP response id {expected_id}")


def qmp_command(stream: Any, command: str, command_id: int, arguments: dict[str, Any] | None = None) -> Any:
    payload: dict[str, Any] = {"execute": command, "id": command_id}
    if arguments is not None:
        payload["arguments"] = arguments
    stream.write((json.dumps(payload, separators=(",", ":")) + "\r\n").encode())
    return qmp_read_response(stream, command_id)


def connect_qmp(path: str, deadline: float, process: subprocess.Popen[bytes], log_path: Path) -> tuple[socket.socket, Any]:
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise LaunchTestError(
                f"production VM launcher exited with status {process.returncode} before QMP was ready; "
                f"log tail:\n{tail(log_path)}"
            )
        if os.path.exists(path):
            connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            connection.settimeout(10)
            try:
                connection.connect(path)
                stream = connection.makefile("rwb", buffering=0)
                greeting_line = stream.readline()
                greeting = json.loads(greeting_line)
                if "QMP" not in greeting:
                    raise LaunchTestError(f"unexpected QMP greeting: {greeting}")
                qmp_command(stream, "qmp_capabilities", 1)
                return connection, stream
            except (OSError, json.JSONDecodeError, LaunchTestError):
                connection.close()
        time.sleep(POLL_SECONDS)
    raise LaunchTestError(
        f"QMP socket did not become ready within {QMP_CONNECT_TIMEOUT_SECONDS}s; "
        f"log tail:\n{tail(log_path)}"
    )


def tail(path: Path, limit: int = 6000) -> str:
    try:
        data = path.read_bytes()
    except FileNotFoundError:
        return "<no launcher log>"
    return data[-limit:].decode(errors="replace")


def walk_pci_devices(value: Any):
    if isinstance(value, dict):
        if "class_info" in value:
            yield value
        for nested in value.values():
            yield from walk_pci_devices(nested)
    elif isinstance(value, list):
        for nested in value:
            yield from walk_pci_devices(nested)


def is_network_pci_device(device: dict[str, Any]) -> bool:
    class_info = device.get("class_info") or {}
    class_code = class_info.get("class")
    description = str(class_info.get("desc", "")).lower()
    numeric_network_class = isinstance(class_code, int) and (
        class_code == 2 or (class_code >> 8) == 2
    )
    named_network_class = any(word in description for word in ("ethernet", "network controller"))
    return numeric_network_class or named_network_class


def verify_command_line(args: list[str]) -> dict[str, Any]:
    nic_indices = [i for i, arg in enumerate(args) if arg == "-nic"]
    if len(nic_indices) != 1 or nic_indices[0] + 1 >= len(args) or args[nic_indices[0] + 1] != "none":
        raise LaunchTestError(f"QEMU argv must contain exactly one '-nic none'; found indices {nic_indices}")

    forbidden_options = {"-net", "-netdev", "-virtfs", "-fsdev", "-smb"}
    present = [arg for arg in args if arg in forbidden_options]
    if present:
        raise LaunchTestError(f"QEMU argv contains forbidden networking/share options: {present}")

    joined = "\n".join(args)
    if "hostfwd=" in joined or "guestfwd=" in joined:
        raise LaunchTestError("QEMU argv contains a forwarded port")
    if "/nix/store" in joined and any(
        "/nix/store" in args[i + 1]
        for i, arg in enumerate(args[:-1])
        if arg in {"-drive", "-blockdev", "-virtfs", "-fsdev"}
    ):
        raise LaunchTestError("QEMU argv exposes a host Nix-store path as a drive/share")

    drive_args = [args[i + 1] for i, arg in enumerate(args[:-1]) if arg == "-drive"]
    if not drive_args or not any("store.img" in drive for drive in drive_args):
        raise LaunchTestError(f"expected the generated Nix store image drive; got {drive_args}")
    if any("NIX_DISK_IMAGE" in drive or "nixos.qcow2" in drive for drive in drive_args):
        raise LaunchTestError(f"unexpected persistent root disk configured: {drive_args}")

    device_args = [args[i + 1] for i, arg in enumerate(args[:-1]) if arg == "-device"]
    if any(
        marker in device.lower()
        for device in device_args
        for marker in ("virtio-net", "e1000", "rtl8139", "vmxnet")
    ):
        raise LaunchTestError(f"QEMU argv contains a network device: {device_args}")

    if "-nographic" not in args:
        raise LaunchTestError("production VM is expected to expose the serial console without graphics")

    return {
        "nicArgument": ["-nic", "none"],
        "networkAndShareOptionsAbsent": True,
        "forwardingAbsent": True,
        "hostNixStoreDriveOrShareAbsent": True,
        "nixStoreImageDrivePresent": True,
        "persistentRootDriveAbsent": True,
        "deviceArguments": device_args,
    }


def main() -> int:
    flake_dir = Path(__file__).resolve().parent.parent
    work_dir = Path(tempfile.mkdtemp(prefix="pxq-", dir="/tmp"))
    qmp_path = str(work_dir / "qmp.sock")
    serial_log = work_dir / "serial.log"
    fifo = work_dir / "stdin.fifo"
    os.mkfifo(fifo, 0o600)
    stdin_fd = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)

    command = [
        "nix", "run", "--offline", ".#linux-admin-vm", "--",
        "-qmp", f"unix:{qmp_path},server=on,wait=off",
    ]
    process: subprocess.Popen[bytes] | None = None
    connection: socket.socket | None = None
    log_handle = None

    try:
        log_handle = serial_log.open("wb")
        process = subprocess.Popen(
            command,
            cwd=flake_dir,
            stdin=stdin_fd,
            stdout=log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            close_fds=True,
        )

        connection, stream = connect_qmp(
            qmp_path,
            time.monotonic() + QMP_CONNECT_TIMEOUT_SECONDS,
            process,
            serial_log,
        )

        qmp_status = qmp_command(stream, "query-status", 2)
        pci = qmp_command(stream, "query-pci", 3)
        blocks = qmp_command(stream, "query-block", 4)

        qemu_process = None
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            qemu_process = find_qemu_process(qmp_path)
            if qemu_process:
                break
            time.sleep(POLL_SECONDS)
        if not qemu_process:
            raise LaunchTestError("could not locate the host QEMU process from its QMP socket argument")

        qemu_pid, qemu_args, qemu_exe = qemu_process
        argv_checks = verify_command_line(qemu_args)

        devices = list(walk_pci_devices(pci))
        network_devices = [device for device in devices if is_network_pci_device(device)]
        if network_devices:
            raise LaunchTestError(f"QMP reported network-class PCI devices: {network_devices}")

        inserted_blocks = [
            item.get("inserted", {})
            for item in blocks
            if item.get("inserted")
        ]
        block_files = [
            str(item.get("file", ""))
            for item in inserted_blocks
        ]
        if any(path.startswith("/nix/store/") for path in block_files):
            raise LaunchTestError(f"QMP reported a host Nix-store block path: {block_files}")
        if not any(path.endswith("/store.img") for path in block_files):
            raise LaunchTestError(f"QMP did not report the generated store image: {block_files}")
        if len(inserted_blocks) != 1:
            raise LaunchTestError(f"expected exactly one inserted block image (the read-only Nix store image); got {block_files}")

        boot_deadline = time.monotonic() + BOOT_TIMEOUT_SECONDS
        boot_log = ""
        while time.monotonic() < boot_deadline:
            boot_log = tail(serial_log, 30000)
            if "Startup finished in" in boot_log and "praxis-lab-health.service" in boot_log:
                break
            if process.poll() is not None:
                raise LaunchTestError(
                    f"QEMU exited with status {process.returncode} before guest boot completed; "
                    f"log tail:\n{boot_log}"
                )
            time.sleep(1)
        else:
            raise LaunchTestError(
                f"guest did not reach the boot-complete marker within {BOOT_TIMEOUT_SECONDS}s; "
                f"log tail:\n{boot_log[-12000:]}"
            )

        fault_marker = (
            "status=203/EXEC" in boot_log
            or "Failed at step EXEC spawning /usr/bin/python3" in boot_log
        )
        if not fault_marker:
            raise LaunchTestError(
                "guest reached boot completion but the seeded 203/EXEC fault was not visible on the host serial capture; "
                f"log tail:\n{boot_log[-12000:]}"
            )

        # Confirm the QEMU process is still alive after the guest reaches its
        # multi-user boot-complete marker.
        if process.poll() is not None:
            raise LaunchTestError(f"launcher exited after guest boot with status {process.returncode}")
        final_status = qmp_command(stream, "query-status", 5)
        if final_status.get("status") != "running":
            raise LaunchTestError(f"QEMU status is not running after guest boot: {final_status}")

        observation = {
            "schemaVersion": "praxis-production-qemu-launch-observation-0.1",
            "observationClass": "host-process-qmp-and-serial-smoke-test",
            "boundary": "CI host process argv + QMP read-only queries + guest serial output",
            "qemuExecutable": qemu_exe,
            "qemuPid": qemu_pid,
            "qemuStatus": final_status,
            "pciDeviceCount": len(devices),
            "networkClassPciDeviceCount": len(network_devices),
            "blockImageFiles": block_files,
            "bootCompleteObserved": True,
            "seeded203ExecFaultObserved": True,
            "commandLineChecks": argv_checks,
            "limitations": [
                "This is a host-side smoke test, not a signed or independently audited attestation.",
                "The QMP/serial observer is controlled by the CI test process and is not a deployed assessor service.",
                "The smoke test does not run a candidate task or prove candidate authorship.",
                "The configured tmpfs root and remaining VM policy are additionally covered by static NixOS evaluation; this observer does not independently inspect guest mount state.",
            ],
        }
        print(json.dumps(observation, indent=2, sort_keys=True))
        return 0

    except (OSError, subprocess.SubprocessError, LaunchTestError, json.JSONDecodeError) as exc:
        print(f"production VM launch test failed: {exc}", file=sys.stderr)
        print(f"launcher/serial log tail:\n{tail(serial_log, 12000)}", file=sys.stderr)
        return 1

    finally:
        if connection is not None:
            connection.close()
        if process is not None and process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait(timeout=5)
        if log_handle is not None:
            log_handle.close()
        os.close(stdin_fd)
        try:
            for item in work_dir.iterdir():
                item.unlink(missing_ok=True)
            work_dir.rmdir()
        except OSError:
            # Preserve diagnostics only if host cleanup fails.
            pass


if __name__ == "__main__":
    raise SystemExit(main())
