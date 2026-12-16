from __future__ import annotations

import unittest
from pathlib import Path

from production_vm_smoke import (
    network_pci_devices,
    validate_block_layout,
    validate_qemu_argv,
)


class ProductionVmInspectionTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temp_dir = Path("/tmp/praxis-production-vm-test")
        self.qmp_path = self.temp_dir / "qmp.sock"

    def valid_argv(self) -> list[str]:
        return [
            "/nix/store/example-qemu/bin/qemu-system-x86_64",
            "-machine",
            "accel=kvm:tcg",
            "-m",
            "2048",
            "-smp",
            "2",
            "-nic",
            "none",
            "-drive",
            f"file={self.temp_dir}/store.img,format=raw",
            "-device",
            "virtio-blk-pci,drive=drive0",
            "-nographic",
            "-qmp",
            f"unix:{self.qmp_path},server=on,wait=off",
        ]

    def test_accepts_offline_store_only_launch(self) -> None:
        validate_qemu_argv(self.valid_argv(), self.temp_dir, self.qmp_path)

    def test_rejects_network_backend(self) -> None:
        argv = self.valid_argv() + ["-netdev", "user,id=net0"]
        with self.assertRaisesRegex(RuntimeError, "network or shared-filesystem"):
            validate_qemu_argv(argv, self.temp_dir, self.qmp_path)

    def test_rejects_forwarded_port(self) -> None:
        argv = self.valid_argv() + ["hostfwd=tcp::2222-:22"]
        with self.assertRaisesRegex(RuntimeError, "hostfwd"):
            validate_qemu_argv(argv, self.temp_dir, self.qmp_path)

    def test_rejects_shared_filesystem(self) -> None:
        argv = self.valid_argv() + ["-virtfs", "local,path=/tmp/share,mount_tag=share"]
        with self.assertRaisesRegex(RuntimeError, "network or shared-filesystem"):
            validate_qemu_argv(argv, self.temp_dir, self.qmp_path)

    def test_rejects_drive_path_with_allowed_directory_string_prefix(self) -> None:
        argv = self.valid_argv()
        drive_index = argv.index("-drive") + 1
        argv[drive_index] = (
            f"file={self.temp_dir}-evil/store.img,format=raw"
        )
        with self.assertRaisesRegex(RuntimeError, "not confined"):
            validate_qemu_argv(argv, self.temp_dir, self.qmp_path)

    def test_rejects_missing_nic_none(self) -> None:
        argv = [item for item in self.valid_argv() if item not in {"-nic", "none"}]
        with self.assertRaisesRegex(RuntimeError, "exactly one '-nic none'"):
            validate_qemu_argv(argv, self.temp_dir, self.qmp_path)

    def test_rejects_network_pci_device(self) -> None:
        topology = [
            {
                "bus": 0,
                "devices": [
                    {
                        "qdev_id": "net0",
                        "class_info": {"class": 512, "desc": "Ethernet controller"},
                    }
                ],
            }
        ]
        self.assertEqual(len(network_pci_devices(topology)), 1)

    def test_accepts_only_temporary_nix_store_image(self) -> None:
        blocks = [
            {
                "device": "drive0",
                "inserted": {"file": f"{self.temp_dir}/store.img", "ro": True},
            }
        ]
        self.assertEqual(
            validate_block_layout(blocks, self.temp_dir),
            [f"{self.temp_dir}/store.img"],
        )

    def test_rejects_writable_store_image(self) -> None:
        blocks = [
            {
                "device": "drive0",
                "inserted": {
                    "file": f"{self.temp_dir}/store.img",
                    "ro": False,
                },
            }
        ]
        with self.assertRaisesRegex(RuntimeError, "not read-only"):
            validate_block_layout(blocks, self.temp_dir)

    def test_rejects_persistent_root_disk(self) -> None:
        blocks = [
            {
                "device": "drive0",
                "inserted": {"file": f"{self.temp_dir}/store.img", "ro": True},
            },
            {
                "device": "drive1",
                "inserted": {"file": f"{self.temp_dir}/root.qcow2"},
            },
        ]
        with self.assertRaisesRegex(RuntimeError, "unexpected block image topology"):
            validate_block_layout(blocks, self.temp_dir)

    def test_rejects_store_image_outside_supervisor_tempdir(self) -> None:
        # The attacker-controlled path deliberately shares a string prefix
        # with the allowed temp directory. Resolved path containment, not
        # substring matching, must reject it.
        blocks = [
            {
                "device": "drive0",
                "inserted": {"file": "/tmp/praxis-production-vm-test-evil/store.img"},
            }
        ]
        with self.assertRaisesRegex(RuntimeError, "escaped the host supervisor"):
            validate_block_layout(blocks, self.temp_dir)


if __name__ == "__main__":
    unittest.main()
