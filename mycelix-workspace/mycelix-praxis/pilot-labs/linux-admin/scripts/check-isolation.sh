#!/usr/bin/env bash
set -euo pipefail

flake_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$flake_dir"

config=".#nixosConfigurations.linux-admin-lab.config.virtualisation.vmVariant.virtualisation"

expect_json() {
  local attribute="$1"
  local expected="$2"
  local actual
  actual="$(nix eval --json "$config.$attribute")"
  if [[ "$actual" != "$expected" ]]; then
    printf 'FAIL: %s expected %s, got %s\n' "$attribute" "$expected" "$actual" >&2
    exit 1
  fi
  printf 'PASS: %s = %s\n' "$attribute" "$actual"
}

expect_json restrictNetwork true
expect_json diskImage null
expect_json mountHostNixStore false
expect_json useNixStoreImage true
expect_json writableStore true
expect_json writableStoreUseTmpfs true
expect_json sharedDirectories '{}'
expect_json forwardPorts '[]'
expect_json qemu.networkingOptions '["-nic none"]'
expect_json qemu.guestAgent.enable false

root_fs_type="$(nix eval --raw '.#nixosConfigurations.linux-admin-lab.config.fileSystems."/".fsType')"
if [[ "$root_fs_type" != "tmpfs" ]]; then
  printf 'FAIL: root filesystem must be tmpfs, got %s\n' "$root_fs_type" >&2
  exit 1
fi
printf 'PASS: root filesystem is tmpfs\n'

allow_no_password="$(nix eval --json .#nixosConfigurations.linux-admin-lab.config.users.allowNoPasswordLogin)"
if [[ "$allow_no_password" != "true" ]]; then
  printf 'FAIL: guest-only no-password console login must be explicit\n' >&2
  exit 1
fi
printf 'PASS: guest-only no-password console login is explicitly enabled\n'

printf 'PASS: Linux admin VM isolation contract\n'
