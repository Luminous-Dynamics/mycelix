# Praxis Linux administration pilot lab — seed v0.1

**Status:** reproducible environment scaffold / one diagnostic scenario seed / runtime test added; not a validated assessment.

This directory turns the Linux pilot blueprint into a declarative NixOS VM. It deliberately implements only one fault-diagnosis seed. Routine deployment, transfer forms, a hidden grader, evidence custody, candidate attempt transactions and independent scoring remain unimplemented.

## Reproducibility

The flake pins the same Nixpkgs revision already used by the Mycelix workspace lock. The versioned environment profile and tool policy are recorded in `profile.json` and `tool-policy.json`. The VM is x86_64 Linux only.

From this directory:

~~~bash
nix flake check --show-trace
bash scripts/check-isolation.sh
nix build .#linux-admin-vm --no-link --print-build-logs
nix build .#checks.x86_64-linux.linux-admin-runtime --no-link --print-build-logs
python3 scripts/emit_environment_binding.py > environment-binding.json
nix run .#linux-admin-vm
~~~

The candidate session opens on the VM's serial console. The initial account is a disposable training account; do not place real credentials, personal data or secrets in the VM.

## Isolation contract

The VM variant is configured with:

- QEMU `-nic none`, no forwarded ports and NixOS `virtualisation.restrictNetwork = true`;
- no `sharedDirectories`, no host filesystem mounts and no host Nix-store mount;
- a dedicated read-only Nix store image containing the declared guest closure;
- a tmpfs root filesystem (`diskImage = null`), so candidate changes are not persistent after QEMU exits;
- no QEMU guest agent;
- no SSH service;
- 2 vCPU and 2 GiB RAM.

The VM auto-logs into a console-only candidate account and explicitly enables no-password login; the account has passwordless wheel access to allow system administration. These are guest-only conveniences for the offline disposable VM, not production policies and not a least-privilege candidate-account design. The service under assessment has its own unprivileged identity and systemd sandbox controls.

These controls reduce accidental host exposure but do not make QEMU a formally verified security boundary. Run the VM on a patched host and do not mount sensitive host data into it.

## Current task seed

The preconfigured `praxis-lab-health.service` has a deterministic executable-path fault. The candidate brief states the recovery objective and safety constraints. The service target is a standard-library HTTP server bound only to `127.0.0.1:8080`.

Assessor-only detail and independent acceptance observations are documented in `assessor-notes.md`. That file is not copied into the guest. The candidate-visible brief is `candidate-brief.md`.

## Booted runtime test

`runtime-test.nix` adds a `pkgs.testers.runNixOSTest` check that boots a guest using the same `configuration.nix` module. It checks the seeded `203/EXEC` failure before applying a runtime-only systemd drop-in that corrects `ExecStart`. After recovery it verifies the HTTP response, loopback-only listener, effective service UID/GID, configured systemd hardening properties, and writable `StateDirectory` versus read-only `/etc` from the service's mount namespace.

The NixOS test driver needs its own control channel to inspect the guest. That test-harness transport is not the production VM configuration and does not establish offline isolation. The host/guest trust boundary and proposed outside-guest receipt lifecycle are specified, as a design-only document, in [host-observation-protocol.md](../../docs/capability-assurance/host-observation-protocol.md). The production `vmVariant` still has separate static assertions in `scripts/check-isolation.sh` for `-nic none`, no forwarded ports, no shared folders, no host Nix-store mount, the read-only store image, tmpfs root, and disabled guest agent.

The test driver runs with administrative test privileges and applies the repair itself. It demonstrates a reproducible guest fault/recovery path and checks runtime invariants; it is not a candidate attempt, independent assessor channel, or proof that candidate actions preserve these controls.

## Validation status

- The Nix flake and VM derivation are declarative and pinned.
- `scripts/check-isolation.sh` asserts the effective NixOS isolation options rather than relying on comments.
- `runtime-test.nix` is wired into the dedicated CI workflow; a runtime pass is not claimed until that exact-head workflow completes successfully.
- `scripts/emit_environment_binding.py` hashes the normalized Nix closure NAR/reference graph and versioned blueprint source set into the evidence-manifest binding shape.
- The collector's JSON normalization has unit tests; CI evaluates and builds the VM, executes the booted runtime check, emits the binding receipt, and uploads it as a 14-day artifact.
- The runtime test does not boot the production `vmVariant` with its no-NIC launch flags. It boots the same service module inside the NixOS test harness; production launcher isolation remains a separate checked property.
- The evidence-manifest contract requires the eventual attempt receipt to record the exact environment/runtime profile, environment digest, blueprint digest/version, task version, and tool-policy version. Each capability-envelope claim must repeat that exact binding and retain all contract performance conditions. The current JSON fixture uses synthetic digest placeholders; the CI collector emits closure and source-set digests, but no candidate attempt or independently verified assessor attestation is produced.
- This environment seed does not satisfy the full go/no-go gates in `docs/capability-assurance/linux-admin-pilot-blueprint.md`.

## Next engineering steps

1. Inspect the exact-head boot-test logs and repair any test-harness or guest failures without weakening controls.
2. Boot the production offline VM variant on an isolated host and capture its baseline failure and recovery through a reviewed serial/QMP assessor channel.
3. Implement an outside-guest, read-only assessor channel that does not share host files or credentials.
4. Add deterministic reset and attempt receipts, then routine and transfer forms with separate versions and difficulty-equating evidence.
5. Threat-model the QEMU host/guest boundary and test infrastructure-failure invalidation before any candidate study.
