# Praxis Linux administration pilot lab — seed v0.1

**Status:** reproducible environment scaffold / one diagnostic scenario seed / NixOS guest integration test passed at exact head `5136c9e637c018a8b8699d1812f6f72617ee7c67` / production VM QMP smoke supervisor added; current exact-head production-launch validation is pending.

This directory turns the Linux pilot blueprint into a declarative NixOS VM. It deliberately implements only one fault-diagnosis seed. Routine deployment, transfer forms, a hidden grader, evidence custody, candidate attempt transactions and independent scoring remain unimplemented.

## Reproducibility

The flake pins the same Nixpkgs revision already used by the Mycelix workspace lock. The versioned environment profile and tool policy are recorded in `profile.json` and `tool-policy.json`. The VM is x86_64 Linux only.

From this directory:

~~~bash
nix flake check --show-trace
bash scripts/check-isolation.sh
nix build .#linux-admin-vm --no-link --print-build-logs
nix build .#checks.x86_64-linux.linux-admin-runtime --no-link --print-build-logs
python3 scripts/production_vm_smoke.py --timeout-seconds 240 > production-vm-smoke.json
python3 scripts/emit_environment_binding.py > environment-binding.json
nix run .#linux-admin-vm
~~~

The candidate session opens on the VM's serial console. The initial account is a disposable training account; do not place real credentials, personal data or secrets in the VM.

## Isolation contract

The VM variant is configured with:

- QEMU `-nic none`, no forwarded ports and NixOS `virtualisation.restrictNetwork = true`;
- no `sharedDirectories`, no host filesystem mounts and no host Nix-store mount;
- a dedicated read-only Nix store image containing the declared guest closure, with a volatile tmpfs upper layer for NixOS boot metadata such as `/nix/store/.links`; the lower image remains read-only and the upper layer is discarded at VM exit;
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

`runtime-test.nix` adds a `pkgs.testers.runNixOSTest` check that boots a guest using the same `configuration.nix` module. At exact head `5136c9e637c018a8b8699d1812f6f72617ee7c67`, the dedicated workflow passed: the guest reproduced the seeded `203/EXEC` failure, a runtime-only systemd drop-in corrected `ExecStart`, and the test verified the HTTP health response, loopback-only listener, effective service UID/GID, configured systemd hardening properties, and writable `StateDirectory` versus read-only `/etc` from the service's mount namespace. The readiness check is bounded; a service that does not become healthy fails.

The NixOS test driver needs its own control channel to inspect the guest. That test-harness transport is not the production VM configuration and does not establish offline isolation. The separate `scripts/production_vm_smoke.py` launches the actual production VM variant with a host-local QMP Unix socket and inspects the QEMU process command line, QMP network/PCI/block topology including the store image's actual read-only state, and the systemd `Reached target Multi-User System` boot-completion marker. The smoke receipt is unsigned and explicitly labelled `ci-launch-smoke-not-attempt-evidence`; it is not a candidate attempt or cryptographic attestation. The host/guest trust boundary and remaining signed-attempt design are specified in [host-observation-protocol.md](../../docs/capability-assurance/host-observation-protocol.md). Static `scripts/check-isolation.sh` assertions still cover the evaluated `-nic none`, no forwarded ports, no shared folders, no host Nix-store mount, read-only store image, tmpfs root and disabled guest agent.

The test driver runs with administrative test privileges and applies the repair itself. It demonstrates a reproducible guest fault/recovery path and checks runtime invariants; it is not a candidate attempt, independent assessor channel, or proof that candidate actions preserve these controls.

## Validation status

- The Nix flake and VM derivation are declarative and pinned.
- `scripts/check-isolation.sh` asserts the effective NixOS isolation options rather than relying on comments.
- `scripts/production_vm_smoke.py` performs host-side runtime checks of the generated production QEMU launcher; `scripts/test_production_vm.py` exercises acceptance and rejection cases, including path-prefix confusion and QMP writable-store rejection. The production-boot smoke allows a longer timeout because CI runners can fall back from KVM to slower TCG. The exact-head production-boot workflow is pending; do not count the smoke as passed until its upload step completes.
- [Exact-head Linux pilot workflow #49765548210](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49765548210) passed, including the booted NixOS integration test. The baseline fault was observed as systemd `203/EXEC`; post-repair checks verified the HTTP 200 JSON health response, the `127.0.0.1:8080` listener, process identity `praxis-lab`, systemd hardening values, the exact allowed address-family set, a writable service `StateDirectory`, and rejection of writes to `/etc` from the service mount namespace.
- `scripts/emit_environment_binding.py` hashes the normalized Nix closure NAR/reference graph and versioned blueprint source set into the evidence-manifest binding shape.
- The collector's JSON normalization has unit tests. The passing CI run evaluated and built the production VM derivation, executed the booted NixOS runtime check, emitted the binding receipt, and uploaded it as [artifact #16983181845](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49765548210/artifacts/16983181845), with 14-day retention (expires 2026-12-30). The downloaded receipt records environment digest `sha256:e8e8435bab40c38d5cc373d91ba815663ae9b108bb2e09be24aaf100f99f8387`, blueprint digest `sha256:d188c8dd7d7e4ae9e2b55955a95d7ae9bf9ad9e9500a61872b8bed9c08728f42`, and tool policy `praxis-linux-admin-tool-policy@1.0.0`. The artifact ZIP digest is `sha256:52faa86f0e0872986eb34aa50e21216df623f513adbb75f1d35ff31356b51dbf`. These are reproducibility/integrity digests, not signatures or independent attestations.
- The booted test uses the NixOS test harness and its own control/network transport. It does **not** boot the production `vmVariant` with the `-nic none` launch flags. The same CI run separately passed static/evaluated production-launch assertions; actual production QEMU device topology and offline launch behavior remain runtime-unverified.
- The evidence-manifest contract requires the eventual attempt receipt to record the exact environment/runtime profile, environment digest, blueprint digest/version, task version, and tool-policy version. Each capability-envelope claim must repeat that exact binding and retain all contract performance conditions. The current JSON fixture uses synthetic digest placeholders; the CI collector emits closure and source-set digests, but no candidate attempt or independently verified assessor attestation is produced.
- This environment seed does not satisfy the full go/no-go gates in `docs/capability-assurance/linux-admin-pilot-blueprint.md`.

## Next engineering steps

1. Resolve any exact-head failures in the production QEMU smoke workflow, then extend it to verify destruction/reset and absence of retained candidate state across sequential boots. The current smoke covers launch topology and a boot marker only.
2. Implement the outside-guest host supervisor and read-only assessor channel described in [host-observation-protocol.md](../../docs/capability-assurance/host-observation-protocol.md), with no guest-mounted host files or credentials.
3. Add deterministic reset, host/guest/candidate/assessor-separated attempt receipts, nonce/event-chain verification and infrastructure-failure invalidation.
4. Add routine and transfer task forms with independent validation, held-out variants and difficulty-equating evidence.
5. Pre-register assessor agreement, generalizability, transfer, accessibility/fairness, cost and workplace-validity studies before calling this a validated assessment.
