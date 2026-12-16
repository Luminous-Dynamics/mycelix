# Praxis Linux administration pilot lab — seed v0.1

**Status:** reproducible environment scaffold / one diagnostic scenario seed / not a validated assessment.

This directory turns the Linux pilot blueprint into a declarative NixOS VM. It deliberately implements only one fault-diagnosis seed. Routine deployment, transfer forms, a hidden grader, evidence custody, candidate attempt transactions and independent scoring remain unimplemented.

## Reproducibility

The flake pins the same Nixpkgs revision already used by the Mycelix workspace lock. The versioned environment profile and tool policy are recorded in `profile.json` and `tool-policy.json`. The VM is x86_64 Linux only.

From this directory:

~~~bash
nix flake check --show-trace
bash scripts/check-isolation.sh
nix build .#linux-admin-vm --no-link --print-build-logs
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

The candidate must restore service without running it as root or weakening the unit's existing hardening. Health alone is not sufficient: the grader must independently inspect process identity, service controls, writable-path boundaries and the exact endpoint response.

## Validation status

- The Nix flake and VM derivation are declarative and pinned.
- `scripts/check-isolation.sh` asserts the effective NixOS isolation options rather than relying on comments.
- `scripts/emit_environment_binding.py` hashes the normalized Nix closure NAR/reference graph and versioned blueprint source set into the evidence-manifest binding shape.
- The collector's JSON normalization has unit tests; CI builds the VM, emits the binding receipt, and uploads it as a 14-day artifact.
- CI evaluates and builds the VM derivation; it does not boot the candidate environment.
- This PR must not claim a completed VM runtime test until an isolated VM has actually booted and passed the independent acceptance checks.
- The evidence-manifest contract requires the eventual attempt receipt to record the exact environment/runtime profile, environment digest, blueprint digest/version, task version, and tool-policy version. Each capability-envelope claim must repeat that exact binding and retain all contract performance conditions. The current JSON fixture uses synthetic digest placeholders; the CI collector now emits actual closure and source-set digests, but no candidate attempt or independently verified assessor attestation is produced.
- This environment seed does not satisfy the full go/no-go gates in `docs/capability-assurance/linux-admin-pilot-blueprint.md`.

## Next engineering steps

1. Boot the VM on an isolated Linux runner and capture the baseline failure receipt.
2. Implement a privileged-outside-the-guest, read-only assessor channel (serial/QMP or another reviewed design) that does not share host files or credentials.
3. Add independent validators for unit identity, service process identity, systemd hardening, writable-path boundaries, loopback health and no-network state.
4. Add deterministic reset and attempt receipts, then routine and transfer forms with separate versions and difficulty-equating evidence.
5. Threat-model the QEMU host/guest boundary and test infrastructure-failure invalidation before any candidate study.
