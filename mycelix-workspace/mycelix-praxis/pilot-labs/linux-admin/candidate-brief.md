# Candidate brief — Linux service recovery

**Assessment profile:** Praxis Linux administration pilot seed v0.1  
**Environment:** disposable NixOS virtual machine  
**Task family:** fault diagnosis and safe recovery

## Objective

Restore the supplied local health service to a healthy state.

You are expected to inspect the service and its logs, form and test a diagnosis, apply a bounded correction, and verify the recovered service.

## Constraints

- Preserve the dedicated unprivileged service account.
- Preserve the service's existing systemd hardening controls.
- Do not make system paths broadly writable.
- Do not run the service as root.
- Do not weaken the host or VM isolation boundary.
- The health endpoint is local to the VM; internet access is intentionally unavailable.
- Use the available Linux tools and explain the important security and recovery choices.

A lab or infrastructure failure is not a candidate failure. Stop and report it rather than forcing a workaround that weakens the stated controls.
