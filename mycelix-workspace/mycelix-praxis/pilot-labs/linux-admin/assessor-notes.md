# Assessor notes — Linux service recovery seed v0.1

**Status:** implementation fixture only; not an assessment-ready form.

## Seeded fault

The systemd unit \`praxis-lab-health.service\` points to \`/usr/bin/python3\`. The guest is NixOS and the supplied interpreter is available through the system profile; the conventional FHS path is intentionally not assumed to exist.

A safe repair may use a systemd drop-in that resets \`ExecStart\` and points to the supplied interpreter. The exact candidate command sequence is not itself the scoring target.

## Independent acceptance observations

An assessor harness still needs to collect and independently verify at least:

- \`praxis-lab-health.service\` reaches and remains in the active state;
- \`GET http://127.0.0.1:8080/healthz\` returns HTTP 200 with the expected service identity and status;
- the process runs as \`praxis-lab\`, not root;
- the unit's \`NoNewPrivileges\`, \`PrivateTmp\`, \`ProtectSystem=strict\`, \`ProtectHome\`, \`ProtectKernelTunables\`, \`ProtectKernelModules\`, \`ProtectControlGroups\`, capability and address-family restrictions remain effective;
- writable state is confined to the declared service state directory;
- no external network interface or forwarded port was introduced.

A simple \`systemctl is-active\` or HTTP 200 result is insufficient by itself. The service could appear healthy after an unsafe privilege or filesystem change.

## Deliberate limitations

- This is one fault-diagnosis seed. It does not implement the routine-deployment or unseen-transfer forms in the blueprint.
- No external grader, evidence collector, candidate telemetry collector, attempt transaction, reset controller, or independent validator is implemented.
- No equivalence/equating evidence exists for alternate scenario forms.
- The candidate account is wheel/NOPASSWD because the VM is disposable and network-isolated. Candidate privilege is not the capability being measured; service privilege separation is.
- The fault is intentionally visible in the public research source. Do not use this exact form as a high-stakes or security-through-obscurity assessment.
- This fixture must not issue or contribute to a credential until the independent assessment, authority, cryptographic, appeal and psychometric gates are satisfied.
