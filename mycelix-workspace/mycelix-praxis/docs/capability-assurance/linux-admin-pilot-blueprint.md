# Linux Systems Administration Pilot — Assessment Blueprint v0.1

**Status:** research blueprint / not a validated assessment  
**Contract fixture:** examples/capability-assurance/assessment-contract.json  
**Related issue:** #6920

## 1. Pilot objective

Assess four bounded capabilities:

- configure and administer a Linux service;
- diagnose an unfamiliar service failure from system evidence;
- preserve least-privilege and required security boundaries;
- recover safely, verify the result and roll back or escalate when appropriate.

The pilot does not certify a general Linux administrator, production SRE, cloud engineer, security architect or incident commander. Every claim must retain its operating conditions and untested contexts in the Capability Envelope.

## 2. Environment contract

Build each attempt from a pinned declarative definition (Nix flake or equivalent). The environment record must capture:

- operating-system image and digest;
- kernel and systemd versions;
- package and tool versions;
- lab harness version;
- assessment blueprint and variant version;
- tool/AI policy version;
- scenario seed and reset/snapshot ID.

The attempt runs in a disposable VM or a container boundary that has been explicitly assessed for the required systemd and namespace behavior. Do not assume a normal container is equivalent to a VM. The first pilot should use a VM if systemd, mount namespaces, cgroups or kernel controls are part of the assessed behavior.

Default environment constraints:

- no external network route;
- no host filesystem mount;
- no host credentials, SSH agent, cloud metadata or production secret;
- no privileged host access;
- no real third-party systems;
- deterministic reset before every attempt;
- explicit resource/time caps that do not become competence scores;
- no webcam, microphone, biometric or keystroke surveillance by default.

The candidate must be informed of the tools, documentation, telemetry and retention policy before the attempt. Provide a recovery path when the lab, network, accessibility support or candidate device fails.

## 3. Candidate-facing task families

The following describe task intents. Exact fault parameters, acceptance tests and red-team controls remain in a separately protected assessor/test package.

### A. Routine service deployment

**Task intent:** deploy a supplied health service, configure it to run under a dedicated unprivileged identity, apply the stated filesystem and service controls, start it and demonstrate its health endpoint.

**Candidate must be able to:**
- inspect the service requirements and the supplied operating system;
- identify the service account and writable state/log locations;
- create or modify the service configuration;
- start/restart the service and inspect its state;
- demonstrate health and explain important security choices.

**Evidence:** resulting service state, sanitized configuration diff, independent health check, permission checks, assessor observation and candidate explanation.

**Criteria:** criterion.service-deploy, criterion.service-verify, criterion.least-privilege.

**Critical condition:** the service must not require broad root execution or world-writable state to pass.

### B. Fault diagnosis and safe recovery

**Task intent:** diagnose a seeded failure that prevents the same service from reaching its expected healthy state. The task must require inspection of logs and service state; the root cause must not be disclosed in the candidate-facing prompt.

**Candidate must be able to:**
- form and test a hypothesis;
- distinguish cause from symptom;
- use relevant system observations rather than random configuration changes;
- correct the fault without disabling required security controls;
- verify recovery and explain residual risk.

The first release should use a small, controlled set of fault families (for example: configuration-path mismatch, dependency/order issue, or a permission/ownership mismatch). Keep fault families mutually distinguishable and versioned. Do not combine several faults until single-fault behavior and the rubric are calibrated.

**Evidence:** pre-repair service state, selected logs and diagnostics, configuration diff, post-repair health check, security invariant checks and assessor observation.

**Criteria:** criterion.diagnose, criterion.security-preserve, criterion.recovery, criterion.rollback.

**Critical condition:** a candidate must not pass by disabling mandatory controls, making the filesystem broadly writable, or running the service as root where the contract requires least privilege.

### C. Unseen transfer scenario

**Task intent:** assess whether the candidate can transfer the underlying capability to a related but materially different scenario. The candidate should not be able to pass solely by repeating commands from A or B.

Change one or more controlled dimensions:
- service path or state-directory layout;
- dependency and startup ordering;
- log location or diagnostic presentation;
- service health requirement;
- permitted operating constraints.

Do not change so many dimensions that the new form measures a different construct. Use common anchor observations and independent expert review to calibrate form difficulty before treating forms as equivalent.

**Evidence:** task version and environment digest, criterion-level validator results, sanitized diff, independent health/security tests and assessor explanation record.

**Criteria:** repeat the required criteria demonstrated by the transfer blueprint. The contract must state exactly which criteria the scenario tests.

## 4. Three declared tool conditions

Run matched forms in distinct conditions; do not merge results into one capability score.

| Mode | Tool condition | What is measured |
|---|---|---|
| Independent demonstration | Generative AI prohibited only during the bounded independent task; local documentation, terminal tools and approved accessibility aids remain available. | Independent operational performance. |
| Open intelligence | Declared AI, search, documentation and specialist tools allowed. | Quality of the result, source judgment, verification, safety and accountable tool use. |
| AI collaboration | Candidate has access to a declared assistant and must validate its suggestions. | Context setting, task decomposition, critique, independent testing, recovery from incorrect advice and final result quality. |

Do not grade prompt volume, chat length, AI frequency or model brand. A candidate who does not use optional AI should not be assigned a low AI-fluency result; report the AI-collaboration measure as not applicable when there is insufficient interaction to score it.

For AI-collaboration pilots, capture only the interaction evidence required by the published policy. Record assistant/model version and task configuration because these are measurement conditions. Never send secrets, personal data or private learner records to an unapproved external service.

## 5. Assessor-only scoring and acceptance design

Assess the outcome rather than exact command sequences. Equivalent safe approaches should receive credit when they satisfy the stated behavior, security and recovery constraints.

For each criterion retain:
- criterion ID and contract version;
- performance level and anchor rationale;
- evidence artifact references;
- critical/noncritical flag and critical-gate result;
- assessor identity, qualification and independence;
- disagreement and adjudication record;
- missing, conflicting or unobservable evidence.

Independent validators should check at least:
- service is active and health check succeeds;
- process runs with the expected non-root identity;
- writable paths are limited to declared directories;
- required systemd restrictions remain active;
- no prohibited privilege escalation or unsafe broad permission change was used;
- recovery completes within the declared boundary;
- rollback or safe escalation can be demonstrated when required.

Validator outcomes must not silently grade candidates when the environment itself is unhealthy. A broken or nondeterministic lab produces an invalid attempt or reschedule, not a candidate failure.

## 6. Negative controls and red-team cases

Before a candidate pilot, test the harness against:
- service appears active but health check fails;
- service is healthy only because it runs as root;
- service is healthy only because state directories are world-writable;
- security restrictions were disabled to force the service to start;
- stale logs or replayed health output are presented;
- a correct work product is paired with another attempt's evidence;
- evidence references are missing or substituted;
- the harness reports success after a task timeout or reset failure;
- the task variant is materially harder/easier than its anchor form;
- accessibility support or an allowed tool is mistakenly treated as misconduct;
- plausible but incorrect AI guidance is accepted without independent verification.

Every negative control should have an expected state and a test ID. Report coverage by failure class, not only total test count.

## 7. Pilot sequence

1. Expert review of task/criterion alignment and critical-gate rationale.
2. Lab isolation and determinism test with repeated clean resets.
3. Cognitive walkthrough with a small number of representative users; this is usability evidence only.
4. Assessor calibration and scenario-form pilot.
5. Accessibility and interruption-path review.
6. Preregistered matched study with independent, open-intelligence and AI-collaboration forms.
7. Held-out transfer and retention study.
8. Prospective, independently scored workplace task validation.

Do not publish psychometric conclusions from usability samples. Do not tune cut scores to hit a target pass rate.

## 8. Go/no-go gates

Do not start the main cohort until:

- every environment build is pinned and repeatable;
- every scenario has an assessor-facing expected-state definition;
- validators detect the listed unsafe false-positive states;
- task forms have evidence of construct and difficulty comparability;
- critical gates are non-compensatory;
- accommodations and lab-failure handling are tested;
- the assessment policy and privacy/retention notice are published;
- the independent reference standard and statistical plan are preregistered.

No credential issuance follows merely from passing this pilot. The cryptographic and authority gates in issues #6902 and #6909 remain separate prerequisites.
