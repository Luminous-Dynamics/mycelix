# Validation report — ERCC-PBA Eight-Value Institutional Crosswalk v0.1

**Snapshot:** 2026-12-17  
**Status:** Local schema, semantic, workflow and checksum validation passed; proposed research crosswalk only.

## Exact source binding

- Parent PR: `Luminous-Dynamics/mycelix#6960`.
- Parent branch: `research/ercc-pluralistic-assurance-profile-2026-12`.
- Parent branch head used for this stack: `cc575f8313fea14dda7837f353c906c1261d92bf`.
- ERCC-PBA profile blob: `1729f1c2863d6b2aa941a8ef684c7f8da14c4e3c`.
- ERCC-PBA source scenario blob: `61cb395c3254a78138abe4ff5cf446879f77b456`.

## Local validation

Environment: Python 3.11+ with `jsonschema==4.26.0`.

Commands:

```sh
python3 -m py_compile validate_ercc_pba_eight_value_crosswalk.py test_ercc_pba_eight_value_crosswalk.py
python3 validate_ercc_pba_eight_value_crosswalk.py
python3 -m unittest -v test_ercc_pba_eight_value_crosswalk
sha256sum --check ERCC_PBA_EIGHT_VALUE_SHA256SUMS
python3 -c "import yaml; yaml.safe_load(open('ercc-pba-eight-value-crosswalk.yml'))"
```

Results:

- Python syntax checks: PASS.
- Draft 2020-12 schema meta-validation: PASS for both schemas.
- Crosswalk manifest validation: PASS.
- Evaluation example validation: PASS.
- Constitutional value lenses: 8/8, each defined exactly once.
- Scoped institutional obligations: 16.
- Existing ERCC-PBA synthetic scenarios bound: 27/27, unique IDs.
- Example evaluation findings: 8/8, one per value.
- Adversarial / semantic unit tests: 18/18 PASS.
- Valid records contain no person-score or aggregate-value fields; negative controls reject them.
- Workflow YAML parses and its dependency path resolves to the pinned requirements file: PASS.
- Dependency installation: PASS.
- Checksums: verified.

## Test scope

Tests cover exact eight-value membership; all 27 existing source scenario IDs; primary/secondary mapping consistency; obligation presence and references; institutional-only subjects; prohibited aggregate scores; missing value findings; evidence-free `SATISFIED`/`VIOLATED`; `UNKNOWN` without a reason; `CONTESTED` without a challenge; `NOT_APPLICABLE` without separate review; duplicate value/obligation findings; and non-compensatory preservation of contradictory findings.

## Claim ceiling

- Scenario-to-value bindings are proposed classifications and require independent domain and affected-party review.
- The example is synthetic; it is not a real programme assessment.
- No runtime adapter, Holochain integration, formal proof, external oracle panel, field pilot, legal review or SOTA comparison has been performed.
- This is a semantic crosswalk over ERCC-PBA-001, not a universal moral ontology, certification, or runtime decision authority.
- Existing Mycelix owner issues and PRs remain authoritative. This addition creates no new identity, authority, evidence, provenance, finance or remedy service.
