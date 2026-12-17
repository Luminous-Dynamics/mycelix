# EXTREL-COMPOSE-001 research tranche

This folder contains a bounded external-relations profile and synthetic composition benchmark. It composes existing Mycelix owners; it does not create another authority, treaty, identity, evidence, mediation or execution subsystem.

- \`EXTREL_COMPOSITION_PROFILE_001.md\`: actor taxonomy, owner crosswalk, engagement boundaries and composition sequence.
- \`EXTREL_WATERSHED_COMPACT_FIXTURE_001.json\`: synthetic owner-referenced fixture.
- \`EXTREL_BENCHMARK_CASEBOOK_001.csv\`: 40 adversarial cases.
- \`EXTREL_BENCHMARK_PROTOCOL_001.md\`: B0–B3 matched evaluation.
- \`validate_extrel_fixture.py\` and \`test_validate_extrel_fixture.py\`: dependency-free structural checks.

Run:

\`\`\`bash
python3 validate_extrel_fixture.py
python3 -m unittest -v
\`\`\`

The validator is structural only. It does not authenticate owner references, identity, signatures, authority, law, consent, evidence truth, independence, runtime or field outcomes. See [tracking issue #6978](https://github.com/Luminous-Dynamics/mycelix/issues/6978).

- `INDUSTRY_AND_RESEARCH_CROSSWALK.md` — standards, institutional and industry comparison boundaries.
