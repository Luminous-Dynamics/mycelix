# HCEVO opportunity terms validation

Run from the Mycelix repository root:

    python -m unittest discover -s docs/research/HCEVO/tests -v
    python docs/research/HCEVO/scripts/validate_opportunity_terms.py

These checks validate the JSON Schema and semantic invariants in synthetic fixtures. They do not establish that an opportunity is lawful, safe, fairly paid, desirable, accessible or genuinely beneficial. Human and jurisdiction-specific review remains required.

The schema and Python validator are design artifacts only; no Holochain zome, application acceptance flow, matching model or UI has been changed. Exact-head Rust formatting, unit tests, Holochain multi-agent tests, independent privacy/security review and field evaluation are release gates.
