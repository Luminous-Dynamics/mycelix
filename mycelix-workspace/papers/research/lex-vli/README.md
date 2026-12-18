# LEX VLI research package

This directory contains a research RFC, a draft JSON Schema for claim certificates, and an independent TLA+ model draft for selected SADC protocol lifecycle gates.

## Contents

- ../LEX-VLI-RESEARCH-RFC-001-EPISTEMIC-CERTIFICATES-AND-FORMAL-MODELS.md — proposed architecture, benchmark tracks, industry comparison, and staged programme.
- schemas/claim-certificate-v1.schema.json — structural schema for a legal claim certificate.
- formal/LEX_SADC_Lifecycle.tla — finite-state lifecycle model draft.
- formal/LEX_SADC_Lifecycle.cfg — bounded TLC configuration.

## Validation status — do not overstate

These files are **research drafts**, not a release or an approved legal interpretation.

- The JSON Schema has not yet been validated against a JSON Schema implementation or subjected to schema mutation tests.
- Cross-field legal constraints (for example, legal_as_of <= known_as_of, and the requirement that every authority supporting a supported claim is approved) require a semantic validator; JSON Schema structural validation alone is insufficient.
- The TLA+ model has not been run with TLC in this environment. Its syntax, state-space behavior, and invariants require TLC execution and independent review.
- The model abstracts selected lifecycle transitions. It does not yet model the distinct Treaty Article 41 denominator, complete Article 22(9) binding-scope semantics, event-level bitemporal replay, legal holiday/calendar rules, all amendment stages, or contested-source adjudication.
- The model uses a simplified integer-day clock. The 30-day interpretation must be confirmed against the authoritative text and legal review.
- The finite TLC configuration is a small synthetic test domain, not a representation of all SADC Member States or actual deposit records.

## Required next checks

1. Validate the schema with a Draft 2020-12 validator and add valid/invalid fixtures.
2. Implement semantic invariants and negative tests for supported / underdetermined statuses.
3. Run TLC with the included configuration; preserve the exact TLC version, configuration, state count, and invariant results.
4. Add a counterexample suite that intentionally breaks each gate.
5. Have qualified regional counsel review the legal interpretation and the source/version record before promoting any rule to approved status.
6. Add the missing Treaty Article 41 denominator, Article 22(9) binding scope, and bitemporal event model as separately reviewed increments.

A green schema check or TLC run establishes only that the encoded structure/model satisfies the tested properties within its declared scope. It does not establish that the encoded rules are legally correct.
