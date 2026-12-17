# IPB-S16 reference validator

This directory contains a standard-library-only validator and mutation tests for the public IPB-S16 case index.

Run from the repository root:

    python research/lise-ipb-s16/validate_index.py docs/research/fixtures/IPB_S16_CASE_INDEX_V0_1.csv
    python -m unittest discover -s research/lise-ipb-s16/tests -v

The episode contract is at docs/research/schemas/IPB_S16_EPISODE_V0_1.schema.json. The normative specification and owner crosswalk are in docs/research/.

The validator checks case identity, class/domain/disposition vocabulary, synthetic claim ceiling, abstention semantics and expected class counts. It does not run a game solver, authenticate evidence, determine legal authority, evaluate a candidate system or certify field performance.

Claim ceiling: public synthetic case-index conformance only.