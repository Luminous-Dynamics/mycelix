# IPB-S16 reference validator

This directory contains dependency-light case-index checks plus an episode-level JSON Schema and semantic validator.

From the repository root:

```bash
python research/lise-ipb-s16/validate_index.py docs/research/fixtures/IPB_S16_CASE_INDEX_V0_1.csv
python -m pip install -r research/lise-ipb-s16/requirements.txt
python research/lise-ipb-s16/decode_casebook.py docs/research/fixtures/IPB_S16_CASEBOOK_V0_1.jsonl.gz.b64 /tmp/IPB_S16_CASEBOOK_V0_1.jsonl
python research/lise-ipb-s16/validate_episode_corpus.py /tmp/IPB_S16_CASEBOOK_V0_1.jsonl docs/research/schemas/IPB_S16_EPISODE_V0_1.schema.json
python -m unittest discover -s research/lise-ipb-s16/tests -v
```

The episode contract is at docs/research/schemas/IPB_S16_EPISODE_V0_1.schema.json. The normative specification and owner crosswalk are in docs/research/.

The validators check case identity, class/domain/disposition vocabulary, synthetic claim ceilings, abstention semantics, schema conformance, event/evidence references, decision-cutoff ordering, evidence-dependency labels and appeal/settlement ordering. They do not run a game solver, authenticate issuers, establish legal authority, evaluate candidate algorithms, or certify field performance.

Claim ceiling: public synthetic fixture/index conformance only.
