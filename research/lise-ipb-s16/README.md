# IPB-S16 reference validator

This directory contains dependency-light case-index checks plus an episode-level JSON Schema and semantic validator.

From the repository root:

```bash
python research/lise-ipb-s16/validate_index.py docs/research/fixtures/IPB_S16_CASE_INDEX_V0_1.csv
python -m pip install -r research/lise-ipb-s16/requirements.txt
python research/lise-ipb-s16/decode_casebook.py docs/research/fixtures/IPB_S16_CASEBOOK_V0_1.jsonl.gz.b64 docs/research/fixtures/IPB_S16_CASEBOOK_V0_1.jsonl
python research/lise-ipb-s16/validate_episode_corpus.py <(cat docs/research/fixtures/IPB_S16_CASEBOOK_V0_1.jsonl docs/research/fixtures/IPB_S16_CASEBOOK_EXTENSION_V0_1A.jsonl) docs/research/schemas/IPB_S16_EPISODE_V0_1.schema.json
python -m unittest discover -s research/lise-ipb-s16/tests -v
```

The full public corpus is the 22-case compressed base plus the two-case selective-verifiability extension. The compact CSV index summarizes all 24 episodes. The episode tests combine the base and extension in a temporary file.

The validators check case identity, class/domain/disposition vocabulary, synthetic claim ceilings, abstention semantics, schema conformance, event/evidence references, decision-cutoff ordering, source-dependency labels, investigative-trace visibility and appeal/settlement ordering. They do not run a game solver, authenticate issuers, establish legal authority, evaluate candidate algorithms or certify field performance.

Selective verifiability is not blanket secrecy: investigative paths may be restricted during a declared window while authorization, custody, outcomes, reasons and post-window review remain auditable. This composes with Mycelix #6687 and #6089; S16 does not create a separate disclosure or privacy engine.

Claim ceiling: public synthetic fixture/index conformance only.

## Owner-native composition references

Confirmatory episodes should populate the optional `composition_refs` block in the episode schema. Present references bind owner, URI, exact revision, SHA-256 content digest, evidence class, disposition and claim ceiling. Missing/NOT_RUN/unsupported/indeterminate/not-applicable references must remain typed and include a reason. A content digest is not proof of source truth or authority.

Local Draft 2020-12 smoke controls passed for a valid present reference, malformed digest rejection, explicit NOT_RUN reference and rejection of unexpected fields. Three matching repository test methods have been added; they are not counted in the earlier 32/32 local package test receipt until executed.
