#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"
python3 -m unittest discover -s oracle -p 'test_*.py' -v
python3 -m py_compile oracle/fault_logic.py oracle/test_fault_logic.py
python3 - <<'PY'
import json
from pathlib import Path
fixture=json.loads(Path('fixtures/known-answer-cases.json').read_text())
ids=[x['id'] for x in fixture['cases']]
assert len(ids)==12 and len(set(ids))==12
print('Known-answer fixture: PASS (12 unique cases)')
PY
