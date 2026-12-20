#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
export PYTHONWARNINGS="error::ResourceWarning"
python3 -m compileall -q tools tests
python3 -m unittest discover -s tests -v
python3 tools/validate_fixture.py
