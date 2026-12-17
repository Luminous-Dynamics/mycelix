#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python3 tools.py
python3 -m unittest discover -s tests -v
python3 -m src.admission fixtures/panel.json receipts/results.json
python3 tools/validate_bundle.py
