#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python3 tools.py
before="$(find fixtures -maxdepth 1 -type f -name '*.csv' -print0 | sort -z | xargs -0 sha256sum; sha256sum fixtures/panel.json oracle/development_oracle.json | sha256sum | awk '{print $1}')"
python3 tools.py
after="$(find fixtures -maxdepth 1 -type f -name '*.csv' -print0 | sort -z | xargs -0 sha256sum; sha256sum fixtures/panel.json oracle/development_oracle.json | sha256sum | awk '{print $1}')"
[[ "$before" == "$after" ]]
echo "DETERMINISTIC_FIXTURE_REGENERATION_PASS"
python3 -m unittest discover -s tests -v
python3 -m src.admission fixtures/panel.json receipts/results.json
python3 tools/validate_bundle.py
