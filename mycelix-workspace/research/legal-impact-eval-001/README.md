# LEGAL-IMPACT-EVAL-001

Tracking: [Issue #7089](https://github.com/Luminous-Dynamics/mycelix/issues/7089)

This package defines a composition-only contract for legal-change scenarios and outcome evaluation. It contains no new legal interpreter, temporal store, causal engine or domain simulator.

Existing owners:
- #7076/#7080 legal source, reviewed interpretation, jurisdiction and temporal handoff.
- #6998/#7017/#7018 water obligations and global service dimensions.
- #6942 development-evaluation assurance.
- #7054 strategic evidence production and observability.
- #6783 historical decision replay.
- #6219/#6140 invalidation and observation provenance/coverage.
- Symtropy #4963 hydraulic and sensor diagnostics.

Run with Python 3.11+ and pinned jsonschema==4.26.0:
python -m pip install -r requirements-test.txt
python tools/validate_scenarios.py
python -m unittest discover -s tests -v

The fixture contains 20 synthetic scenarios only. Source/instrument/provision IDs, owner references, model builds, population references, receipts and digests are fictional. No actual statutes, municipal data, simulator outputs or measured service outcomes are included.

SCENARIO_ADMISSIBLE means only that the declared synthetic inputs may be routed to the owner model/evaluation workflow. It is not a legal applicability, compliance or recommendation result. Constraint breaches remain explicit and non-compensatory.
