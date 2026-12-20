# IPB-S17 — adaptive transboundary cooperation benchmark

**Status:** research specification and synthetic method-test fixture; not a deployed system, legal opinion, allocation decision or field study.  
**Tracking issue:** Mycelix #7118  
**Version:** 0.1.0

IPB-S17 tests whether independently governed institutions can sustain cooperation across repeated physical-resource shocks when bargaining power, evidence quality, information access and local needs differ.

The first scenario family is a synthetic shared-water basin. Its purpose is to connect existing Luminous work on sovereignty-preserving cooperation, strategic evidence production, legal instrument interoperability, water obligations, physical basin models and claim-ceiling assurance.

## What's included

- A benchmark protocol and matched-baseline ladder.
- A source-pinned state-of-the-art and standards crosswalk.
- A Draft 2020-12 scenario schema.
- A three-period synthetic basin trajectory with hand-checkable water-balance identities.
- A 28-case public adversarial/benign casebook.
- A standard-library semantic validator (with pinned jsonschema for schema validation).
- Mutation tests and a path-scoped GitHub Actions workflow.

## Reproduce

From this directory:

```bash
python -m pip install "jsonschema==4.26.0"
python tools/validate_ipb_s17.py
python -m unittest discover -s tests -v
```

The fixture is deliberately small enough to hand-check. It is not intended to be a realistic hydrological model or a forecast.

## Ownership boundaries

IPB-S17 owns only the scenario, benchmark design, baseline protocol, cross-owner mapping and benchmark-level acceptance semantics.

- Mycelix retains identity, mandate, evidence, rights, federation, dispute, appeal and legal-source/obligation ownership.
- Symtropy retains physical accounting, hydrological models, model qualification and deterministic scenario execution.
- Sol-Atlas retains spatial source applicability, conservation composition, source registry and claim-ceiling composition.
- Symthaea may provide bounded scenario analysis, value-of-information and alternative comparison; it does not authorize an allocation, interpret a treaty authoritatively or actuate a physical system.

See the protocol and SOTA crosswalk for exact existing references and claim limits.
