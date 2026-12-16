# HCEVO: Mycelix integration research

**Status:** draft research contract; no production zome or application code changed.  
**Date:** 16 December 2026

HCEVO (Human Contribution and Economic Value Observatory) is a proposed cross-cutting evidence and accounting layer. It is not a worker-ranking system, talent marketplace, credential issuer, process-mining engine or single social-value score.

## Mycelix boundary

- **Craft** owns participant-authored profiles, opportunities, guild pathways and applications. HCEVO proposes an immutable, versioned OpportunityTermsV1 sidecar and aggregate outcome accounting; it does not modify existing public JobPosting or candidate matching in this proposal.
- **Praxis** owns learning, assessment contracts and scoped capability claims. HCEVO may consume purpose-authorized references; it does not grade candidates or issue credentials. See [open draft PR #6899](https://github.com/Luminous-Dynamics/mycelix/pull/6899).
- **Identity** supplies identity and authority references. Raw identity evidence remains in private, purpose-limited storage.
- **Finance** supplies settlement and instrument semantics. SAP, MYCEL, mutual credit and time credits are not silently treated as legal cash wages.
- **Attribution** may supply provenance receipts; attestation proves origin, not the truth of a claim.
- **Governance** controls consent, access, disputes, appeals and disclosure.
- **Symthaea** may generate hypotheses but cannot authorize its own evaluation or actions.
- **Symtropy** may simulate counterfactuals; simulation is not observed evidence.

## Current Craft findings

The job-posting coordinator maps missing/partial salary bounds to 0..0 SAP, while the integrity check validates only a non-empty title. See [issue #6906](https://github.com/Luminous-Dynamics/mycelix/issues/6906).

The client-side rank_jobs heuristic scores skill overlap, education and preferred skills; missing vitality may exclude a candidate when a posting sets a vitality threshold. HCEVO metrics must never enter that path. The separate audit is tracked in [issue #6910](https://github.com/Luminous-Dynamics/mycelix/issues/6910).

## Documents

- [Opportunity terms RFC](CRAFT_OPPORTUNITY_TERMS_RFC.md)
- [Mycelix integration contract](MYCELIX_HCEVO_INTEGRATION.md)
- [Comparative evaluation protocol](EVALUATION_PROTOCOL.md)
- [Craft matching audit plan](CRAFT_MATCHING_AUDIT.md)
- [Opportunity terms JSON Schema](schemas/opportunity-terms-v1.schema.json)
- [Paid and volunteer synthetic fixtures](examples/)
- [Semantic validator](scripts/validate_opportunity_terms.py)
- [Validation notes](VALIDATION.md)
- [References and inspected repository files](REFERENCES.md)

## Non-negotiable safeguards

1. No HCEVO worker/beneficiary metric in hiring, ranking, eligibility, promotion, firing or individual compensation decisions.
2. No raw worker surveys, diaries, candidate records, private credentials or event-level process logs in public DHT entries.
3. Unknown remains unknown; missing pay is not zero pay; community credit is not cash wage.
4. Opportunity terms are versioned and immutable. Application acceptance binds posting hash, terms version and terms digest.
5. Material terms changes require renewed acceptance; legacy applications without a terms digest remain legacy_terms_unverified.
6. Schema validation is not legal compliance, wage fairness, safety certification or proof that an opportunity is desirable.
7. Worker participation is voluntary, purpose-limited, revocable and protected by access, correction, deletion, grievance and appeal routes.

## Local validation

From repository root:

    python -m unittest discover -s docs/research/HCEVO/tests -v
    python docs/research/HCEVO/scripts/validate_opportunity_terms.py

All examples are synthetic. This contract is not production-integrated or independently audited.
