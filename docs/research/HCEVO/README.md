# HCEVO: Mycelix integration research

**Status:** draft research contract; no production zome or application code changed.
**Date:** 16 December 2026

HCEVO (Human Contribution and Economic Value Observatory) is a proposed cross-cutting evidence and accounting layer. It is not a worker-ranking system, talent marketplace, credential issuer, process-mining engine or single social-value score.

## Mycelix boundary

- **Craft** owns participant-authored profiles, opportunities, guild pathways and applications. HCEVO proposes an immutable, versioned OpportunityTermsV1 sidecar and aggregate outcome accounting; it does not modify existing public JobPosting or candidate-matching code in this proposal.
- **Praxis** owns learning, assessment contracts and scoped capability claims. HCEVO may consume purpose-authorized references; it does not grade candidates or issue credentials. See open draft PR #6899.
- **Identity** supplies identity and authority references. Raw identity evidence remains in private, purpose-limited storage.
- **Finance** supplies settlement and instrument semantics. SAP, MYCEL, mutual credit and time credits are not silently treated as legal cash wages.
- **Attribution** may supply provenance receipts; attestation proves origin, not the truth of a claim.
- **Governance** controls consent, access, disputes, appeals and disclosure.
- **Symthaea** may generate hypotheses but cannot authorize its own evaluation or actions.
- **Symtropy** may simulate counterfactuals; simulation is not observed evidence.

## Current Craft finding

The current coordinator maps missing or partial salary bounds to 0..0 SAP, while the integrity check validates only a non-empty title. The existing rank_jobs scoring module separately scores skill overlap, preferred skills and education; HCEVO metrics must never be added to it. See issue #6906.

## Documents

- Opportunity terms RFC
- Mycelix integration contract
- Comparative evaluation protocol
- Opportunity terms JSON Schema and synthetic fixtures
- Semantic validator and unit tests
- References and validation notes

## Non-negotiable safeguards

1. No HCEVO worker or beneficiary metric in hiring, ranking, eligibility, promotion, firing or individual compensation decisions.
2. No raw worker surveys, diaries, candidate records, private credentials or event-level process logs in public DHT entries.
3. Unknown remains unknown; missing pay is not zero pay; community credit is not cash wage.
4. Opportunity terms are versioned and immutable. Application acceptance binds posting hash, terms version and terms digest.
5. Material terms changes require renewed acceptance; legacy applications without a terms digest remain legacy_terms_unverified.
6. Schema validation is not legal compliance, wage fairness, safety certification or proof that an opportunity is desirable.
7. Worker participation is voluntary, purpose-limited, revocable and protected by access, correction, deletion, grievance and appeal routes.

## Validation

From the repository root:

    python -m unittest discover -s docs/research/HCEVO/tests -v
    python docs/research/HCEVO/scripts/validate_opportunity_terms.py

All current examples are synthetic. This contract is not production-integrated or independently audited.
