# DWPA evidence, lineage and claim model

## Evidence types

- \`observed\`: a value reported by an identified source under a declared method;
- \`derived\`: a reproducible transformation of identified input evidence;
- \`modelled\`: an output conditional on model structure and assumptions;
- \`synthetic\`: a generated test fixture with known construction;
- \`legal_record\`: a dated primary legal or administrative record.

Modelled and synthetic evidence cannot be relabelled as observed. A legal record establishes what the record says and its status at the relevant date; it does not prove every underlying economic proposition.

## Source identity and upstream lineage

Preserve publisher, dataset, release, acquisition mode, publication and retrieval dates, upstream lineage, source URI, terms, artifact digest, geography, population, observation period, unit of analysis, variable definition, unit/currency/price basis and transformations.

Different URLs or publications that republish one upstream dataset count as one provenance family. Different estimators do not establish source independence.

A distinct lineage ID is only a **candidate source family**, not proof of independence. Pairwise lineage review records:

- \`independent\`: reviewed evidence supports distinct upstream source families;
- \`shared_or_dependent\`: sources share material upstream data or a dependence path;
- \`unknown\`: the relationship is not established.

The review requires both lineage IDs, assessment ID, reviewer ID, date and supporting evidence references. Conflicting assessments fail closed. Software validates completeness and consistency; it does not authenticate reviewer identity, cryptographically verify cited artifacts or prove the substantive judgment. Those remain external review obligations.

A claim requiring multiple independent replications is qualified only when the required source families have pairwise reviewed-independent relationships. Missing relationships yield \`lineage_independence_review_required\`, not a positive replication claim.

Derived evidence inherits root-source lineage from its dependency graph. A transformation is not a new independent source. The graph must be acyclic; missing inputs, duplicate IDs, self-links and cycles fail validation.

## Observation time versus knowledge time

Keep separate:
- observation period: when the measured economic state applies;
- publication date: when the source released it;
- retrieval date: when the research system obtained it;
- effective dates: when a legal or administrative rule applies.

A revision must not erase the fact that an earlier release existed. Historical "as known at T" analysis must not substitute current revised data without an explicit reconstruction rule.

## Claims and causal status

A claim declares geography, population, unit of analysis, period, estimand and evidence links. Scope mismatch produces non-comparability. Descriptive or associational evidence does not establish causality. Simulations support conditional mechanism exploration, not forecasts or causal effects.

Causal designs require design-specific assumptions, diagnostics, falsification tests and independent review. A post-hoc analysis must be labelled post-hoc; disclosure does not make it preregistered.

## Provenance and privacy

A source adapter may attest what it retrieved; it cannot decide legal ownership. A credential can attest that an issuer made a statement; it does not prove the underlying statement true. Do not put personal balance sheets, beneficial-owner identifiers, HNWI flags, tax records, bank data or identifiable addresses on a public DHT. Hashes of low-entropy personal data can still leak information.
