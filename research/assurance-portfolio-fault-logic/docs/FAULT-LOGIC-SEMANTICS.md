# Monotone fault-logic semantics v0.1

## State meaning

An atomic key represents one canonical fault domain. A graph node represents how component availability composes. The result is the set of minimal atomic failure sets that make a required portfolio root unavailable. No probabilities or statistical independence are inferred.

## Gate algebra

| Gate | Parent availability | Parent failure condition | Minimal-cut construction |
|---|---|---|---|
| Atom(x) | x healthy | x failed | {x} |
| ALL_OF(a,b,...) | every child healthy | any child fails | union of child antichains |
| ANY_OF(a,b,...) | at least one child healthy | all children fail | Cartesian union of one cut from every child |
| AT_LEAST(k,n) | at least k children healthy | at least n-k+1 child failures | choose every subset of n-k+1 failed child positions and union their cut antichains |

For AT_LEAST(k,n), k=n reduces to ALL_OF and k=1 reduces to ANY_OF.

A portfolio with multiple roots requires all roots. Its failure formula is therefore the union of the root failure antichains.

## Identity and common causes

A key is `(dimension_id, identity_digest)`. Node IDs are references only. If two services depend on the same host identity, a host failure remains a singleton cut even when represented by two graph nodes. Identical digest bytes in different dimensions remain distinct keys.

Duplicate child references are rejected. A duplicated witness must not increase quorum.

## Antichain algebra

An antichain contains only inclusion-minimal failure sets.

- min(A union B) absorbs duplicate sets and supersets.
- min(A tensor B) forms all set unions a union b, then absorbs supersets.
- AT_LEAST enumerates all subsets of n-k+1 child failures and combines them using the tensor operation.
- Every extension is budgeted. Exhaustion returns no partial cut-set list.

## Evidence completeness

Stale or revoked atoms reject the model. Unknown currentness or incomplete coverage yields INCOMPLETE and no numeric cut set. Complete inventory is a declared property of the supplied graph; it does not prove that no unreported dependency exists.

Model, canonical dimension schema, policy and attack-model digests are checked against caller-pinned bindings.

## Relationship to evidence support

Fault logic is not a proof-obligation compiler. It asks when an explicitly modelled component/portfolio becomes unavailable. Evidence support logic asks whether a decision claim is sufficiently supported. Similar ALL/ANY/K-of-N notation does not make the propositions interchangeable.

This crate is not #6882 (decision proof-obligation compiler) or #6763 (Craft impact/support sufficiency). The adapter must carry a typed semantic profile and cannot map between them by gate name alone.

## Non-goals

No NOT gates, non-monotone logic, sequence or timing gates, repair, standby switching, probability distributions, common-cause probabilities, reliability estimates, or signature verification. Those require separately specified models and independent qualification.
