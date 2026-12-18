# Legal temporal handoff — architecture v0.1

**Tracking:** #7080  
**Parent:** #7076 / PR #7077  
**Date:** 2026-12-18

## 1. Problem statement

A legal source may be correctly identified and still be unsafe to consume. A downstream workflow can accidentally combine:

- a provision from one manifestation with an interpretation of another;
- a current interpretation with a historical knowledge cutoff;
- an amendment recorded after the decision cutoff with evidence supposedly known at that cutoff;
- a jurisdiction profile whose digest no longer matches the obligation record;
- a local obligation evaluator with a foreign or incorrectly mapped instrument;
- a bitemporal reconstruction that is historically valid but whose change-feed coverage is incomplete.

The contract therefore qualifies a **handoff**, not legal truth.

## 2. Seven independently owned dimensions

1. **Source identity:** instrument, manifestation, language/expression and provision locator; source digest and authority class.
2. **Legal lifecycle:** adoption, assent, publication, commencement, transition, amendment, repeal, suspension and judicial treatment remain distinct sourced events.
3. **Temporal reconstruction:** ask for both valid-time and knowledge/record-time; consume #6069's reconstruction receipt rather than building another temporal engine.
4. **Change coverage:** consume #6219's claim-specific invalidation/requalification state, constrained by #6140's evidence-dependency and coverage claims.
5. **Interpretation:** carry reviewer identity, version, scope, dissent and status; contested/unreviewed/superseded interpretations are not silently accepted.
6. **Jurisdiction applicability:** use the exact jurisdiction profile and its owner; no global default threshold.
7. **Operational obligation:** bind the exact obligation ID, jurisdiction, profile/ruleset version and digest to #6998/#7017/#7018. This package never invokes the evaluator.

No one dimension may promote another. A source signature does not prove the text is legally authoritative; a correct temporal reconstruction does not prove applicability; an applicability disposition does not establish compliance.

## 3. Temporal query envelope

Every request contains:

- `valid_at`: the time about which legal effect is being assessed;
- `known_at`: the knowledge/record cutoff for the institution or decision-maker;
- source and provision identifiers;
- the exact interpretation and jurisdiction-profile digests;
- the owner-native obligation key and profile/ruleset digest.

The two times are not interchangeable. For a late-recorded event, an event may claim an earlier valid-time while first entering the institution's record after `known_at`. It must not appear in the historical as-known projection. A later re-evaluation may use it without rewriting the earlier projection.

Every temporal receipt must bind the exact `valid_at` and `known_at` values. The interpretation receipt must bind the exact source manifestation digest, provision locator and jurisdiction. The invalidation receipt must bind the source digest under review. The obligation mapping must bind the same source digest and provision. A valid receipt for a different instrument, provision, jurisdiction or cutoff is a hard mismatch, not a reusable generic pass.

This package does not calculate those projections. It validates the declared receipt shape and checks the narrow invariants needed to prevent cross-owner status promotion.

## 4. Handoff state machine

The fixture validator returns one of:

- `HANDOFF_READY`: input bindings are internally consistent; route to the owner. This is not a legal outcome.
- `REVIEW_REQUIRED`: a human/legal or owner review remains necessary (for example, contested interpretation, unknown commencement, secondary source or unrecognized foreign evidence).
- `INDETERMINATE`: temporal/invalidation coverage is incomplete, unknown or not run.
- `REJECTED`: a hard binding error exists (stale digest, wrong jurisdiction, invalid trace, late evidence incorrectly included, or attempted evaluator invocation).

Precedence is conservative: REJECTED > INDETERMINATE > REVIEW_REQUIRED > HANDOFF_READY.

No result named APPLIES, COMPLIANT, VALID, ENFORCEABLE or CERTIFIED exists in this profile.

## 5. Exact owner receipts

Each consumed receipt binds:
- owner reference;
- artifact URI;
- revision;
- SHA-256 content digest;
- status and coverage (where applicable);
- evidence class and claim ceiling in the real adapter.

The public fixture uses mock receipt references and deliberately reserved `example.invalid` URIs. It does not pretend that #6069, #6219, #6140 or #6998 has already emitted these exact artifacts. A production adapter must replace mock receipts with exact owner-native receipt formats and verify them under those owners' contracts.

The jurisdiction profile digest must exactly match the digest bound by the obligation reference. The obligation binding must match the legal source jurisdiction and may not be stale or merely name-similar.

## 6. Change-impact composition

A source or interpretation change creates a candidate impact set:

`instrument → provision → interpretation → jurisdiction profile → obligation → policy/workflow → external effect`

The adapter forwards affected references to #6219 and the relevant owner. It does not create or own a second dependency graph. Unknown dependency coverage remains UNKNOWN; it cannot be represented as a complete impact set.

The safe consequence of an unqualified material change is review/requalification, not automatic legal repeal, automatic compliance failure, or automatic enforcement.

## 7. Language and foreign-evidence boundary

Translations are separate source expressions with their own digest, provenance, language and review state. Matching a translation digest proves byte identity only. Divergent authentic texts or unrecognized foreign evidence remain CONFLICT/REVIEW_REQUIRED.

Foreign identity/evidence recognition remains with #1046/#1047/#1115. It is not local legal authority and does not itself establish local applicability.

## 8. Security, rights and failure modes

Threats include source substitution, stale receipt reuse, bitemporal hindsight leakage, incomplete change feeds, split-view publication mirrors, wrong jurisdiction, translation drift, interpretation laundering and cross-owner claim promotion.

Required controls:
- exact revisions and non-placeholder digests;
- separate valid-time and knowledge-time;
- explicit UNKNOWN/CONFLICT/NOT_RUN states;
- no positive result under incomplete coverage;
- no obligation evaluator invocation from this adapter;
- no transformation of a handoff status into legal/compliance status;
- public synthetic fixtures only; protected payloads remain outside the benchmark;
- challenge/correction links remain visible through #6069/#5709 owners.

## 9. Claim ceiling

A validator PASS establishes only conformance to this finite v0.1 handoff contract and test fixture. It does not prove actual source authority, completeness of the law, universal change capture, legal interpretation, jurisdictional applicability, compliance, professional competence, fairness or production readiness.
