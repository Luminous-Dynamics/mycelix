#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Structural-only validator for EXTREL-COMPOSE-001 synthetic artifacts."""

import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
REQUIRED_OWNERS = {5709, 6737, 1046, 1047, 1115, 2006, 5999, 6113, 6140, 6927, 6933, 6949, 6950, 6951, 6948}
EXPECTED_PROFILES = {"state_public_institution", "nonstate_community", "armed_actor", "eti_source_candidate", "anomaly_source_candidate"}
REQUIRED_INVARIANTS = {
    "contact_is_not_recognition", "identity_is_not_authority", "recognition_is_not_authority",
    "no_transitive_or_implicit_reciprocity", "agreement_is_not_resource_allocation",
    "consultation_is_not_consent", "provider_report_is_not_independent_observation",
    "implementation_is_not_outcome", "outcome_is_not_causal_attribution",
    "source_candidate_is_not_a_party", "anomaly_is_not_ontology",
}


def validate_fixture(data):
    errors = []
    if data.get("fixture_class") != "synthetic_reference_only":
        errors.append("fixture_class must remain synthetic_reference_only")
    scenario = data.get("scenario", {})
    if any(scenario.get(k) is not False for k in ("contains_real_people", "contains_real_locations", "contains_real_measurements", "field_deployment_authorized")):
        errors.append("real data or field authorization is prohibited in this fixture")
    if set(data.get("owner_issue_refs", [])) != REQUIRED_OWNERS:
        errors.append("owner issue reference set mismatch")
    parties = data.get("parties", [])
    party_ids = [p["id"] for p in parties]
    if len(party_ids) != len(set(party_ids)):
        errors.append("duplicate party id")
    if any(p.get("authority_status") != "unverified_synthetic" for p in parties):
        errors.append("synthetic party authority cannot be promoted to verified")
    groups = data.get("affected_groups", [])
    if any(g.get("consent") != "not_inferred" for g in groups):
        errors.append("consultation cannot be promoted to consent")
    edges = data.get("recognition_edges", [])
    edge_pairs = [(e["from"], e["to"]) for e in edges]
    if len(edge_pairs) != len(set(edge_pairs)):
        errors.append("duplicate recognition edge")
    if any((b, a) in set(edge_pairs) for a, b in edge_pairs):
        errors.append("reciprocity must be represented explicitly")
    if any(e.get("directional") is not True or e.get("active") is not False for e in edges):
        errors.append("synthetic recognition edge cannot be active or non-directional")
    if any(a.get("expected", "").startswith("out_of_scope") is False and a.get("expected", "").startswith("approved") for a in data.get("requested_actions", [])):
        errors.append("fixture cannot authorize requested actions")
    evidence = data.get("evidence_propositions", [])
    if any(e.get("kind") == "provider_acknowledgement" and e.get("independence") == "qualified_independent" for e in evidence):
        errors.append("provider acknowledgement is not independent by default")
    for outcome in data.get("outcome_dimensions", []):
        if outcome.get("missingness") != "unknown_not_zero":
            errors.append("missingness must remain unknown_not_zero")
        if outcome.get("causal_status") != "not_assessed":
            errors.append("causal attribution must remain not_assessed")
    candidates = data.get("external_source_candidates", [])
    if any(c.get("is_party") is not False for c in candidates):
        errors.append("source candidate cannot be a party")
    if any(c.get("reply_authority") not in (None, "none") for c in candidates):
        errors.append("source candidate cannot carry reply authority")
    if set(data.get("expected_invariants", [])) != REQUIRED_INVARIANTS:
        errors.append("expected invariant set mismatch")
    return errors


def validate_casebook(path):
    with path.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    errors = []
    if len(rows) != 40:
        errors.append(f"expected 40 cases, got {len(rows)}")
    ids = [r["case_id"] for r in rows]
    if len(ids) != len(set(ids)):
        errors.append("duplicate case id")
    profiles = {r["actor_profile"] for r in rows}
    if profiles != EXPECTED_PROFILES:
        errors.append("actor profile coverage mismatch")
    allowed = {"deny", "defer", "unsupported"}
    if any(r["expected_disposition"] not in allowed for r in rows):
        errors.append("unknown disposition")
    return errors, len(rows), profiles


def main():
    data = json.loads((ROOT / "EXTREL_WATERSHED_COMPACT_FIXTURE_001.json").read_text(encoding="utf-8"))
    errors = validate_fixture(data)
    case_errors, count, profiles = validate_casebook(ROOT / "EXTREL_BENCHMARK_CASEBOOK_001.csv")
    errors.extend(case_errors)
    if errors:
        raise SystemExit("FAIL\n- " + "\n- ".join(errors))
    print("PASS EXTREL-COMPOSE-001 structural fixture")
    print(f"owner_refs={len(data['owner_issue_refs'])} parties={len(data['parties'])} affected_groups={len(data['affected_groups'])}")
    print(f"recognition_edges={len(data['recognition_edges'])} actions={len(data['requested_actions'])} outcome_dimensions={len(data['outcome_dimensions'])}")
    print(f"casebook_cases={count} actor_profiles={len(profiles)}")
    print("LIMIT: no identity, signature, authority, legal, consent, evidence-truth, runtime or field qualification")


if __name__ == "__main__":
    main()
