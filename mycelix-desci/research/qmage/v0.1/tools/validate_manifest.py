#!/usr/bin/env python3
"""Q-MAGE v0.1 manifest contract validation; this does not execute materials calculations."""
import argparse, hashlib, json, sys
from fractions import Fraction
from pathlib import Path
from jsonschema import Draft202012Validator, FormatChecker

ROOT = Path(__file__).resolve().parents[1]
SCHEMA_PATH = ROOT / "manifest.schema.json"

def semantic_errors(doc, artifact_root=None):
    errors = []
    artifacts = doc.get("artifacts", [])
    evaluations = doc.get("evaluations", [])
    computations = doc.get("computations", [])
    symmetry = doc.get("symmetry", {})
    ids = {a.get("artifact_id") for a in artifacts}
    policy = set(doc.get("scope", {}).get("required_evaluation_categories", []))
    seen = set(); statuses = []
    for ref in [doc.get("structure", {}).get("input_artifact_id"), doc.get("uncertainty", {}).get("calibration_protocol_artifact_id")]:
        if ref is not None and ref not in ids: errors.append(f"references unknown artifact {ref}")
    for i, comp in enumerate(computations):
        for ref in comp.get("input_artifact_ids", []) + comp.get("output_artifact_ids", []):
            if ref not in ids: errors.append(f"computations[{i}] references unknown artifact {ref}")
        if comp.get("status") == "completed":
            if not comp.get("output_artifact_ids"): errors.append(f"computations[{i}] is completed but has no output artifacts")
            if not comp.get("source_commit"): errors.append(f"computations[{i}] is completed but has no immutable source_commit")
            if not comp.get("parameters_sha256"): errors.append(f"computations[{i}] is completed but has no parameters_sha256")
    for i, ev in enumerate(evaluations):
        cat, state = ev.get("category"), ev.get("status")
        if ev.get("required"):
            statuses.append(state); seen.add(cat)
        if ev.get("required") and cat not in policy: errors.append(f"evaluations[{i}] is required but its category is absent from the frozen evaluation policy")
        if not ev.get("required") and cat in policy: errors.append(f"evaluations[{i}] is not required but its category is required by the frozen evaluation policy")
        for ref in ev.get("evidence_artifact_ids", []):
            if ref not in ids: errors.append(f"evaluations[{i}] references unknown artifact {ref}")
        hashes = {a.get("sha256") for a in artifacts if a.get("artifact_id") in ev.get("evidence_artifact_ids", [])}
        if state == "pass":
            if not ev.get("evidence_artifact_ids"): errors.append(f"evaluations[{i}] is pass but has no evidence_artifact_ids")
            if not ev.get("output_sha256"): errors.append(f"evaluations[{i}] is pass but has no output_sha256")
            if ev.get("output_sha256") not in hashes: errors.append(f"evaluations[{i}] output_sha256 does not match any linked evidence artifact")
            if ev.get("comparator_version") in (None, "", "not_recorded", "unknown"): errors.append(f"evaluations[{i}] comparator_version is not pinned")
        else:
            if not (ev.get("reason") or "").strip(): errors.append(f"evaluations[{i}] non-pass status requires a non-empty reason")
            if state == "fail" and (not ev.get("evidence_artifact_ids") or not ev.get("output_sha256")): errors.append(f"evaluations[{i}] fail status must preserve a linked failure artifact and output_sha256")
            if state != "fail" and ev.get("output_sha256") is not None: errors.append(f"evaluations[{i}] {state} status must not publish output_sha256")
    missing = policy - seen
    for cat in sorted(missing): errors.append(f"frozen evaluation policy requires category {cat!r}, but no required evaluation is recorded")
    disposition = "failed" if "fail" in statuses else ("complete" if policy and not missing and statuses and all(s == "pass" for s in statuses) else "incomplete")
    if doc.get("disposition") != disposition: errors.append(f"disposition mismatch: declared {doc.get('disposition')!r}, derived {disposition!r}")
    if symmetry.get("status") != "completed":
        forbidden = {"space_group_number", "space_group_symbol", "setting", "operation_count", "operations_sha256"}
        present = sorted(forbidden & set(symmetry))
        if present: errors.append("symmetry results are present while symmetry.status is not completed: " + ", ".join(present))
        if not (symmetry.get("reason") or "").strip(): errors.append("non-completed symmetry status requires a reason")
    else:
        required = {"space_group_number", "space_group_symbol", "setting", "operation_count", "operations_sha256"}
        if required - set(symmetry): errors.append("completed symmetry result lacks required fields: " + ", ".join(sorted(required-set(symmetry))))
        if not symmetry.get("software"): errors.append("completed symmetry result requires at least one named software implementation and version")
    for i, q in enumerate(symmetry.get("q_points", [])):
        exact = q.get("rational_coordinates")
        basis = q.get("rationality_basis")
        if basis == "float_input_no_rationality_claim" and exact is not None: errors.append(f"symmetry.q_points[{i}] must not supply rational coordinates inferred from float input")
        if basis in ("exact_input", "exact_symmetry_transform") and exact is None: errors.append(f"symmetry.q_points[{i}] declares exact rationality but has no rational_coordinates")
        if exact is not None:
            try:
                vals = [Fraction(x) for x in exact]; coords = q.get("coordinates", [])
                if len(vals) != len(coords) or any(abs(float(a)-b)>1e-10 for a,b in zip(vals,coords)): errors.append(f"symmetry.q_points[{i}] rational_coordinates do not match coordinates")
            except (ValueError, ZeroDivisionError, TypeError): errors.append(f"symmetry.q_points[{i}] contains an invalid rational coordinate")
    split = doc.get("provenance", {}).get("dataset_split", {})
    sets = {k:set(split.get(k+"_ids", [])) for k in ("train","validation","test")}
    for a,b in (("train","validation"),("train","test"),("validation","test")):
        if sets[a] & sets[b]: errors.append(f"dataset split leakage between {a} and {b}: {sorted(sets[a]&sets[b])}")
    if artifact_root is not None:
        root = Path(artifact_root).resolve()
        for i, a in enumerate(artifacts):
            rel = a.get("relative_path")
            if not rel: continue
            path = (root/rel).resolve()
            if root not in path.parents and path != root: errors.append(f"artifacts[{i}] relative_path escapes artifact root"); continue
            if not path.is_file(): errors.append(f"artifacts[{i}] local file does not exist: {rel}"); continue
            if hashlib.sha256(path.read_bytes()).hexdigest() != a.get("sha256"): errors.append(f"artifacts[{i}] SHA-256 mismatch for {rel}")
    return errors

def validate_document(document, schema, artifact_root=None):
    v = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = [f"schema {e.json_path}: {e.message}" for e in v.iter_errors(document)]
    return errors or [f"semantic: {e}" for e in semantic_errors(document, artifact_root)]

def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("manifest", type=Path); p.add_argument("--schema", type=Path, default=SCHEMA_PATH); p.add_argument("--artifact-root", type=Path)
    a = p.parse_args(argv)
    try: doc=json.loads(a.manifest.read_text()); schema=json.loads(a.schema.read_text())
    except (OSError, json.JSONDecodeError) as e: print(f"INPUT_ERROR: {e}",file=sys.stderr); return 2
    errors=validate_document(doc,schema,a.artifact_root)
    if errors:
        print("INVALID"); print("\n".join("- "+e for e in errors)); return 1
    print(f"VALID profile={doc['profile']} disposition={doc['disposition']}")
    if doc["disposition"] != "complete": print("NOTE: schema validity does not imply scientific qualification.")
    return 0

if __name__ == "__main__": raise SystemExit(main())
