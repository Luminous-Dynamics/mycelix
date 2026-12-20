#!/usr/bin/env python3
"""Run separately pinned Pabulib Checker and Pabutools reference adapters.

No dependency is installed automatically and no network request is made. The
script refuses to run an oracle unless both its published package version and
its installed VCS commit match the source pins documented in ORACLE_CONTRACT.md.
It emits aggregate error/warning categories and project IDs only; raw votes,
voter IDs, and checker diagnostic text are not written to the report.
"""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import importlib.metadata
import io
import json
import sys
from fractions import Fraction
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from participatory_allocation import (  # noqa: E402
    AllocationInputError,
    method_of_equal_shares,
    parse_pabulib,
)

ORACLE_PINS = {
    "pabulib-checker": {
        "distribution": "pabulib-checker",
        "version": "1.0.9",
        "repository": "https://github.com/pabulib/checker",
        "commit": "6aa5646c72c743b3cb9ab0f993fba9d91753b583",
        "license": "MIT",
    },
    "pabutools": {
        "distribution": "pabutools",
        "version": "1.2.3",
        "repository": "https://github.com/COMSOC-Community/pabutools",
        "commit": "654111ee2adc370573edb772f718e1c5ac87cfe1",
        "license": "GPL-3.0-or-later",
    },
}


def _verify_installed_pin(oracle_id: str) -> dict:
    pin = ORACLE_PINS[oracle_id]
    try:
        distribution = importlib.metadata.distribution(pin["distribution"])
    except importlib.metadata.PackageNotFoundError:
        return {"ready": False, "status": "not_installed", "expected": pin}

    installed_version = distribution.version
    direct_url_text = distribution.read_text("direct_url.json")
    installed_commit = None
    if direct_url_text:
        try:
            direct_url = json.loads(direct_url_text)
            installed_commit = direct_url.get("vcs_info", {}).get("commit_id")
        except (json.JSONDecodeError, AttributeError, TypeError):
            installed_commit = None

    observed = {
        "distribution": pin["distribution"],
        "installed_version": installed_version,
        "installed_vcs_commit": installed_commit,
        "expected_version": pin["version"],
        "expected_vcs_commit": pin["commit"],
        "repository": pin["repository"],
        "license": pin["license"],
    }
    if installed_version != pin["version"]:
        return {"ready": False, "status": "version_mismatch", "observed": observed}
    if installed_commit != pin["commit"]:
        return {"ready": False, "status": "source_revision_unverified_or_mismatched", "observed": observed}
    return {"ready": True, "status": "pinned_source_verified", "observed": observed}


def _count_categories(value: object) -> dict[str, int]:
    """Summarize checker issues without persisting diagnostic details."""
    if not isinstance(value, dict):
        return {}
    counts: dict[str, int] = {}
    for category, details in value.items():
        if not isinstance(category, str):
            continue
        counts[category] = len(details) if isinstance(details, dict) else 1
    return counts


def run_pabulib_checker(path: Path) -> dict:
    pin_check = _verify_installed_pin("pabulib-checker")
    if not pin_check["ready"]:
        return {"oracle": "pabulib-checker", **pin_check}

    from pabulib import Checker  # type: ignore[import-not-found]

    captured_output = io.StringIO()
    with contextlib.redirect_stdout(captured_output), contextlib.redirect_stderr(captured_output):
        result = Checker().process_files([str(path)])

    identifier = path.stem
    file_result = result.get(identifier) if isinstance(result, dict) else None
    metadata = result.get("metadata", {}) if isinstance(result, dict) else {}
    if not isinstance(file_result, dict):
        return {
            "oracle": "pabulib-checker",
            "status": "unexpected_result_shape",
            "pin": pin_check["observed"],
            "processed": metadata.get("processed") if isinstance(metadata, dict) else None,
        }

    sections = file_result.get("results", {})
    if not isinstance(sections, dict):
        sections = {}
    errors = _count_categories(sections.get("errors"))
    warnings = _count_categories(sections.get("warnings"))
    file_valid = metadata.get("invalid") == 0 and metadata.get("processed") == 1
    return {
        "oracle": "pabulib-checker",
        "status": "valid" if file_valid else "invalid",
        "pin": pin_check["observed"],
        "processed": metadata.get("processed"),
        "valid": metadata.get("valid"),
        "invalid": metadata.get("invalid"),
        "error_category_counts": errors,
        "warning_category_counts": warnings,
        "diagnostic_text_retained": False,
    }


def run_pabutools(path: Path, *, variant: str) -> dict:
    pin_check = _verify_installed_pin("pabutools")
    if not pin_check["ready"]:
        return {"oracle": "pabutools", "variant": variant, **pin_check}

    from pabutools.election import Cost_Sat  # type: ignore[import-not-found]
    from pabutools.election.pabulib import parse_pabulib_from_string  # type: ignore[import-not-found]
    from pabutools.rules import method_of_equal_shares  # type: ignore[import-not-found]

    try:
        local_instance = parse_pabulib_from_string(path.read_text(encoding="utf-8-sig"))
    except Exception as exc:
        return {
            "oracle": "pabutools",
            "variant": variant,
            "status": "oracle_parse_failure",
            "failure_type": type(exc).__name__,
        }

    if not isinstance(local_instance, tuple) or len(local_instance) != 2:
        return {"oracle": "pabutools", "variant": variant, "status": "unexpected_parse_result"}
    instance, profile = local_instance
    vote_type = getattr(instance, "meta", {}).get("vote_type")
    if vote_type != "approval":
        return {
            "oracle": "pabutools",
            "variant": variant,
            "status": "unsupported_ballot_type",
            "ballot_type": vote_type,
        }

    voter_budget_increment = None if variant == "uncompleted" else Fraction(1, 1)
    try:
        outcome = method_of_equal_shares(
            instance,
            profile,
            sat_class=Cost_Sat,
            resoluteness=True,
            voter_budget_increment=voter_budget_increment,
        )
        selected_ids = [str(project.name) for project in outcome]
    except Exception as exc:
        return {
            "oracle": "pabutools",
            "variant": variant,
            "status": "allocation_failure",
            "failure_type": type(exc).__name__,
        }

    local_raw = path.read_bytes()
    file_digest = hashlib.sha256(local_raw).hexdigest()
    seed = f"hfi-retrospective-benchmark-only:{file_digest}"
    seed_commitment = hashlib.sha256(seed.encode("utf-8")).hexdigest()
    hfi_instance = parse_pabulib(local_raw.decode("utf-8-sig"))
    hfi_outcome = method_of_equal_shares(
        hfi_instance.budget,
        hfi_instance.voters,
        hfi_instance.proposals,
        tie_break_seed=seed,
        seed_commitment=seed_commitment,
        seed_source_reference="deterministic-file-digest; retrospective-only; not-live-entropy",
    )
    hfi_ids = list(hfi_outcome["selected_proposals"])
    return {
        "oracle": "pabutools",
        "variant": variant,
        "status": "completed",
        "pin": pin_check["observed"],
        "satisfaction_measure": "Cost_Sat",
        "tie_break": "Pabutools default lexicographic; not HFI seeded lottery",
        "voter_budget_increment": None if voter_budget_increment is None else "1/1 original currency unit",
        "selected_project_ids": selected_ids,
        "hfi_selected_project_ids": hfi_ids,
        "exact_order_match": selected_ids == hfi_ids,
        "selected_set_match": set(selected_ids) == set(hfi_ids),
        "comparison_scope": "counterfactual; tie profiles and completion variants are explicitly distinct",
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("corpus_dir", type=Path, help="Directory recursively containing local .pb files")
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--checker", action="store_true", help="run exact-pinned Pabulib Checker if installed")
    parser.add_argument("--pabutools", action="store_true", help="run exact-pinned Pabutools if installed")
    parser.add_argument(
        "--pabutools-variant", choices=("uncompleted", "add1"), action="append",
        help="Pabutools MES variant; may be supplied twice. Defaults to uncompleted.",
    )
    parser.add_argument("--output", type=Path, default=Path("pabulib-oracle-results.json"))
    args = parser.parse_args()
    if args.limit < 0:
        parser.error("--limit cannot be negative")
    if not args.checker and not args.pabutools:
        parser.error("select at least one oracle with --checker and/or --pabutools")

    paths = sorted(p for p in args.corpus_dir.rglob("*.pb") if p.is_file())
    if args.limit:
        paths = paths[:args.limit]
    if not paths:
        parser.error("no .pb files found under corpus_dir")

    variants = args.pabutools_variant or ["uncompleted"]
    output_rows = []
    for path in paths:
        row = {"file_name": path.name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "oracles": []}
        # Restrict oracle calls to the same supported subset as HFI. Parser errors
        # are recorded as unsupported, not silently passed to third-party tools.
        try:
            parse_pabulib(path.read_text(encoding="utf-8-sig"))
        except (AllocationInputError, UnicodeDecodeError) as exc:
            row["status"] = "unsupported_by_hfi_profile"
            row["failure_type"] = type(exc).__name__
            output_rows.append(row)
            continue
        if args.checker:
            row["oracles"].append(run_pabulib_checker(path))
        if args.pabutools:
            row["oracles"].extend(run_pabutools(path, variant=variant) for variant in variants)
        output_rows.append(row)

    output = {
        "benchmark": "HFI-Pabulib-external-oracle-check-v0.1",
        "oracles": ORACLE_PINS,
        "files_discovered": len(paths),
        "results": output_rows,
        "privacy_note": "Only filenames, hashes, project IDs and aggregate validation categories are emitted; no voter IDs, ballot patterns, demographic data or raw checker messages are retained.",
        "interpretation": "A Checker-valid file is format/consistency evidence, not proof of correct social choice. Pabutools runs are separate counterfactuals; Cost_Sat, completion variant and tie-breaking must be matched before exact replay is claimed.",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    statuses = {}
    for row in output_rows:
        for oracle in row.get("oracles", []):
            key = f"{oracle.get('oracle')}:{oracle.get('status')}"
            statuses[key] = statuses.get(key, 0) + 1
    print(json.dumps({"files_discovered": len(paths), "oracle_status_counts": statuses, "output": str(args.output)}, indent=2))
    return 0 if output_rows else 2


if __name__ == "__main__":
    raise SystemExit(main())
