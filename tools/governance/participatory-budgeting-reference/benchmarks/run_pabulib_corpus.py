#!/usr/bin/env python3
"""Run supported HFI allocation profiles over a locally reviewed Pabulib corpus.

The runner processes local files only. It never prints or writes voter IDs,
ballot patterns, or demographic values. Historical deterministic tie seeds are
for replay/benchmarking only and must never be used for live allocations.
Unsupported rules/constraints are counted as explicit exclusions, not silently
coerced into the supported single-budget approval model.

A source manifest can bind each file to a repository commit, Git blob ID,
source-byte digest, retrieval time, terms review and privacy review. The
``--require-source-review`` flag refuses to process any file without approved
terms and privacy reviews.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path
from typing import Mapping
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from participatory_allocation import (  # noqa: E402
    AllocationInputError,
    allocation_metrics,
    greedy_approval_baseline,
    greedy_cost_satisfaction_baseline,
    method_of_equal_shares,
    parse_pabulib,
    public_allocation_receipt,
    ALGORITHM_ID,
    ALGORITHM_PROFILE_SHA256,
)

PROFILE_PATH = ROOT / "benchmarks" / "algorithm-profiles" / "hfi-mes-approval-cost-sat-uncompleted-v0.2.json"
SOURCE_MANIFEST_SCHEMA = "mycelix-pabulib-corpus-source-manifest-v1"
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
SHA1_RE = re.compile(r"^[0-9a-f]{40}$")


def load_algorithm_profile() -> tuple[dict, str]:
    payload = PROFILE_PATH.read_bytes()
    profile = json.loads(payload)
    digest = hashlib.sha256(payload).hexdigest()
    if profile.get("algorithm_id") != ALGORITHM_ID or digest != ALGORITHM_PROFILE_SHA256:
        raise RuntimeError("algorithm profile manifest does not match the code-bound algorithm identity/digest")
    return profile, digest


def load_source_manifest(path: Path) -> tuple[dict[str, dict], str]:
    """Load a source manifest and return entries plus the raw manifest digest."""
    raw = path.read_bytes()
    try:
        payload = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise AllocationInputError(f"source manifest is not valid UTF-8 JSON: {exc}") from exc
    if not isinstance(payload, dict) or payload.get("schema") != SOURCE_MANIFEST_SCHEMA:
        raise AllocationInputError(f"source manifest schema must be {SOURCE_MANIFEST_SCHEMA}")
    entries = payload.get("entries")
    if not isinstance(entries, dict):
        raise AllocationInputError("source manifest entries must be an object keyed by corpus-relative path")
    for key, value in entries.items():
        if not isinstance(key, str) or not key or not isinstance(value, dict):
            raise AllocationInputError("source manifest entries must map non-empty paths to objects")
    return entries, hashlib.sha256(raw).hexdigest()


def _parse_offset_timestamp(value: object, label: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise AllocationInputError(f"source manifest {label} is required")
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except (ValueError, TypeError, OverflowError) as exc:
        raise AllocationInputError(f"source manifest {label} must be ISO-8601") from exc
    if parsed.tzinfo is None or parsed.utcoffset() is None:
        raise AllocationInputError(f"source manifest {label} must include a UTC offset")
    return parsed.isoformat()


def validate_source_entry(
    entry: Mapping[str, object] | None,
    *,
    raw_bytes: bytes,
    relative_path: str,
    require_review: bool = False,
) -> dict:
    """Validate source provenance without copying voter-level content to output."""
    if entry is None:
        if require_review:
            raise AllocationInputError(f"no source-manifest entry for {relative_path}")
        return {"status": "not_in_source_manifest", "relative_path": relative_path}

    required_strings = (
        "source_repository", "source_path", "canonical_source_url", "source_commit",
        "git_blob_sha1", "source_sha256", "terms_review_reference", "privacy_review_reference",
    )
    for key in required_strings:
        if not isinstance(entry.get(key), str) or not str(entry[key]).strip():
            raise AllocationInputError(f"source manifest field {key} is required for {relative_path}")

    parsed_url = urlparse(str(entry["canonical_source_url"]))
    if parsed_url.scheme != "https" or not parsed_url.netloc:
        raise AllocationInputError("canonical_source_url must be an HTTPS URL")
    if not SHA1_RE.fullmatch(str(entry["source_commit"])):
        raise AllocationInputError("source_commit must be a 40-character Git SHA-1")
    if not SHA1_RE.fullmatch(str(entry["git_blob_sha1"])):
        raise AllocationInputError("git_blob_sha1 must be a 40-character Git blob SHA-1")
    if not SHA256_RE.fullmatch(str(entry["source_sha256"])):
        raise AllocationInputError("source_sha256 must be a 64-character lowercase SHA-256")

    observed_sha256 = hashlib.sha256(raw_bytes).hexdigest()
    if observed_sha256 != entry["source_sha256"]:
        raise AllocationInputError(f"source-byte SHA-256 mismatch for {relative_path}")
    git_blob_preimage = b"blob " + str(len(raw_bytes)).encode("ascii") + b"\0" + raw_bytes
    observed_blob = hashlib.sha1(git_blob_preimage).hexdigest()
    if observed_blob != entry["git_blob_sha1"]:
        raise AllocationInputError(f"Git blob SHA-1 mismatch for {relative_path}")

    retrieved_at = _parse_offset_timestamp(entry.get("retrieved_at"), "retrieved_at")
    terms_status = entry.get("terms_review_status")
    privacy_status = entry.get("privacy_review_status")
    valid_review_states = {"approved", "pending", "excluded"}
    if terms_status not in valid_review_states or privacy_status not in valid_review_states:
        raise AllocationInputError("terms_review_status and privacy_review_status must be approved, pending or excluded")
    if terms_status == "excluded" or privacy_status == "excluded":
        raise AllocationInputError(f"dataset excluded by terms/privacy review: {relative_path}")
    if require_review and (terms_status != "approved" or privacy_status != "approved"):
        raise AllocationInputError(f"terms and privacy reviews must both be approved: {relative_path}")

    dataset_class = entry.get("dataset_class", "unknown")
    if dataset_class not in {"institutional", "experimental", "synthetic", "unknown"}:
        raise AllocationInputError("dataset_class must be institutional, experimental, synthetic or unknown")

    return {
        "status": "validated",
        "relative_path": relative_path,
        "source_repository": entry["source_repository"],
        "source_path": entry["source_path"],
        "canonical_source_url": entry["canonical_source_url"],
        "source_commit": entry["source_commit"],
        "git_blob_sha1": entry["git_blob_sha1"],
        "source_sha256": observed_sha256,
        "retrieved_at": retrieved_at,
        "terms_review_status": terms_status,
        "terms_review_reference": entry["terms_review_reference"],
        "privacy_review_status": privacy_status,
        "privacy_review_reference": entry["privacy_review_reference"],
        "dataset_class": dataset_class,
    }


def jaccard(left: set[str], right: set[str]) -> float | None:
    union = left | right
    if not union:
        return 1.0
    return len(left & right) / len(union)


def run_file(
    path: Path,
    *,
    include_experimental: bool = False,
    relative_path: str | None = None,
    source_entry: Mapping[str, object] | None = None,
    source_manifest_supplied: bool = False,
    require_source_review: bool = False,
) -> dict:
    raw_bytes = path.read_bytes()
    raw_text = raw_bytes.decode("utf-8-sig")
    file_digest = hashlib.sha256(raw_bytes).hexdigest()
    instance = parse_pabulib(raw_text)
    if instance.experimental and not include_experimental:
        raise AllocationInputError("experimental dataset excluded by default; explicit opt-in required")

    relative_path = relative_path or path.name
    if source_manifest_supplied:
        source_provenance = validate_source_entry(
            source_entry,
            raw_bytes=raw_bytes,
            relative_path=relative_path,
            require_review=require_source_review,
        )
    else:
        if require_source_review:
            raise AllocationInputError("--require-source-review needs --source-manifest")
        source_provenance = {"status": "not_supplied", "relative_path": relative_path}

    if source_provenance.get("dataset_class") == "experimental" and not include_experimental:
        raise AllocationInputError("experimental dataset excluded by default; explicit opt-in required")

    # Retrospective-only deterministic seed, not an independent public draw.
    seed = f"hfi-retrospective-benchmark-only:{file_digest}"
    seed_commitment = hashlib.sha256(seed.encode("utf-8")).hexdigest()
    seed_ref = "deterministic-seed-derived-from-file-digest; retrospective-only; not-for-live-elections"

    mes = method_of_equal_shares(
        instance.budget,
        instance.voters,
        instance.proposals,
        tie_break_seed=seed,
        seed_commitment=seed_commitment,
        seed_source_reference=seed_ref,
    )
    greedy_count = greedy_approval_baseline(
        instance.budget, instance.voters, instance.proposals, tie_break_seed=seed
    )
    greedy_cost = greedy_cost_satisfaction_baseline(
        instance.budget, instance.voters, instance.proposals, tie_break_seed=seed
    )

    official_values = dict(instance.official_selection)
    official_is_binary = bool(official_values) and set(official_values.values()).issubset({"0", "1"})
    if official_is_binary:
        official_winners = {pid for pid, flag in official_values.items() if flag == "1"}
        official_status = "binary_recorded_selection_available_not_necessarily_same_ballot_or_rule"
        official_vs = {
            "mes_jaccard": jaccard(official_winners, set(mes["selected_proposals"])),
            "greedy_approval_count_jaccard": jaccard(official_winners, set(greedy_count["selected_proposals"])),
            "greedy_cost_satisfaction_jaccard": jaccard(official_winners, set(greedy_cost["selected_proposals"])),
        }
    elif official_values:
        official_status = "not_comparable_non_binary_selection_flags_preserved"
        official_vs = None
    else:
        official_status = "no_recorded_selection_flags"
        official_vs = None

    return {
        "dataset": {
            "file_name": path.name,
            "corpus_relative_path": relative_path,
            "sha256": file_digest,
            "source_provenance": source_provenance,
            "metadata": {
                key: instance.metadata.get(key)
                for key in ("country", "unit", "district", "subunit", "instance", "rule", "vote_type", "currency", "voting_method")
                if key in instance.metadata
            },
            "budget": instance.budget,
            "amount_scale": instance.amount_scale,
            "amount_interpretation": f"stored integer amounts are original currency units multiplied by {instance.amount_scale}; divide by amount_scale for display",
            "experimental": instance.experimental,
            "ballot_type": instance.metadata.get("vote_type", "unknown"),
            "historical_rule": instance.metadata.get("rule", "unknown"),
            "voter_count": len(instance.voters),
            "proposal_count": len(instance.proposals),
            "voter_metadata_columns_ignored": list(instance.voter_metadata_columns_ignored),
            "project_metadata_columns_ignored_by_rule": list(instance.project_metadata_columns_ignored),
            "official_selection_values_preserved": official_values,
            "official_selection_comparison_status": official_status,
        },
        "hfi_mes_uncompleted": {
            "metrics": allocation_metrics(mes),
            "public_receipt": public_allocation_receipt(mes),
        },
        "greedy_approval_count": greedy_count,
        "greedy_cost_satisfaction": greedy_cost,
        "official_selection_overlap_descriptive_only": official_vs,
        "interpretation": (
            "Retrospective rule comparison, not proof of social welfare, democratic legitimacy, "
            "or causal impact. Recorded winners may reflect custom rules, offline ballots, "
            "external funds, category/district constraints, or separate screening."
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("corpus_dir", type=Path, help="Directory recursively containing local .pb files")
    parser.add_argument("--limit", type=int, default=0, help="Maximum files; 0 means all")
    parser.add_argument("--include-experimental", action="store_true", help="include Pabulib datasets explicitly marked experimental/artificial")
    parser.add_argument("--source-manifest", type=Path, default=None, help="JSON manifest binding local files to source commit/blob, retrieval, terms and privacy review")
    parser.add_argument("--require-source-review", action="store_true", help="fail closed unless every dataset has approved terms and privacy reviews")
    parser.add_argument("--output", type=Path, default=Path("pabulib-corpus-results.json"))
    args = parser.parse_args()
    if args.limit < 0:
        parser.error("--limit cannot be negative")
    if args.require_source_review and args.source_manifest is None:
        parser.error("--require-source-review requires --source-manifest")
    paths = sorted(p for p in args.corpus_dir.rglob("*.pb") if p.is_file())
    if args.limit:
        paths = paths[: args.limit]
    if not paths:
        parser.error("no .pb files found under corpus_dir")

    source_entries: dict[str, dict] = {}
    source_manifest_digest = None
    if args.source_manifest is not None:
        try:
            source_entries, source_manifest_digest = load_source_manifest(args.source_manifest)
        except (OSError, AllocationInputError) as exc:
            parser.error(str(exc))

    results = []
    failures: list[dict] = []
    for path in paths:
        relative_path = path.relative_to(args.corpus_dir).as_posix()
        try:
            results.append(run_file(
                path,
                include_experimental=args.include_experimental,
                relative_path=relative_path,
                source_entry=source_entries.get(relative_path),
                source_manifest_supplied=args.source_manifest is not None,
                require_source_review=args.require_source_review,
            ))
        except (AllocationInputError, UnicodeDecodeError, OSError) as exc:
            failures.append({
                "corpus_relative_path": relative_path,
                "file_name": path.name,
                "failure_type": type(exc).__name__,
                "reason": str(exc),
            })

    counts = Counter(row["dataset"]["official_selection_comparison_status"] for row in results)
    source_counts = Counter(row["dataset"]["source_provenance"]["status"] for row in results)
    algorithm_profile, algorithm_profile_digest = load_algorithm_profile()
    output = {
        "algorithm_profile": algorithm_profile,
        "algorithm_profile_sha256": algorithm_profile_digest,
        "benchmark": "HFI-v0.8-local-Pabulib-corpus-rule-replay",
        "files_discovered": len(paths),
        "files_supported": len(results),
        "files_rejected_or_unreadable": len(failures),
        "official_selection_comparison_status_counts": dict(counts),
        "source_provenance_status_counts": dict(source_counts),
        "source_manifest_sha256": source_manifest_digest,
        "source_review_required": args.require_source_review,
        "results": results,
        "failures": failures,
        "privacy_note": "No voter IDs, ballot patterns, or demographic values are written to this report.",
        "tie_break_note": "The HFI tie-break profile uses the cost and initial-approval tie-breaks documented by Pabulib Checker, then applies a deterministic seed lottery. Pabulib Checker rejects a remaining tie; Pabutools defaults to lexicographic tie-breaking. Reported HFI/Pabutools differences on unresolved ties are therefore profile differences, not necessarily arithmetic defects. The deterministic seed is solely for retrospective reproducibility; live allocations require a pre-ballot commitment and independent post-close entropy source.",
        "completion_note": "HFI output is uncompleted MES. Pabulib equalshares/add1 and Pabutools voter_budget_increment=1 are distinct completion profiles and must be evaluated separately.",
        "scope_note": "Only single-budget approval profiles and explicitly supported metadata are processed; unsupported voting rules and allocation constraints fail closed.",
        "experimental_policy": "Datasets marked experimental are excluded unless --include-experimental is explicitly supplied.",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps({
        "files_discovered": len(paths),
        "files_supported": len(results),
        "files_rejected_or_unreadable": len(failures),
        "source_provenance_status_counts": dict(source_counts),
        "output": str(args.output),
    }, indent=2))
    return 0 if results else 2


if __name__ == "__main__":
    raise SystemExit(main())
