"""Deterministic Bitstring Status List oracle sweep; not a throughput benchmark."""
from __future__ import annotations
import copy
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from bitstring_status import evaluate_bitstring_status, find_duplicate_status_indexes

NOW = datetime(2026, 12, 17, 12, 0, tzinfo=timezone.utc)
ISSUER = "did:mycelix:status-authority"
ENTRY = {"type": "BitstringStatusListEntry", "statusPurpose": "revocation",
         "statusListIndex": "83241",
         "statusListCredential": "https://issuer.example/status/list/2026-12"}
LIST = {"id": "https://issuer.example/status/list/2026-12",
        "type": ["VerifiableCredential", "BitstringStatusListCredential"],
        "issuer": ISSUER, "validFrom": "2026-12-17T11:59:00Z",
        "validUntil": "2026-12-17T12:05:00Z",
        "credentialSubject": {"type": "BitstringStatusList",
          "statusPurpose": ["revocation", "suspension"],
          "encodedList": "uH4sIA-status-list-fixture"},
        "proof_verification": "VALID", "snapshot_digest": "sha256:status-list-v1"}


def mutate(name, entry, listing):
    bit = 0
    retrieved_from = entry.get("statusListCredential")
    if name == "missing_entry_url":
        entry["statusListCredential"] = None
        retrieved_from = None
    elif name == "malformed_index":
        entry["statusListIndex"] = "not-an-index"
    elif name == "wrong_dereference_url":
        retrieved_from = "https://wrong.example/status/list"
    elif name == "missing_list_type":
        listing["type"] = ["VerifiableCredential"]
    elif name == "wrong_purpose":
        listing["credentialSubject"]["statusPurpose"] = ["suspension"]
    elif name == "missing_encoded_list":
        listing["credentialSubject"].pop("encodedList")
    elif name == "unverified_list":
        listing["proof_verification"] = "UNKNOWN"
    elif name == "untrusted_list_issuer":
        listing["issuer"] = "did:evil"
    elif name == "stale_list":
        listing["validFrom"] = "2026-12-17T11:00:00Z"
    elif name == "expired_list":
        listing["validUntil"] = "2026-12-17T11:59:00Z"
    elif name == "revoked_bit":
        bit = 1
    elif name == "missing_snapshot_digest":
        listing.pop("snapshot_digest")
    elif name == "unsupported_multibit":
        entry["statusSize"] = 2
    elif name == "unsupported_custom_purpose":
        entry["statusPurpose"] = "custom-care-purpose"
        listing["credentialSubject"]["statusPurpose"] = ["custom-care-purpose"]
    return entry, listing, bit, retrieved_from


def main(count: int = 10_000) -> int:
    families = ["missing_entry_url", "malformed_index", "wrong_dereference_url",
        "missing_list_type", "wrong_purpose", "missing_encoded_list", "unverified_list",
        "untrusted_list_issuer", "stale_list", "expired_list", "revoked_bit",
        "missing_snapshot_digest", "unsupported_multibit"]
    histogram, failures = {}, []
    for i in range(count):
        family = families[i % len(families)]
        entry, listing, bit, retrieved_from = mutate(
            family, copy.deepcopy(ENTRY), copy.deepcopy(LIST))
        result = evaluate_bitstring_status(entry=entry, status_list=listing,
            retrieved_from=retrieved_from, trusted_status_list_issuers={ISSUER},
            decoded_status_bit=bit, now=NOW, max_status_list_age_seconds=300)
        histogram[result.disposition] = histogram.get(result.disposition, 0) + 1
        if result.disposition == "ELIGIBLE":
            failures.append({"case": i, "mutation": family, "result": result.disposition})

    positive = evaluate_bitstring_status(entry=ENTRY, status_list=LIST,
        retrieved_from=ENTRY["statusListCredential"],
        trusted_status_list_issuers={ISSUER}, decoded_status_bit=0, now=NOW,
        max_status_list_age_seconds=300)
    alias = dict(ENTRY, statusListIndex="00083241")
    duplicate = find_duplicate_status_indexes([ENTRY, alias])
    report = {"benchmark": "bitstring-status-list-conformance-sweep-v0.1",
        "cases": count, "mutation_families": len(families),
        "negative_control_accepted": histogram.get("ELIGIBLE", 0),
        "negative_control_failures": failures,
        "negative_disposition_histogram": histogram,
        "positive_control_disposition": positive.disposition,
        "positive_control_passed": positive.disposition == "ELIGIBLE",
        "integer_equivalent_duplicate_slots_detected": len(duplicate) == 1,
        "oracle_only": True, "cryptographic_verification_performed": False,
        "status_list_fetch_or_decompression_performed": False,
        "bitstring_decoding_performed": False,
        "production_effect_enforcement_performed": False}
    print(json.dumps(report, indent=2, sort_keys=True))
    return int(bool(failures) or not report["positive_control_passed"]
               or not report["integer_equivalent_duplicate_slots_detected"])


if __name__ == "__main__":
    raise SystemExit(main())
