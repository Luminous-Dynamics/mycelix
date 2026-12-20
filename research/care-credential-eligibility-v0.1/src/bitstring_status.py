"""W3C Bitstring Status List v1.0 reference checks for Mycelix adapters.

This validates the status pointer and a decoded/signed status-list assertion.
It does not verify Data Integrity proofs, fetch a list, decompress encodedList,
or decode the bit itself. Those inputs must be verified by a trusted adapter.
"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
from urllib.parse import urlparse
from typing import Any, Iterable, Mapping


@dataclass(frozen=True)
class StatusListDecision:
    disposition: str
    reasons: tuple[str, ...]


def _time(value: Any):
    if not isinstance(value, str) or not value:
        return None
    try:
        value = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None
    return value.astimezone(timezone.utc) if value.tzinfo else None


def _https_url(value: Any) -> bool:
    if not isinstance(value, str) or not value:
        return False
    parsed = urlparse(value)
    return parsed.scheme == "https" and bool(parsed.netloc)


def validate_status_entry_pointer(entry: Mapping[str, Any] | None) -> StatusListDecision:
    """Validate status pointer fields before dereferencing.

    This profile requires HTTPS, which is stricter than the generic W3C URL
    requirement. It supports the four defined status purposes used here.
    """
    if not isinstance(entry, Mapping):
        return StatusListDecision("INDETERMINATE", ("credential_status_missing",))
    invalid, unknown = [], []
    if entry.get("type") != "BitstringStatusListEntry":
        invalid.append("status_entry_type_invalid")
    purpose = entry.get("statusPurpose")
    if not isinstance(purpose, str) or not purpose.strip():
        invalid.append("status_purpose_not_nonempty_string")
    elif purpose not in {"revocation", "suspension", "refresh", "message"}:
        # W3C permits ecosystem-defined purpose strings. This care profile does
        # not interpret them, so hold rather than misclassify them as malformed.
        unknown.append("status_purpose_not_supported_by_care_profile")
    index = entry.get("statusListIndex")
    if not isinstance(index, str) or not index.isascii() or not index.isdecimal():
        invalid.append("status_list_index_not_decimal_string")
    if not _https_url(entry.get("statusListCredential")):
        unknown.append("status_list_credential_url_missing_or_invalid")
    status_size = entry.get("statusSize", 1)
    if not isinstance(status_size, int) or isinstance(status_size, bool) or status_size < 1:
        invalid.append("status_size_invalid")
    elif status_size != 1:
        unknown.append("status_size_not_supported_by_care_profile")
    if invalid:
        return StatusListDecision("INELIGIBLE", tuple(sorted(set(invalid + unknown))))
    if unknown:
        return StatusListDecision("INDETERMINATE", tuple(sorted(set(unknown))))
    return StatusListDecision("ELIGIBLE", ("status_list_pointer_well_formed",))


def find_duplicate_status_indexes(entries: Iterable[Mapping[str, Any]]) -> list[dict[str, Any]]:
    """Find duplicate (status-list URI, purpose, integer index) slots."""
    seen: dict[tuple[str, str, str], int] = {}
    duplicates: list[dict[str, Any]] = []
    for position, entry in enumerate(entries):
        if not isinstance(entry, Mapping):
            duplicates.append({"position": position, "reason": "entry_not_object"})
            continue
        uri = entry.get("statusListCredential")
        purpose = entry.get("statusPurpose")
        index = entry.get("statusListIndex")
        if not (_https_url(uri) and isinstance(purpose, str) and isinstance(index, str)
                and index.isascii() and index.isdecimal()):
            duplicates.append({"position": position, "reason": "status_pointer_incomplete"})
            continue
        normalized_index = index.lstrip("0") or "0"
        key = (uri, purpose, normalized_index)
        if key in seen:
            duplicates.append({"position": position, "first_position": seen[key],
                               "statusListCredential": uri, "statusPurpose": purpose,
                               "statusListIndex": index, "normalizedIndex": normalized_index,
                               "reason": "duplicate_status_slot"})
        else:
            seen[key] = position
    return duplicates


def evaluate_bitstring_status(
    *,
    entry: Mapping[str, Any] | None,
    status_list: Mapping[str, Any] | None,
    retrieved_from: str | None,
    trusted_status_list_issuers: set[str],
    decoded_status_bit: int | None,
    now: datetime,
    max_status_list_age_seconds: int = 300,
) -> StatusListDecision:
    """Evaluate a trusted adapter's signed, decoded BitstringStatusList result.

    The status-list VC's own id is optional in W3C v1.0. retrieved_from records
    which URL the trusted adapter actually dereferenced from the entry pointer.
    The status-list issuer uses a trust set separate from the original VC issuer.
    """
    pointer = validate_status_entry_pointer(entry)
    if pointer.disposition != "ELIGIBLE":
        return pointer
    if not isinstance(status_list, Mapping):
        return StatusListDecision("INDETERMINATE", ("status_list_credential_missing",))
    unknown, invalid = [], []

    list_uri = entry.get("statusListCredential")
    if retrieved_from != list_uri:
        unknown.append("status_list_dereference_url_not_proven")
    types = status_list.get("type")
    if not isinstance(types, list) or "BitstringStatusListCredential" not in types:
        invalid.append("status_list_credential_type_invalid")

    subject = status_list.get("credentialSubject")
    if not isinstance(subject, Mapping) or subject.get("type") != "BitstringStatusList":
        invalid.append("status_list_subject_type_invalid")
    else:
        purposes = subject.get("statusPurpose")
        if isinstance(purposes, str):
            purposes = [purposes]
        if not isinstance(purposes, list) or entry.get("statusPurpose") not in purposes:
            invalid.append("status_list_purpose_mismatch")
        if not isinstance(subject.get("encodedList"), str) or not subject.get("encodedList"):
            unknown.append("status_list_encoded_list_missing")

    issuer = status_list.get("issuer")
    if isinstance(issuer, Mapping):
        issuer = issuer.get("id")
    if not isinstance(trusted_status_list_issuers, (set, frozenset)) or issuer not in trusted_status_list_issuers:
        invalid.append("status_list_issuer_not_trusted")
    if status_list.get("proof_verification") != "VALID":
        unknown.append("status_list_proof_not_verified")
    if not status_list.get("snapshot_digest"):
        unknown.append("status_list_snapshot_digest_missing")

    valid_from = _time(status_list.get("validFrom"))
    valid_until = _time(status_list.get("validUntil"))
    if valid_from is None or valid_until is None:
        unknown.append("status_list_validity_window_missing_or_invalid")
    else:
        if now < valid_from:
            unknown.append("status_list_not_yet_valid")
        if now >= valid_until:
            unknown.append("status_list_expired")
        if (now - valid_from).total_seconds() > max_status_list_age_seconds:
            unknown.append("status_list_stale_by_policy")

    if (not isinstance(decoded_status_bit, int) or isinstance(decoded_status_bit, bool)
            or decoded_status_bit not in (0, 1)):
        unknown.append("status_bit_not_verified_or_unsupported_size")
    elif decoded_status_bit == 1:
        purpose = entry.get("statusPurpose")
        if purpose == "revocation":
            invalid.append("credential_revoked_by_bitstring_status")
        elif purpose == "suspension":
            invalid.append("credential_suspended_by_bitstring_status")
        else:
            unknown.append("status_purpose_not_authorized_for_care_eligibility")

    if invalid:
        return StatusListDecision("INELIGIBLE", tuple(sorted(set(invalid + unknown))))
    if unknown:
        return StatusListDecision("INDETERMINATE", tuple(sorted(set(unknown))))
    return StatusListDecision("ELIGIBLE", ("trusted_current_bitstring_status_unset",))
