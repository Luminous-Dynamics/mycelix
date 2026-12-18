#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Fail-closed LEGAL-INTEROP source-register validator; not a legal decision engine."""
from __future__ import annotations

import argparse
import json
import re
import sys
from datetime import date, datetime
from pathlib import Path
from urllib.parse import urlparse

SUPPORTED = {
    "$schema", "$id", "title", "description", "type", "additionalProperties",
    "required", "properties", "const", "enum", "minLength", "pattern", "format",
    "minItems", "items",
}
CLAIM_CEILING = "SOURCE_METADATA_ONLY_NOT_LEGAL_ADVICE_NOT_APPLICABILITY_NOT_COMPLIANCE"
OFFICIAL = {
    "OFFICIAL_GAZETTE", "OFFICIAL_LEGISLATURE", "OFFICIAL_EXECUTIVE_OR_AGENCY",
    "COURT_OR_TRIBUNAL", "REGIONAL_OR_INTERNATIONAL_ORGANIZATION",
}
REQUIRES_REVIEW = {
    "IN_FORCE_CLAIM", "PARTIALLY_IN_FORCE_CLAIM", "REPEALED_CLAIM",
    "SUSPENDED_CLAIM", "SUPERSEDED_CLAIM",
}
EVENT_SEMANTICS = {
    "SIGNED": {"SIGNATURE_DATE"},
    "PUBLISHED": {"PUBLICATION_DATE"},
    "COMMENCED": {"COMMENCEMENT_DATE", "EFFECTIVE_DATE"},
    "PARTIALLY_COMMENCED": {"COMMENCEMENT_DATE", "EFFECTIVE_DATE"},
    "ADOPTED": {"ADOPTION_DATE"},
    "ASSENTED": {"ASSENT_DATE"},
    "REPEALED": {"REPEAL_DATE", "EFFECTIVE_DATE"},
    "SUSPENDED": {"EFFECTIVE_DATE", "ORDER_DATE"},
    "INVALIDATED": {"ORDER_DATE", "EFFECTIVE_DATE"},
    "CONSOLIDATED": {"PUBLICATION_DATE", "EFFECTIVE_DATE"},
    "COURT_OR_TRIBUNAL_EVENT": {"ORDER_DATE"},
    "PROPOSED": {"UNRESOLVED", "OTHER"},
    "AMENDED": {"EFFECTIVE_DATE", "PUBLICATION_DATE", "UNRESOLVED"},
    "TRANSITIONAL_EVENT": {"EFFECTIVE_DATE", "UNRESOLVED"},
    "UNKNOWN": {"UNRESOLVED", "OTHER"},
    "OTHER": {"OTHER", "UNRESOLVED"},
}


def is_type(value, expected):
    checks = {
        "object": lambda x: isinstance(x, dict),
        "array": lambda x: isinstance(x, list),
        "string": lambda x: isinstance(x, str),
        "boolean": lambda x: isinstance(x, bool),
        "null": lambda x: x is None,
        "integer": lambda x: isinstance(x, int) and not isinstance(x, bool),
        "number": lambda x: isinstance(x, (int, float)) and not isinstance(x, bool),
    }
    if isinstance(expected, list):
        return any(is_type(value, item) for item in expected)
    return expected in checks and checks[expected](value)


def schema_definition_errors(schema, path="$"):
    """Fail closed if the record schema uses a keyword this subset does not implement."""
    if not isinstance(schema, dict):
        return [f"{path}: schema node is not an object"]
    errors = []
    extra = set(schema) - SUPPORTED
    if extra:
        errors.append(f"{path}: unsupported schema keywords {sorted(extra)}")
    if schema.get("$schema") not in (None, "https://json-schema.org/draft/2020-12/schema"):
        errors.append(f"{path}: only Draft 2020-12 is supported")
    if schema.get("format") not in (None, "date", "date-time", "uri"):
        errors.append(f"{path}: unsupported format")
    for key, child in schema.get("properties", {}).items():
        errors.extend(schema_definition_errors(child, f"{path}.{key}"))
    if "items" in schema:
        errors.extend(schema_definition_errors(schema["items"], f"{path}[]"))
    return errors


def format_ok(value, fmt):
    if not fmt:
        return True
    if fmt == "uri":
        parsed = urlparse(value)
        # HTTP identifiers are allowed because some persistent legal identifiers
        # (including ELI forms) use HTTP URIs; HTTPS remains preferred for retrieval.
        return parsed.scheme in {"http", "https"} and bool(parsed.netloc)
    try:
        if fmt == "date":
            return date.fromisoformat(value).isoformat() == value
        if fmt == "date-time":
            parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
            return "T" in value and parsed.tzinfo is not None
    except ValueError:
        return False
    return False


def schema_errors(schema, value, path="$"):
    """Validate the explicit subset used by legal-instrument-record-v0.1.schema.json."""
    errors = []
    expected = schema.get("type")
    if expected and not is_type(value, expected):
        return [f"{path}: type mismatch"]
    if "const" in schema and value != schema["const"]:
        errors.append(f"{path}: const mismatch")
    if "enum" in schema and value not in schema["enum"]:
        errors.append(f"{path}: enum mismatch")
    if isinstance(value, str):
        if len(value) < schema.get("minLength", 0):
            errors.append(f"{path}: minLength")
        pattern = schema.get("pattern")
        if pattern and re.search(pattern, value) is None:
            errors.append(f"{path}: pattern mismatch")
        if not format_ok(value, schema.get("format")):
            errors.append(f"{path}: invalid {schema.get('format')}")
    elif isinstance(value, list):
        if len(value) < schema.get("minItems", 0):
            errors.append(f"{path}: minItems")
        if "items" in schema:
            for index, item in enumerate(value):
                errors.extend(schema_errors(schema["items"], item, f"{path}[{index}]"))
    elif isinstance(value, dict):
        for key in schema.get("required", []):
            if key not in value:
                errors.append(f"{path}: missing {key}")
        properties = schema.get("properties", {})
        if schema.get("additionalProperties") is False:
            for key in value:
                if key not in properties:
                    errors.append(f"{path}: additional property {key}")
        for key, child in properties.items():
            if key in value:
                errors.extend(schema_errors(child, value[key], f"{path}.{key}"))
    return errors


def validate_register(schema, fixture):
    errors = schema_definition_errors(schema)
    if errors:
        return errors
    if fixture.get("profile_version") != "0.1":
        errors.append("fixture: unsupported profile version")
    records = fixture.get("instruments")
    if not isinstance(records, list) or not records:
        return errors + ["fixture: instruments must be non-empty"]
    instrument_ids = [record.get("instrument_id") for record in records]
    if len(instrument_ids) != len(set(instrument_ids)):
        errors.append("fixture: duplicate instrument_id")

    for index, record in enumerate(records):
        path = f"instruments[{index}]"
        before = len(errors)
        errors.extend(schema_errors(schema, record, path))
        if len(errors) > before:
            continue

        authority_class = record["source_authority"]["authority_class"]
        manifestations = record["manifestations"]
        manifestation_ids = [item["manifestation_id"] for item in manifestations]
        if len(manifestation_ids) != len(set(manifestation_ids)):
            errors.append(f"{path}: duplicate manifestation_id")
        manifestation_map = {item["manifestation_id"]: item for item in manifestations}

        for manifestation in manifestations:
            if manifestation.get("is_authoritative_expression") is True and authority_class not in OFFICIAL:
                errors.append(f"{path}: non-official source claims authoritative expression")
            if manifestation.get("sha256", "").lower() == "0" * 64:
                errors.append(f"{path}: placeholder SHA-256")

        declared_uris = {record["source_authority"]["uri"]}
        declared_uris.update(item["uri"] for item in manifestations)
        events = record["lifecycle"]["events"]
        event_types = {event["event_type"] for event in events}
        for event in events:
            if event["source_uri"] not in declared_uris:
                errors.append(f"{path}: event source URI is undeclared")
            allowed = EVENT_SEMANTICS.get(event["event_type"], set())
            if event["event_date_semantics"] not in allowed:
                errors.append(f"{path}: event type/date semantics mismatch")
            if event["event_date_semantics"] == "UNRESOLVED" and event["event_date"] is not None:
                errors.append(f"{path}: unresolved date must remain null")
            if event["event_date_semantics"] != "UNRESOLVED" and event["event_date"] is None:
                errors.append(f"{path}: dated event has null date")

        status = record["lifecycle"]["status_assessment"]
        if status["state"] == "COMMENCEMENT_UNVERIFIED" and event_types & {"COMMENCED", "PARTIALLY_COMMENCED"}:
            errors.append(f"{path}: commencement unverified despite commencement event")
        if status["state"] in REQUIRES_REVIEW and status["review_state"] != "LEGAL_REVIEWED":
            errors.append(f"{path}: legal status claim requires LEGAL_REVIEWED")
        if status["state"] == "CONTESTED" and status["review_state"] != "CONTESTED":
            errors.append(f"{path}: contested status must retain CONTESTED")

        for provision in record["provisions"]:
            if provision["expression_manifestation_id"] not in manifestation_map:
                errors.append(f"{path}: missing manifestation reference")
            norm = provision.get("normative_representation", "NONE")
            interpretation_state = provision["interpretation_state"]
            if norm == "LEGALRULEML_1_0" and interpretation_state not in {"HUMAN_REVIEWED", "AUTHORITY_CONFIRMED"}:
                errors.append(f"{path}: LegalRuleML requires reviewed interpretation")
            if norm == "LEGALRULEML_1_0" and not provision.get("interpretation_reference"):
                errors.append(f"{path}: LegalRuleML lacks interpretation reference")
            if interpretation_state == "AUTHORITY_CONFIRMED" and not provision.get("interpretation_reference"):
                errors.append(f"{path}: authority-confirmed interpretation lacks reference")

        if record["claim_ceiling"] != CLAIM_CEILING:
            errors.append(f"{path}: claim ceiling was promoted")
    return errors


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--schema", type=Path, default=root / "schemas/legal-instrument-record-v0.1.schema.json")
    parser.add_argument("--fixture", type=Path, default=root / "fixtures/synthetic-water-law-source-register-v0.1.json")
    args = parser.parse_args()
    try:
        schema = json.loads(args.schema.read_text(encoding="utf-8"))
        fixture = json.loads(args.fixture.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        print(f"INPUT_ERROR: {exc}", file=sys.stderr)
        return 2
    errors = validate_register(schema, fixture)
    if errors:
        for error in errors:
            print(f"FAIL: {error}")
        return 1
    print(f"LEGAL_INTEROP_SOURCE_REGISTER_PASS records={len(fixture['instruments'])} profile={fixture['profile_version']}")
    print("NONCLAIMS: no legal validity, interpretation, applicability, compliance or standards conformance")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
