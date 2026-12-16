#!/usr/bin/env python3
"""Validate a dated Peppol profile-family calendar and its fail-closed selectors.

This checks registry structure, schema conformance and calendar semantics only.
It is not an invoice validator, network participant lookup, access-point test,
SARS conformance tool, or legal applicability engine.
"""
from __future__ import annotations

import argparse
import json
import sys
import unittest
from datetime import date
from pathlib import Path
from typing import Any

try:
    from jsonschema import Draft202012Validator, FormatChecker
except ImportError as exc:  # fail closed; the dependency is pinned in scripts/requirements-peppol-profile-calendar.txt
    raise SystemExit("jsonschema is required; install scripts/requirements-peppol-profile-calendar.txt") from exc

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_REGISTRY = ROOT / "docs/finance/peppol-billing-profile-calendar.v1.json"
DEFAULT_SCHEMA = ROOT / "docs/finance/peppol-billing-profile-calendar.v1.schema.json"


def parse_date(value: str, field: str) -> date:
    try:
        return date.fromisoformat(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field} must be an ISO-8601 date: {value!r}") from exc


def load_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot load JSON {path}: {exc}") from exc
    if not isinstance(value, dict):
        raise ValueError(f"JSON root must be an object: {path}")
    return value


def validate_schema(instance: dict[str, Any], schema: dict[str, Any]) -> None:
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = sorted(validator.iter_errors(instance), key=lambda e: (list(e.absolute_path), e.message))
    if errors:
        rendered = "; ".join(
            f"{'/'.join(map(str, error.absolute_path)) or '<root>'}: {error.message}"
            for error in errors[:12]
        )
        raise ValueError(f"JSON Schema Draft 2020-12 validation failed: {rendered}")


def load_and_validate(registry_path: Path = DEFAULT_REGISTRY, schema_path: Path = DEFAULT_SCHEMA) -> dict[str, Any]:
    data = load_json(registry_path)
    schema = load_json(schema_path)
    validate_schema(data, schema)
    validate_registry_semantics(data)
    return data


def _select(versions: list[dict[str, Any]], as_of: date) -> dict[str, Any] | None:
    for item in versions:
        start = date.fromisoformat(item["mandatory_use_from"])
        end = date.fromisoformat(item["mandatory_use_until"]) if item["mandatory_use_until"] else None
        if as_of >= start and (end is None or as_of <= end):
            return item
    return None


def _validate_intervals(versions: list[dict[str, Any]], name: str, snapshot: date) -> dict[str, Any]:
    previous_end: date | None = None
    names: set[str] = set()
    for index, item in enumerate(versions):
        version = item.get("version")
        if not isinstance(version, str) or version in names:
            raise ValueError(f"{name}: missing or duplicate version {version!r}")
        names.add(version)
        start = parse_date(item["mandatory_use_from"], f"{name}.{version}.mandatory_use_from")
        end = parse_date(item["mandatory_use_until"], f"{name}.{version}.mandatory_use_until") if item["mandatory_use_until"] else None
        publication_field = "release_date" if "release_date" in item else "publication_date"
        publication = parse_date(item[publication_field], f"{name}.{version}.{publication_field}")
        if publication > start:
            raise ValueError(f"{name}.{version}: publication date is after mandatory-use date")
        if "schedule_publication_date" in item:
            schedule_publication = parse_date(item["schedule_publication_date"], f"{name}.{version}.schedule_publication_date")
            if schedule_publication > start:
                raise ValueError(f"{name}.{version}: schedule publication is after mandatory-use date")
        if end is not None and end < start:
            raise ValueError(f"{name}.{version}: interval is inverted")
        if previous_end is not None and start.toordinal() != previous_end.toordinal() + 1:
            raise ValueError(f"{name}: intervals must be contiguous in this bounded snapshot")
        if index < len(versions) - 1 and end is None:
            raise ValueError(f"{name}: only the final interval may be open-ended")
        digest = item.get("validation_artifact_bundle_sha256")
        if digest is not None:
            if not isinstance(digest, str) or len(digest) != 64 or any(ch not in "0123456789abcdef" for ch in digest):
                raise ValueError(f"{name}.{version}: invalid validation artifact SHA-256")
        previous_end = end
    if not versions or versions[-1]["mandatory_use_until"] is not None:
        raise ValueError(f"{name}: final interval must be open-ended")
    current = _select(versions, snapshot)
    if current is None:
        raise ValueError(f"{name}: snapshot falls outside represented intervals")
    return current


def validate_registry_semantics(data: dict[str, Any]) -> None:
    if data.get("schema_version") != "1.1.0":
        raise ValueError("unsupported schema_version")
    if data.get("registry_id") != "peppol-bis-billing-mandatory-use-calendar-v1":
        raise ValueError("unexpected registry_id")
    if data.get("status") != "source_pinned_profile_calendar_not_conformance_evidence":
        raise ValueError("registry status must preserve the non-conformance claim ceiling")
    if data.get("date_basis") != "participant_network_conformance_as_of_not_invoice_issue_date":
        raise ValueError("date basis must not infer a profile solely from invoice issue date")
    snapshot = parse_date(data["snapshot_as_of"], "snapshot_as_of")

    requirements = data["selection_requires"]
    required_selection = {
        "explicit_profile_selection", "participant_network_profile_confirmation",
        "jurisdiction_or_localization_profile_confirmation", "network_conformance_effective_date",
        "exact_validation_artifact_bundle_digest", "syntax_and_document_type",
        "applicable_country_and_counterparty_context",
    }
    if not isinstance(requirements, list) or not required_selection.issubset(requirements):
        raise ValueError("selection requirements omit a mandatory applicability input")

    bis = data["peppol_bis_billing"]
    if bis.get("profile_id") != "PEPPOL_BIS_BILLING_3_EU" or bis.get("jurisdiction") != "EU":
        raise ValueError("BIS Billing 3.x must remain explicitly EU-scoped")
    if bis.get("applicability") != "EU_network_profile_only_not_a_global_Peppol_calendar":
        raise ValueError("BIS Billing EU scope warning missing")
    if bis.get("profile_conformance_ready") is not False:
        raise ValueError("BIS calendar cannot claim conformance readiness without official artefact digests")
    bis_current = _validate_intervals(bis["versions"], "EU BIS Billing 3.x", snapshot)
    if bis_current["version"] != bis["current_mandatory_use_version_at_snapshot"]:
        raise ValueError("EU BIS current mandatory-use version does not match snapshot")
    if bis_current["version"] != "3.0.22-hotfix":
        raise ValueError("2026-12-16 EU BIS snapshot must resolve to 3.0.22-hotfix")
    future = next((v for v in bis["versions"] if v["version"] == "3.1.0"), None)
    if future is None or date.fromisoformat(future["mandatory_use_from"]) <= snapshot:
        raise ValueError("3.1.0 must remain future mandatory-use on this snapshot")

    pint = data["pint_bis_billing_global_base"]
    if pint.get("profile_id") != "PEPPOL_PINT_BIS_BILLING_GLOBAL_BASE":
        raise ValueError("PINT global base profile ID mismatch")
    if pint.get("requires_localization_profile") is not True or pint.get("profile_conformance_ready") is not False:
        raise ValueError("PINT base must require localization and cannot claim final conformance")
    pint_current = _validate_intervals(pint["versions"], "PINT global Billing base", snapshot)
    if pint_current["version"] != pint["current_global_base_version_at_snapshot"] or pint_current["version"] != "1.1.3":
        raise ValueError("PINT 1.1.3 must remain the current global base at snapshot")
    pint_future = next((v for v in pint["versions"] if v["version"] == "1.1.4"), None)
    if pint_future is None or date.fromisoformat(pint_future["mandatory_use_from"]) <= snapshot:
        raise ValueError("PINT 1.1.4 must remain future mandatory-use on this snapshot")

    ubl = data["independent_syntax_standard"]
    if ubl.get("profile_id") != "OASIS_UBL_2_5" or ubl.get("version") != "2.5":
        raise ValueError("UBL 2.5 must remain a separate syntax-standard entry")
    if ubl.get("not_equivalent_to_peppol_bis_profile") is not True or ubl.get("not_sufficient_for_jurisdictional_tax_conformance") is not True:
        raise ValueError("UBL 2.5 equivalence guards missing")

    sars_profiles = [profile for profile in data["jurisdiction_profiles"] if profile.get("profile_id") == "SARS_VAT_MODERNISATION_ZA"]
    if len(sars_profiles) != 1:
        raise ValueError("exactly one SARS VAT Modernisation profile is required")
    sars = sars_profiles[0]
    if sars.get("status") != "regulatory_profile_pending" or sars.get("may_be_substituted_by_peppol") is not False:
        raise ValueError("SARS profile must remain pending and cannot fall back to Peppol")
    for field in ("technical_profile_digest", "validation_artifact_bundle_sha256", "accreditation_profile_digest"):
        if sars.get(field) is not None:
            raise ValueError(f"SARS {field} must remain null until officially source-pinned")

    if len(data["non_equivalences"]) < 9:
        raise ValueError("missing profile-family or epistemic non-equivalences")
    if len(data["sources"]) < 7:
        raise ValueError("source register incomplete")


def select_eu_bis_version(data: dict[str, Any], conformance_as_of: date, jurisdiction: str | None) -> dict[str, Any] | None:
    """Select an EU BIS Billing calendar candidate, never a global profile."""
    if jurisdiction != "EU":
        return None
    return _select(data["peppol_bis_billing"]["versions"], conformance_as_of)


def select_pint_global_base(data: dict[str, Any], conformance_as_of: date) -> dict[str, Any] | None:
    """Select only the global PINT base version; does not select localization."""
    return _select(data["pint_bis_billing_global_base"]["versions"], conformance_as_of)


def resolve_profile(
    data: dict[str, Any],
    requested_profile_id: str,
    conformance_as_of: date,
    participant_profile_confirmed: bool,
    jurisdiction: str | None = None,
    localization_profile_id: str | None = None,
) -> dict[str, Any]:
    if requested_profile_id == "SARS_VAT_MODERNISATION_ZA":
        return {"status": "regulatory_profile_pending", "conformance_ready": False, "reason": "SARS technical, regulatory and accreditation profile is not pinned in this registry."}
    if requested_profile_id == "OASIS_UBL_2_5":
        return {"status": "syntax_standard_only", "conformance_ready": False, "reason": "UBL syntax status does not establish Peppol or jurisdictional tax conformance."}
    if requested_profile_id == "PEPPOL_BIS_BILLING_3_EU":
        if not participant_profile_confirmed:
            return {"status": "participant_applicability_unconfirmed", "conformance_ready": False}
        if jurisdiction is None:
            return {"status": "jurisdiction_required", "conformance_ready": False}
        if jurisdiction != "EU":
            return {"status": "profile_not_applicable_to_jurisdiction", "conformance_ready": False, "jurisdiction": jurisdiction}
        selected = select_eu_bis_version(data, conformance_as_of, jurisdiction)
        if selected is None:
            return {"status": "outside_calendar_coverage", "conformance_ready": False}
        return {"status": "candidate_unqualified_artifacts", "conformance_ready": False, "version": selected["version"], "jurisdiction": "EU", "reason": "Official validation-artifact bundle digest and participant-specific conformance context are not qualified in this registry."}
    if requested_profile_id == "PEPPOL_PINT_BIS_BILLING_GLOBAL_BASE":
        if not participant_profile_confirmed:
            return {"status": "participant_applicability_unconfirmed", "conformance_ready": False}
        selected = select_pint_global_base(data, conformance_as_of)
        if selected is None:
            return {"status": "outside_calendar_coverage", "conformance_ready": False}
        if not localization_profile_id:
            return {"status": "localization_required", "conformance_ready": False, "global_base_version": selected["version"]}
        return {"status": "unsupported_localization_profile", "conformance_ready": False, "global_base_version": selected["version"], "localization_profile_id": localization_profile_id}
    return {"status": "unsupported_profile", "conformance_ready": False, "reason": "Unknown or unregistered profile ID; no fallback is permitted."}


class CalendarTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.data = load_and_validate()

    def eu_version_at(self, value: str, jurisdiction: str = "EU") -> str | None:
        result = select_eu_bis_version(self.data, date.fromisoformat(value), jurisdiction)
        return result["version"] if result else None

    def pint_version_at(self, value: str) -> str | None:
        result = select_pint_global_base(self.data, date.fromisoformat(value))
        return result["version"] if result else None

    def test_eu_august_boundary(self) -> None:
        self.assertEqual(self.eu_version_at("2026-08-16"), "3.0.20-hotfix")
        self.assertEqual(self.eu_version_at("2026-08-17"), "3.0.21")

    def test_eu_december_boundary(self) -> None:
        self.assertEqual(self.eu_version_at("2026-12-13"), "3.0.21")
        self.assertEqual(self.eu_version_at("2026-12-14"), "3.0.22-hotfix")

    def test_eu_february_boundary(self) -> None:
        self.assertEqual(self.eu_version_at("2027-02-21"), "3.0.22-hotfix")
        self.assertEqual(self.eu_version_at("2027-02-22"), "3.1.0")

    def test_bis_eu_does_not_resolve_for_south_africa(self) -> None:
        self.assertIsNone(self.eu_version_at("2026-12-16", "ZA"))
        result = resolve_profile(self.data, "PEPPOL_BIS_BILLING_3_EU", date(2026, 12, 16), True, jurisdiction="ZA")
        self.assertEqual(result["status"], "profile_not_applicable_to_jurisdiction")

    def test_bis_requires_jurisdiction(self) -> None:
        result = resolve_profile(self.data, "PEPPOL_BIS_BILLING_3_EU", date(2026, 12, 16), True)
        self.assertEqual(result["status"], "jurisdiction_required")

    def test_bis_requires_participant_confirmation(self) -> None:
        result = resolve_profile(self.data, "PEPPOL_BIS_BILLING_3_EU", date(2026, 12, 16), False, jurisdiction="EU")
        self.assertEqual(result["status"], "participant_applicability_unconfirmed")

    def test_bis_candidate_never_claims_conformance_without_digest(self) -> None:
        result = resolve_profile(self.data, "PEPPOL_BIS_BILLING_3_EU", date(2026, 12, 16), True, jurisdiction="EU")
        self.assertEqual(result["status"], "candidate_unqualified_artifacts")
        self.assertEqual(result["version"], "3.0.22-hotfix")
        self.assertFalse(result["conformance_ready"])

    def test_bis_future_31_boundary(self) -> None:
        self.assertEqual(self.eu_version_at("2027-02-22"), "3.1.0")

    def test_pint_global_base_boundary(self) -> None:
        self.assertEqual(self.pint_version_at("2027-03-07"), "1.1.3")
        self.assertEqual(self.pint_version_at("2027-03-08"), "1.1.4")

    def test_pint_global_base_requires_localization(self) -> None:
        result = resolve_profile(self.data, "PEPPOL_PINT_BIS_BILLING_GLOBAL_BASE", date(2026, 12, 16), True)
        self.assertEqual(result["status"], "localization_required")
        self.assertEqual(result["global_base_version"], "1.1.3")
        self.assertFalse(result["conformance_ready"])

    def test_pint_unknown_localization_fails_closed(self) -> None:
        result = resolve_profile(self.data, "PEPPOL_PINT_BIS_BILLING_GLOBAL_BASE", date(2026, 12, 16), True, localization_profile_id="PINT_ZA_UNKNOWN")
        self.assertEqual(result["status"], "unsupported_localization_profile")

    def test_outside_coverage_is_unknown(self) -> None:
        self.assertIsNone(self.eu_version_at("2026-02-22"))

    def test_sars_profile_never_falls_back_to_peppol(self) -> None:
        result = resolve_profile(self.data, "SARS_VAT_MODERNISATION_ZA", date(2026, 12, 16), True, jurisdiction="ZA")
        self.assertEqual(result["status"], "regulatory_profile_pending")
        self.assertNotIn("version", result)

    def test_ubl_25_is_syntax_only(self) -> None:
        result = resolve_profile(self.data, "OASIS_UBL_2_5", date(2026, 12, 16), True)
        self.assertEqual(result["status"], "syntax_standard_only")
        self.assertFalse(result["conformance_ready"])

    def test_unknown_profile_fails_closed(self) -> None:
        result = resolve_profile(self.data, "PEPPOL_BIS_BILLING_9", date(2026, 12, 16), True, jurisdiction="EU")
        self.assertEqual(result["status"], "unsupported_profile")

    def test_schema_is_draft_2020_12_and_validates_calendar(self) -> None:
        schema = load_json(DEFAULT_SCHEMA)
        validate_schema(self.data, schema)
        self.assertEqual(schema["$schema"], "https://json-schema.org/draft/2020-12/schema")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--registry", type=Path, default=DEFAULT_REGISTRY)
    parser.add_argument("--schema", type=Path, default=DEFAULT_SCHEMA)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    try:
        data = load_and_validate(args.registry, args.schema)
    except (ValueError, OSError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2
    print(f"PASS: Draft 2020-12 schema and profile-family calendar valid at {data['snapshot_as_of']}")
    print("PASS: EU BIS and global PINT base calendars remain distinct; no conformance claims emitted")
    if args.self_test:
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(CalendarTests)
        result = unittest.TextTestRunner(verbosity=2).run(suite)
        return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main())
