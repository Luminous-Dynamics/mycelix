from __future__ import annotations
import copy
import hashlib
import json
import unittest
from pathlib import Path

from src.obligation_binding import resolve_obligation_binding

ROOT = Path(__file__).resolve().parents[1]
REGISTRY = ROOT / "obligations" / "sa_water_obligations_v0.3.json"
PROFILE_BYTES = REGISTRY.read_bytes()
PROFILE = json.loads(PROFILE_BYTES)
PROFILE_SHA = hashlib.sha256(PROFILE_BYTES).hexdigest()
PANEL = json.loads((ROOT / "fixtures" / "panel.json").read_text(encoding="utf-8"))
BASE = next(x for x in PANEL["cases"] if x["case_id"] == "W3-POS-01")


def package_for(obligation_id: str) -> dict:
    package = copy.deepcopy(BASE)
    item = next(x for x in PROFILE["obligations"] if x["obligation_id"] == obligation_id)
    contract = item.get("measurement_contract")
    package["measurement"]["service_obligation_ref"] = obligation_id
    package["measurement"]["metric_code"] = item["metric"]
    if contract:
        package["measurement"]["unit"] = contract["unit"]
        package["obligation_binding"] = {
            "profile_id": PROFILE["profile_id"],
            "profile_sha256": PROFILE_SHA,
            "obligation_id": obligation_id,
            "scope_level": (contract.get("allowed_scope_levels") or ["ZONE"])[0],
        }
    else:
        package["measurement"]["unit"] = "reported aggregate"
        package["obligation_binding"] = {
            "profile_id": PROFILE["profile_id"],
            "profile_sha256": PROFILE_SHA,
            "obligation_id": obligation_id,
            "scope_level": "WSA",
        }
    return package


class ObligationBindingTests(unittest.TestCase):
    def test_exact_pressure_obligation_resolves_but_is_not_evaluated(self):
        result = resolve_obligation_binding(package_for("SA-WATER-PRESSURE-MANAGEMENT-2025"), REGISTRY)
        self.assertEqual(result["status"], "RESOLVED")
        self.assertEqual(result["evaluation_status"], "UNSUPPORTED")
        self.assertEqual(result["profile_id"], PROFILE["profile_id"])

    def test_profile_digest_mutation_is_blocked(self):
        package = package_for("SA-WATER-PRESSURE-MANAGEMENT-2025")
        package["obligation_binding"]["profile_sha256"] = "0" * 64
        result = resolve_obligation_binding(package, REGISTRY)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["reason"], "OBLIGATION_PROFILE_DIGEST_MISMATCH")

    def test_stale_profile_id_is_blocked(self):
        package = package_for("SA-WATER-PRESSURE-MANAGEMENT-2025")
        package["obligation_binding"]["profile_id"] = "SA-WATER-SERVICE-OBLIGATIONS-2025-v0.2"
        result = resolve_obligation_binding(package, REGISTRY)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["reason"], "STALE_OR_UNKNOWN_PROFILE_ID")

    def test_unknown_obligation_is_blocked(self):
        package = package_for("SA-WATER-PRESSURE-MANAGEMENT-2025")
        package["obligation_binding"]["obligation_id"] = "DOES-NOT-EXIST"
        result = resolve_obligation_binding(package, REGISTRY)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["reason"], "UNKNOWN_OBLIGATION_ID")

    def test_obligation_reference_mismatch_is_blocked(self):
        package = package_for("SA-WATER-PRESSURE-MANAGEMENT-2025")
        package["measurement"]["service_obligation_ref"] = "SA-WATER-BASIC-VOLUME-2025"
        result = resolve_obligation_binding(package, REGISTRY)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["reason"], "OBLIGATION_REFERENCE_MISMATCH")

    def test_metric_mismatch_is_blocked(self):
        package = package_for("SA-WATER-PRESSURE-MANAGEMENT-2025")
        package["measurement"]["metric_code"] = "household_month_delivered_volume"
        result = resolve_obligation_binding(package, REGISTRY)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["reason"], "OBLIGATION_METRIC_MISMATCH")

    def test_unit_mismatch_is_blocked(self):
        package = package_for("SA-WATER-PRESSURE-MANAGEMENT-2025")
        package["measurement"]["unit"] = "kPa"
        result = resolve_obligation_binding(package, REGISTRY)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["reason"], "OBLIGATION_UNIT_MISMATCH")

    def test_spatial_aggregation_mismatch_is_blocked(self):
        package = package_for("SA-WATER-BASIC-VOLUME-2025")
        package["obligation_binding"]["scope_level"] = "CITY"
        result = resolve_obligation_binding(package, REGISTRY)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["reason"], "OBLIGATION_SPATIAL_AGGREGATION_MISMATCH")

    def test_unimplemented_obligation_is_explicitly_unsupported(self):
        package = package_for("SA-REG5-WATER-SAFETY-PLAN-EACH-SYSTEM")
        result = resolve_obligation_binding(package, REGISTRY)
        self.assertEqual(result["status"], "RESOLVED")
        self.assertEqual(result["evaluation_status"], "UNSUPPORTED")

    def test_missing_binding_is_blocked(self):
        package = package_for("SA-WATER-PRESSURE-MANAGEMENT-2025")
        package.pop("obligation_binding")
        result = resolve_obligation_binding(package, REGISTRY)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["reason"], "MISSING_OBLIGATION_BINDING")


if __name__ == "__main__":
    unittest.main(verbosity=2)
