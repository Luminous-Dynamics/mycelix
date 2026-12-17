from __future__ import annotations

import unittest
from copy import deepcopy

from src.drinking_water_sampling_coverage import evaluate_drinking_water_sampling_coverage


CUTOFF = "2026-01-03T00:00:00Z"
PERIOD = {"starts_at": "2026-01-01T00:00:00Z", "ends_at": "2026-01-03T00:00:00Z"}
PLAN = {"profile_id": "SYNTHETIC-SAMPLING-PLAN-v1", "profile_sha256": "a" * 64}
JURISDICTION = {"profile_id": "LOCAL-WATER-RULES-v1", "profile_sha256": "b" * 64}


def system(system_id="sys-1"):
    return {
        "system_id": system_id,
        "system_type": "PIPED_NETWORK",
        "boundary_ref": "dma-1",
        "operator_ref": "utility-1",
        "jurisdiction_ref": "jurisdiction-x",
    }


def point(point_id="point-1", system_id="sys-1", role="HOUSEHOLD_TAP"):
    return {
        "point_id": point_id,
        "system_id": system_id,
        "point_role": role,
        "location_ref": f"location-{point_id}",
        "population_scope_ref": "population-zone-1",
        "representativeness_method_id": None,
        "risk_tier": "NOT_ASSESSED",
    }


def slot(slot_id="slot-1", point_id="point-1", system_id="sys-1",
         parameter="E_COLI", name="E. coli", unit="CFU/100mL",
         method="ISO-9308-METHOD", start="2026-01-01T00:00:00Z",
         end="2026-01-02T00:00:00Z", qc=None, required=1):
    return {
        "slot_id": slot_id,
        "system_id": system_id,
        "point_id": point_id,
        "parameter_id": parameter,
        "parameter_name": name,
        "required_unit": unit,
        "planned_window": {"starts_at": start, "ends_at": end},
        "required_method_profile_id": method,
        "required_sample_count": required,
        "required_qc_types": [] if qc is None else qc,
        "population_scope_ref": "population-zone-1",
        "risk_trigger_ref": None,
    }


def sample(sample_id="sample-1", slot_id="slot-1", system_id="sys-1",
           point_id="point-1", parameter="E_COLI", unit="CFU/100mL",
           method="ISO-9308-METHOD", collected="2026-01-01T10:00:00Z",
           received="2026-01-01T11:00:00Z", analyzed="2026-01-01T14:00:00Z",
           recorded="2026-01-01T15:00:00Z", result_state="NUMERIC_RESULT",
           result_value=0, chain="COMPLETE", quality="VALID",
           lab_status="UNVERIFIED"):
    return {
        "sample_id": sample_id,
        "slot_id": slot_id,
        "system_id": system_id,
        "point_id": point_id,
        "parameter_id": parameter,
        "unit": unit,
        "collected_at": collected,
        "received_at": received,
        "analyzed_at": analyzed,
        "recorded_at": recorded,
        "result_state": result_state,
        "result_value": result_value,
        "detection_limit": None,
        "reporting_limit": None,
        "measurement_uncertainty": None,
        "analytical_method_id": method,
        "analytical_method_sha256": "c" * 64,
        "laboratory_id": "lab-1",
        "laboratory_claim_status": lab_status,
        "chain_of_custody_status": chain,
        "sample_quality_state": quality,
        "evidence_digest_sha256": "d" * 64,
        "source_artifact_ref": "artifact-1",
    }


def qc(qc_id="qc-1", sample_id="sample-1", control="FIELD_BLANK", state="PASS"):
    return {
        "qc_id": qc_id,
        "associated_sample_id": sample_id,
        "control_type": control,
        "performed_at": "2026-01-01T13:00:00Z",
        "qc_state": state,
        "evidence_digest_sha256": "e" * 64,
        "notes": "synthetic",
    }


def evaluate(slots=None, samples=None, qcs=None, *, systems=None, points=None,
             cutoff=CUTOFF, period=None, plan=PLAN, jurisdiction=JURISDICTION):
    return evaluate_drinking_water_sampling_coverage(
        assessment_cutoff=cutoff,
        survey_or_assessment_period=PERIOD if period is None else period,
        sampling_plan_binding=plan,
        jurisdiction_rule_binding=jurisdiction,
        target_population={
            "population_id": "population-1",
            "description": "Synthetic demonstration population",
            "geography_ref": "zone-1",
            "population_basis": "HOUSEHOLD",
            "expected_population_count": 100,
            "representativeness_method_id": None,
        },
        water_systems=[system()] if systems is None else systems,
        sampling_points=[point()] if points is None else points,
        expected_sample_slots=[slot()] if slots is None else slots,
        samples=[sample()] if samples is None else samples,
        quality_control_records=[] if qcs is None else qcs,
    )


class DrinkingWaterSamplingCoverageTests(unittest.TestCase):
    def test_one_valid_sample_fills_only_its_declared_slot(self):
        result = evaluate()
        self.assertEqual(result["status"], "MEASURED_COVERAGE_ONLY")
        self.assertEqual(result["expected_sample_count"], 1)
        self.assertEqual(result["observed_sample_count"], 1)
        self.assertEqual(result["qualified_sample_count"], 1)
        self.assertEqual(result["observed_coverage_fraction"], 1.0)
        self.assertEqual(result["safety_disposition"], "NOT_EVALUATED")

    def test_missing_slot_is_uncovered_not_passing(self):
        result = evaluate(samples=[])
        self.assertEqual(result["missing_sample_count"], 1)
        self.assertEqual(result["observed_coverage_fraction"], 0.0)
        self.assertEqual(result["qualified_coverage_fraction"], 0.0)
        self.assertEqual(result["slots"][0]["slot_status"], "MISSING")
        self.assertEqual(result["safety_disposition"], "NOT_EVALUATED")

    def test_one_favourable_result_does_not_certify_other_point_or_parameter(self):
        slots = [
            slot("slot-1", point_id="point-1", parameter="E_COLI"),
            slot("slot-2", point_id="point-2", parameter="E_COLI"),
            slot("slot-3", point_id="point-1", parameter="TURBIDITY", name="Turbidity", unit="NTU"),
        ]
        result = evaluate(slots=slots, points=[point("point-1"), point("point-2")],
                          samples=[sample()])
        self.assertEqual(result["expected_slot_count"], 3)
        self.assertEqual(result["complete_slot_count"], 1)
        self.assertEqual(result["missing_sample_count"], 2)
        self.assertEqual(result["safety_disposition"], "NOT_EVALUATED")
        self.assertEqual(len(result["slots"]), 3)

    def test_wrong_point_blocks(self):
        row = sample(point_id="different-point")
        result = evaluate(samples=[row])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(any("point" in ref for ref in result["invalid_record_refs"]))

    def test_wrong_parameter_blocks(self):
        result = evaluate(samples=[sample(parameter="TURBIDITY")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_wrong_unit_blocks(self):
        result = evaluate(samples=[sample(unit="mg/L")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_wrong_method_profile_blocks(self):
        result = evaluate(samples=[sample(method="OTHER-METHOD")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_collection_outside_planned_window_blocks(self):
        result = evaluate(samples=[sample(collected="2026-01-02T01:00:00Z")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_future_recorded_sample_is_ignored_and_slot_stays_missing(self):
        row = sample(recorded="2026-01-04T00:00:00Z")
        result = evaluate(samples=[row])
        self.assertEqual(result["future_samples_ignored"], 1)
        self.assertEqual(result["observed_sample_count"], 0)
        self.assertEqual(result["missing_sample_count"], 1)

    def test_analysis_after_as_of_cutoff_blocks_historical_result(self):
        row = sample(analyzed="2026-01-03T01:00:00Z", recorded="2026-01-02T23:00:00Z")
        result = evaluate(samples=[row], cutoff=CUTOFF)
        self.assertEqual(result["status"], "BLOCKED")

    def test_sample_timestamp_order_blocks(self):
        row = sample(received="2026-01-01T09:00:00Z", collected="2026-01-01T10:00:00Z")
        result = evaluate(samples=[row])
        self.assertEqual(result["status"], "BLOCKED")

    def test_duplicate_sample_ids_block(self):
        result = evaluate(samples=[sample(), sample(sample_id="sample-1")])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["duplicate_sample_ids"], ["sample-1"])

    def test_unknown_slot_sample_blocks(self):
        result = evaluate(samples=[sample(slot_id="unknown-slot")])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["out_of_plan_sample_count"], 1)

    def test_duplicate_expected_slot_id_blocks(self):
        result = evaluate(slots=[slot("slot-1"), slot("slot-1", parameter="TURBIDITY")])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertEqual(result["duplicate_slot_ids"], ["slot-1"])

    def test_point_must_belong_to_declared_system(self):
        result = evaluate(points=[point(system_id="other-system")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_incomplete_chain_of_custody_is_unqualified_not_safe(self):
        result = evaluate(samples=[sample(chain="INCOMPLETE")])
        self.assertEqual(result["unqualified_sample_count"], 1)
        self.assertEqual(result["qualified_sample_count"], 0)
        self.assertEqual(result["slots"][0]["slot_status"], "UNQUALIFIED")
        self.assertEqual(result["safety_disposition"], "NOT_EVALUATED")

    def test_invalid_sample_quality_is_unqualified(self):
        result = evaluate(samples=[sample(quality="INVALID")])
        self.assertEqual(result["unqualified_sample_count"], 1)
        self.assertEqual(result["slots"][0]["slot_status"], "UNQUALIFIED")

    def test_qc_record_does_not_increase_sample_coverage(self):
        result = evaluate(qcs=[qc()])
        self.assertEqual(result["observed_sample_count"], 1)
        self.assertEqual(result["expected_sample_count"], 1)
        self.assertEqual(result["qc_summary"]["record_count"], 1)
        self.assertEqual(result["observed_coverage_fraction"], 1.0)

    def test_required_qc_absence_is_incomplete(self):
        result = evaluate(slots=[slot(qc=["FIELD_BLANK"])])
        self.assertEqual(result["slots"][0]["slot_status"], "QC_INCOMPLETE")
        self.assertEqual(result["qc_incomplete_slot_count"], 1)

    def test_required_qc_failure_is_not_pass(self):
        result = evaluate(slots=[slot(qc=["FIELD_BLANK"])], qcs=[qc(state="FAIL")])
        self.assertEqual(result["slots"][0]["slot_status"], "QC_FAILED")
        self.assertEqual(result["qc_failed_slot_count"], 1)

    def test_duplicate_qc_type_for_same_sample_blocks(self):
        result = evaluate(qcs=[qc(), qc(qc_id="qc-2")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_orphan_qc_record_blocks(self):
        result = evaluate(qcs=[qc(sample_id="missing-sample")])
        self.assertEqual(result["status"], "BLOCKED")
        self.assertTrue(result["qc_summary"]["orphan_record_ids"])

    def test_extra_samples_do_not_inflate_coverage(self):
        second = sample(sample_id="sample-2")
        result = evaluate(samples=[sample(), second])
        self.assertEqual(result["observed_sample_count"], 2)
        self.assertEqual(result["counted_sample_count"], 1)
        self.assertEqual(result["excess_sample_count"], 1)
        self.assertEqual(result["observed_coverage_fraction"], 1.0)

    def test_below_reporting_limit_state_is_preserved_without_limit_inference(self):
        row = sample(result_state="BELOW_REPORTING_LIMIT", result_value=None)
        result = evaluate(samples=[row])
        self.assertEqual(result["status"], "MEASURED_COVERAGE_ONLY")
        self.assertEqual(result["slots"][0]["results"][0]["result_state"], "BELOW_REPORTING_LIMIT")
        self.assertEqual(result["safety_disposition"], "NOT_EVALUATED")

    def test_non_finite_numeric_result_blocks(self):
        result = evaluate(samples=[sample(result_value=float("nan"))])
        self.assertEqual(result["status"], "BLOCKED")

    def test_result_state_requires_numeric_value(self):
        result = evaluate(samples=[sample(result_state="NUMERIC_RESULT", result_value="zero")])
        self.assertEqual(result["status"], "BLOCKED")

    def test_laboratory_declaration_is_reported_not_authenticated(self):
        result = evaluate(samples=[sample(lab_status="OWNER_DECLARED")])
        self.assertEqual(result["laboratory_claim_status_counts"]["OWNER_DECLARED"], 1)
        self.assertEqual(result["safety_disposition"], "NOT_EVALUATED")

    def test_wrong_profile_binding_blocks(self):
        result = evaluate(plan={"profile_id": "x", "profile_sha256": "z" * 64})
        self.assertEqual(result["status"], "BLOCKED")

    def test_duplicate_system_id_blocks(self):
        result = evaluate(systems=[system(), system()])
        self.assertEqual(result["status"], "BLOCKED")

    def test_required_sample_replicates_are_not_duplicated_by_qc(self):
        result = evaluate(slots=[slot(required=2)], samples=[sample()], qcs=[qc()])
        self.assertEqual(result["expected_sample_count"], 2)
        self.assertEqual(result["observed_sample_count"], 1)
        self.assertEqual(result["missing_sample_count"], 1)
        self.assertEqual(result["qc_summary"]["record_count"], 1)


    def test_extra_samples_do_not_inflate_qualified_coverage(self):
        rows=[sample(),sample(sample_id="sample-extra")]
        result=evaluate(samples=rows)
        self.assertEqual(result["counted_sample_count"],1)
        self.assertEqual(result["qualified_sample_count"],1)
        self.assertEqual(result["excess_sample_count"],1)
        self.assertEqual(result["qualified_coverage_fraction"],1.0)

    def test_qc_record_after_cutoff_does_not_complete_required_qc(self):
        row=qc()
        row["performed_at"]="2026-01-04T00:00:00Z"
        result=evaluate(slots=[slot(qc=["FIELD_BLANK"])],qcs=[row])
        self.assertEqual(result["qc_summary"]["record_count"],0)
        self.assertEqual(result["slots"][0]["slot_status"],"QC_INCOMPLETE")

    def test_qc_failure_on_non_required_control_is_preserved_but_not_required_gate(self):
        result=evaluate(qcs=[qc(control="TRIP_BLANK",state="FAIL")])
        self.assertEqual(result["qc_summary"]["fail_count"],1)
        self.assertEqual(result["slots"][0]["slot_status"],"COMPLETE")

    def test_unqualified_sample_is_preserved_in_slot_results(self):
        row=sample(chain="NOT_PROVIDED",quality="CONTESTED")
        result=evaluate(samples=[row])
        self.assertEqual(result["slots"][0]["results"][0]["sample_quality_state"],"CONTESTED")
        self.assertEqual(result["unqualified_sample_count"],1)
        self.assertEqual(result["qualified_sample_count"],0)

    def test_result_state_invalid_is_not_counted_as_qualified(self):
        result=evaluate(samples=[sample(result_state="INVALID",result_value=None)])
        self.assertEqual(result["qualified_sample_count"],0)
        self.assertEqual(result["unqualified_sample_count"],1)

    def test_laboratory_claim_is_not_authenticated_by_self_declaration(self):
        result=evaluate(samples=[sample(lab_status="OWNER_DECLARED")])
        self.assertEqual(result["laboratory_claim_status_counts"]["OWNER_DECLARED"],1)
        self.assertEqual(result["safety_disposition"],"NOT_EVALUATED")

    def test_required_replicates_are_explicit_planned_slots(self):
        slots=[slot("rep-1",required=1),slot("rep-2",required=1)]
        rows=[sample(slot_id="rep-1"),sample(sample_id="sample-2",slot_id="rep-2")]
        result=evaluate(slots=slots,samples=rows)
        self.assertEqual(result["expected_slot_count"],2)
        self.assertEqual(result["expected_sample_count"],2)
        self.assertEqual(result["complete_slot_count"],2)

    def test_method_digest_requires_hex_characters(self):
        row=sample()
        row["analytical_method_sha256"]="g"*64
        result=evaluate(samples=[row])
        self.assertEqual(result["status"],"BLOCKED")

    def test_evidence_digest_requires_hex_characters(self):
        row=sample()
        row["evidence_digest_sha256"]="z"*64
        result=evaluate(samples=[row])
        self.assertEqual(result["status"],"BLOCKED")

    def test_duplicate_sample_id_does_not_inflate_coverage(self):
        rows=[sample(),sample(sample_id="sample-1")]
        result=evaluate(samples=rows)
        self.assertEqual(result["status"],"BLOCKED")
        self.assertEqual(result["duplicate_sample_ids"],["sample-1"])


    def test_excess_samples_do_not_replace_an_unqualified_planned_sample(self):
        first=sample(sample_id="first",chain="INCOMPLETE")
        extra=sample(sample_id="extra",collected="2026-01-01T12:00:00Z")
        forward=evaluate(samples=[first,extra])
        reverse=evaluate(samples=[extra,first])
        self.assertEqual(forward["slots"][0]["counted_sample_ids"],["first"])
        self.assertEqual(reverse["slots"][0]["counted_sample_ids"],["first"])
        self.assertEqual(forward["slots"][0]["excess_sample_ids"],["extra"])
        self.assertEqual(reverse["slots"][0]["excess_sample_ids"],["extra"])
        self.assertEqual(forward["slots"][0]["slot_status"],"UNQUALIFIED")
        self.assertEqual(reverse["slots"][0]["slot_status"],"UNQUALIFIED")

    def test_required_replicate_count_counts_only_planned_number(self):
        rows=[
            sample(sample_id="rep-1",collected="2026-01-01T08:00:00Z"),
            sample(sample_id="rep-2",collected="2026-01-01T09:00:00Z"),
            sample(sample_id="extra",collected="2026-01-01T10:00:00Z"),
        ]
        result=evaluate(slots=[slot(required=2)],samples=rows)
        self.assertEqual(result["expected_sample_count"],2)
        self.assertEqual(result["counted_sample_count"],2)
        self.assertEqual(result["excess_sample_count"],1)
        self.assertEqual(result["observed_coverage_fraction"],1.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
