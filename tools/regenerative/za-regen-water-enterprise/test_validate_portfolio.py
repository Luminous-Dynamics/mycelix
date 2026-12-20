import unittest

from validate_portfolio import validate_portfolio


class PortfolioValidationTests(unittest.TestCase):
    def valid(self):
        return {
            "evidence_scope": "synthetic_only",
            "score_policy": "no_aggregate_scalar_score",
            "scenario_count": 1,
            "scenarios": [{
                "scenario_id": "P001",
                "expected_disposition": "BLOCKED",
                "expected_outcome_vector": {"water_service": "unknown"},
                "hard_guardrails": ["service floor"],
                "evidence_to_change_disposition": ["independent measurement"],
            }],
        }

    def test_valid_portfolio(self):
        self.assertEqual(validate_portfolio(self.valid()), [])

    def test_duplicate_scenario_ids_rejected(self):
        data = self.valid()
        data["scenarios"].append(dict(data["scenarios"][0]))
        data["scenario_count"] = 2
        self.assertTrue(any("unique" in x for x in validate_portfolio(data)))

    def test_aggregate_score_rejected(self):
        data = self.valid()
        data["scenarios"][0]["weighted_score"] = 0.9
        self.assertTrue(any("aggregate score" in x for x in validate_portfolio(data)))

    def test_missing_guardrail_rejected(self):
        data = self.valid()
        data["scenarios"][0]["hard_guardrails"] = []
        self.assertTrue(any("hard_guardrails" in x for x in validate_portfolio(data)))

    def test_non_synthetic_scope_rejected(self):
        data = self.valid()
        data["evidence_scope"] = "field"
        self.assertTrue(any("synthetic_only" in x for x in validate_portfolio(data)))


if __name__ == "__main__":
    unittest.main()
