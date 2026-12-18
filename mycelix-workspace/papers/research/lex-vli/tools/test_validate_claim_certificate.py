import unittest

from validate_claim_certificate import validate_certificate


def valid_certificate():
    return {
        "schema_version": "1.0.0",
        "claim_id": "claim-001",
        "claim_text": "The reviewed proposition applies on the stated legal date.",
        "claim_kind": "descriptive",
        "jurisdiction": "SADC",
        "legal_as_of": "2026-01-01",
        "known_as_of": "2026-01-02",
        "status": "supported",
        "reason_codes": [],
        "missing_prerequisites": [],
        "authority_refs": [{
            "authority_id": "authority-1",
            "authority_role": "treaty",
            "instrument_title": "Example Protocol",
            "version_id": "v1",
            "source_uri": "https://example.org/protocol",
            "exact_span": "Article 1(1)",
            "content_digest": "a" * 64,
            "valid_from": "2025-01-01",
            "valid_to": None,
            "review_status": "approved"
        }],
        "evidence_refs": [{
            "evidence_id": "evidence-1",
            "relation": "supports",
            "source_uri": "https://example.org/record",
            "exact_span": "paragraph 2",
            "content_digest": "b" * 64,
            "occurred_at": "2025-12-31T12:00:00+00:00",
            "recorded_at": "2026-01-01T12:00:00+00:00"
        }],
        "assumptions": [],
        "defeaters": [],
        "dependency_claim_ids": [],
        "completeness": {
            "scope": "the declared official instrument inventory",
            "inventory_status": "complete_within_scope",
            "known_gaps": [],
            "asserted_by": "reviewer-1",
            "asserted_at": "2026-01-01T12:00:00+00:00"
        },
        "review": {
            "reviewer_role": "legal_expert",
            "disposition": "approved",
            "rationale": "Reviewed for this fixture.",
            "reviewed_at": "2026-01-01T12:00:00+00:00",
            "conflict_declared": False,
            "dissent_refs": []
        }
    }


class ClaimCertificateTests(unittest.TestCase):
    def test_accepts_complete_supported_certificate(self):
        self.assertEqual(validate_certificate(valid_certificate()), [])

    def test_rejects_legal_date_after_knowledge_cutoff(self):
        cert = valid_certificate()
        cert["legal_as_of"] = "2026-01-03"
        self.assertTrue(any("legal_as_of" in e for e in validate_certificate(cert)))

    def test_rejects_unapproved_authority_for_supported_claim(self):
        cert = valid_certificate()
        cert["authority_refs"][0]["review_status"] = "candidate"
        self.assertTrue(any("every cited authority" in e for e in validate_certificate(cert)))

    def test_rejects_partial_inventory_for_supported_claim(self):
        cert = valid_certificate()
        cert["completeness"]["inventory_status"] = "partial"
        self.assertTrue(any("inventory must be complete" in e for e in validate_certificate(cert)))

    def test_rejects_evidence_recorded_after_knowledge_cutoff(self):
        cert = valid_certificate()
        cert["evidence_refs"][0]["recorded_at"] = "2026-01-03T00:00:00+00:00"
        self.assertTrue(any("recorded after known_as_of" in e for e in validate_certificate(cert)))

    def test_rejects_unreviewed_supported_claim(self):
        cert = valid_certificate()
        cert["review"]["disposition"] = "pending"
        self.assertTrue(any("reviewer disposition must be approved" in e for e in validate_certificate(cert)))

    def test_rejects_self_dependency(self):
        cert = valid_certificate()
        cert["dependency_claim_ids"] = [cert["claim_id"]]
        self.assertTrue(any("cannot depend on itself" in e for e in validate_certificate(cert)))


if __name__ == "__main__":
    unittest.main()
