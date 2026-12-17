import copy
import sys
import unittest
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from care_eligibility import evaluate_credential, evaluate_consent, combine, effect_action

NOW = datetime(2026, 12, 17, 12, 0, tzinfo=timezone.utc)
_UNSET = object()
POLICY = {"requires_credential": True, "consent_required": True,
          "required_credential_types": ["CPR"], "required_task_scope": "first_aid",
          "jurisdiction": "ZA-GP", "trusted_issuers": ["did:issuer"],
          "trusted_verifiers": ["did:verifier"], "max_evidence_age_seconds": 86400,
          "max_revocation_age_seconds": 300, "max_consent_age_seconds": 300}
CARE = {"action_hash": "care-record-1", "holder_did": "did:holder", "verified": True}
CRED = {"credential_id": "vc-1", "issuer_did": "did:issuer", "holder_did": "did:holder",
        "credential_type": "CPR", "task_scopes": ["first_aid"], "jurisdictions": ["ZA-GP"],
        "issued_at": "2020-01-01T00:00:00Z", "expires_at": "2027-01-01T00:00:00Z",
        "verified_at": "2026-12-17T11:59:00Z", "verifier_did": "did:verifier",
        "evidence_digest": "sha256:proof", "proof_verification": "VALID"}
MAPPING = {"care_record_action_hash": "care-record-1", "holder_did": "did:holder",
           "issuer_did": "did:issuer", "identity_credential_id": "vc-1",
           "binding_digest": "sha256:binding", "binding_proof_verified": True}
REV = {"credential_id": "vc-1", "issuer_did": "did:issuer", "status": "ACTIVE",
       "checked_at": "2026-12-17T11:59:00Z", "authority_mode": "issuer_signed_snapshot",
       "proof_verification": "VALID", "revision": 7, "snapshot_digest": "sha256:status"}
REQUEST = {"subject_did": "did:resident", "provider_did": "did:holder",
           "resource_id": "care-plan", "purpose": "care", "data_class": "summary"}
CONSENT = {"subject_did": "did:resident", "grantee_did": "did:holder",
           "resource_id": "care-plan", "purpose": "care", "data_class": "summary",
           "status": "ACTIVE", "valid_from": "2026-12-17T00:00:00Z",
           "expires_at": "2026-12-18T00:00:00Z", "checked_at": "2026-12-17T11:59:00Z",
           "authority_mode": "subject_signed_current_snapshot", "proof_verification": "VALID",
           "currentness_proof_verification": "VALID", "consent_digest": "sha256:consent"}


def evaluate(c=_UNSET, m=_UNSET, r=_UNSET, p=_UNSET):
    return evaluate_credential(
        copy.deepcopy(POLICY if p is _UNSET else p),
        copy.deepcopy(CARE),
        copy.deepcopy(CRED if c is _UNSET else c),
        copy.deepcopy(MAPPING if m is _UNSET else m),
        copy.deepcopy(REV if r is _UNSET else r),
        NOW,
    )


class ContractTests(unittest.TestCase):
    def test_positive_control(self):
        self.assertEqual(evaluate().disposition, "ELIGIBLE")

    def test_legacy_verified_boolean_is_not_sufficient(self):
        cred = copy.deepcopy(CRED); cred["proof_verification"] = "UNKNOWN"
        self.assertEqual(evaluate(c=cred).disposition, "INDETERMINATE")

    def test_missing_revocation_is_unknown(self):
        self.assertEqual(evaluate(r=None).disposition, "INDETERMINATE")

    def test_not_found_is_not_active(self):
        status = copy.deepcopy(REV); status["status"] = "NOT_FOUND"
        self.assertEqual(evaluate(r=status).disposition, "INDETERMINATE")

    def test_eventual_dht_is_not_authoritative(self):
        status = copy.deepcopy(REV); status["authority_mode"] = "dht_eventual"
        self.assertEqual(evaluate(r=status).disposition, "INDETERMINATE")

    def test_stale_status_holds(self):
        status = copy.deepcopy(REV); status["checked_at"] = "2026-12-17T10:00:00Z"
        self.assertEqual(evaluate(r=status).disposition, "INDETERMINATE")

    def test_revoked_blocks(self):
        status = copy.deepcopy(REV); status["status"] = "REVOKED"
        self.assertEqual(evaluate(r=status).disposition, "INELIGIBLE")

    def test_mapping_collision_blocks(self):
        mapping = copy.deepcopy(MAPPING); mapping["identity_credential_id"] = "other-vc"
        self.assertEqual(evaluate(m=mapping).disposition, "INELIGIBLE")

    def test_scope_mismatch_blocks(self):
        cred = copy.deepcopy(CRED); cred["task_scopes"] = ["companionship"]
        self.assertEqual(evaluate(c=cred).disposition, "INELIGIBLE")

    def test_expired_credential_blocks(self):
        cred = copy.deepcopy(CRED); cred["expires_at"] = "2026-12-17T11:00:00Z"
        self.assertEqual(evaluate(c=cred).disposition, "INELIGIBLE")

    def test_no_credential_required(self):
        p = copy.deepcopy(POLICY); p["requires_credential"] = False
        self.assertEqual(evaluate(p=p).disposition, "NOT_REQUIRED")

    def test_consent_missing_holds(self):
        self.assertEqual(evaluate_consent(POLICY, REQUEST, None, NOW).disposition, "INDETERMINATE")

    def test_consent_revoked_blocks(self):
        consent = copy.deepcopy(CONSENT); consent["status"] = "REVOKED"
        self.assertEqual(evaluate_consent(POLICY, REQUEST, consent, NOW).disposition, "INELIGIBLE")

    def test_consent_exact_scope_passes(self):
        self.assertEqual(evaluate_consent(POLICY, REQUEST, CONSENT, NOW).disposition, "ELIGIBLE")

    def test_credential_does_not_substitute_for_consent(self):
        combined = combine(evaluate(), evaluate_consent(POLICY, REQUEST, None, NOW))
        self.assertEqual(effect_action(combined), "HOLD")


if __name__ == "__main__":
    unittest.main(verbosity=2)
