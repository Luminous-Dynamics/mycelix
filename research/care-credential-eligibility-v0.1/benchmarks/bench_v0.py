"""Deterministic oracle regression sweep; not a speed or SOTA comparison."""
import copy
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from care_eligibility import evaluate_credential

NOW = datetime(2026, 12, 17, 12, 0, tzinfo=timezone.utc)
POLICY = {"policy_id":"care-v0.1","requires_credential":True,"required_credential_types":["CPR"],
          "required_task_scope":"emergency_first_aid","jurisdiction":"ZA-GP",
          "trusted_issuers":["did:mycelix:issuer-1"],"trusted_verifiers":["did:mycelix:verifier-1"],
          "max_evidence_age_seconds":86400,"max_revocation_age_seconds":300}
CARE = {"action_hash":"record-1","holder_did":"did:mycelix:provider-1","verified":True}
CRED = {"credential_id":"vc-1","issuer_did":"did:mycelix:issuer-1","holder_did":"did:mycelix:provider-1",
        "credential_type":"CPR","task_scopes":["emergency_first_aid"],"jurisdictions":["ZA-GP"],
        "issued_at":"2026-12-17T11:00:00Z","expires_at":"2027-12-17T00:00:00Z",
        "verified_at":"2026-12-17T11:59:00Z","verifier_did":"did:mycelix:verifier-1",
        "evidence_digest":"sha256:proof","proof_verification":"VALID"}
MAPPING = {"care_record_action_hash":"record-1","holder_did":"did:mycelix:provider-1",
           "issuer_did":"did:mycelix:issuer-1","identity_credential_id":"vc-1",
           "binding_digest":"sha256:mapping","binding_proof_verified":True}
REV = {"credential_id":"vc-1","issuer_did":"did:mycelix:issuer-1","status":"ACTIVE",
       "checked_at":"2026-12-17T11:59:00Z","authority_mode":"issuer_signed_snapshot",
       "proof_verification":"VALID","revision":7,"snapshot_digest":"sha256:status"}


def mutate(name, c, m, r):
    if name == "credential_missing": return None, m, r
    if name == "mapping_missing": return c, None, r
    if name == "revocation_missing": return c, m, None
    if name == "signature_unknown": c["proof_verification"]="UNKNOWN"
    if name == "signature_invalid": c["proof_verification"]="INVALID"
    if name == "wrong_issuer": c["issuer_did"]="did:evil"
    if name == "wrong_holder": c["holder_did"]="did:evil"
    if name == "wrong_scope": c["task_scopes"]=["other"]
    if name == "wrong_jurisdiction": c["jurisdictions"]=["ZA-WC"]
    if name == "expired": c["expires_at"]="2026-12-17T11:00:00Z"
    if name == "mapping_unverified": m["binding_proof_verified"]=False
    if name == "mapping_id_mismatch": m["identity_credential_id"]="vc-other"
    if name == "revocation_not_found": r["status"]="NOT_FOUND"
    if name == "revocation_unknown": r["status"]="UNKNOWN"
    if name == "revocation_revoked": r["status"]="REVOKED"
    if name == "revocation_eventual": r["authority_mode"]="dht_eventual"
    if name == "revocation_stale": r["checked_at"]="2026-12-17T10:00:00Z"
    if name == "revocation_wrong_issuer": r["issuer_did"]="did:evil"
    if name == "revocation_proof_unknown": r["proof_verification"]="UNKNOWN"
    return c, m, r


def main(count=10000):
    names = ["credential_missing","mapping_missing","revocation_missing","signature_unknown",
             "signature_invalid","wrong_issuer","wrong_holder","wrong_scope","wrong_jurisdiction",
             "expired","mapping_unverified","mapping_id_mismatch","revocation_not_found",
             "revocation_unknown","revocation_revoked","revocation_eventual","revocation_stale",
             "revocation_wrong_issuer","revocation_proof_unknown"]
    histogram, failures = {}, []
    for i in range(count):
        name = names[i % len(names)]
        c, m, r = mutate(name, copy.deepcopy(CRED), copy.deepcopy(MAPPING), copy.deepcopy(REV))
        d = evaluate_credential(POLICY, CARE, c, m, r, NOW)
        histogram[d.disposition] = histogram.get(d.disposition, 0) + 1
        if d.disposition not in ("INELIGIBLE","INDETERMINATE"):
            failures.append({"case":i,"mutation":name,"disposition":d.disposition})
    positive = evaluate_credential(POLICY, CARE, CRED, MAPPING, REV, NOW)
    report = {"benchmark":"care-credential-eligibility-adversarial-sweep-v0.1",
              "cases":count,"mutation_families":len(names),"negative_control_accepted":
              histogram.get("ELIGIBLE",0)+histogram.get("NOT_REQUIRED",0),
              "negative_control_failures":failures,"negative_disposition_histogram":histogram,
              "positive_control_disposition":positive.disposition,
              "positive_control_passed":positive.disposition=="ELIGIBLE",
              "oracle_only":True,"cryptographic_verification_performed":False,
              "holochain_dht_currentness_performed":False,
              "production_effect_enforcement_performed":False}
    print(json.dumps(report,indent=2,sort_keys=True))
    return int(bool(failures) or not report["positive_control_passed"])


if __name__ == "__main__":
    raise SystemExit(main())
