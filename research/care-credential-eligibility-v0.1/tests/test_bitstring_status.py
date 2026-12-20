import sys
import unittest
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from bitstring_status import (
    validate_status_entry_pointer, find_duplicate_status_indexes,
    evaluate_bitstring_status,
)

NOW = datetime(2026, 12, 17, 12, 0, tzinfo=timezone.utc)
ENTRY = {"type":"BitstringStatusListEntry", "statusPurpose":"revocation",
         "statusListIndex":"83241",
         "statusListCredential":"https://issuer.example/status/list/2026-12"}
STATUS_LIST = {
    "id":"https://issuer.example/status/list/2026-12",
    "type":["VerifiableCredential","BitstringStatusListCredential"],
    "issuer":"did:mycelix:status-authority",
    "validFrom":"2026-12-17T11:59:00Z", "validUntil":"2026-12-17T12:05:00Z",
    "credentialSubject":{"type":"BitstringStatusList","statusPurpose":"revocation",
                         "encodedList":"uH4sIA-status-list-fixture"},
    "proof_verification":"VALID", "snapshot_digest":"sha256:status-list-v1"
}


def evaluate(entry=None, listing=None, bit=0, age=300):
    active_entry = ENTRY if entry is None else entry
    return evaluate_bitstring_status(
        entry=active_entry,
        status_list=STATUS_LIST if listing is None else listing,
        retrieved_from=active_entry.get("statusListCredential"),
        trusted_status_list_issuers={"did:mycelix:status-authority"},
        decoded_status_bit=bit, now=NOW, max_status_list_age_seconds=age)


class BitstringStatusTests(unittest.TestCase):
    def test_valid_pointer(self):
        self.assertEqual(validate_status_entry_pointer(ENTRY).disposition, "ELIGIBLE")

    def test_missing_list_uri_is_indeterminate(self):
        entry=dict(ENTRY); entry["statusListCredential"]=None
        self.assertEqual(validate_status_entry_pointer(entry).disposition, "INDETERMINATE")

    def test_missing_index_is_invalid(self):
        entry=dict(ENTRY); entry["statusListIndex"]=None
        self.assertEqual(validate_status_entry_pointer(entry).disposition, "INELIGIBLE")

    def test_multi_bit_status_size_is_held_by_this_profile(self):
        entry=dict(ENTRY); entry["statusSize"]=2
        self.assertEqual(validate_status_entry_pointer(entry).disposition, "INDETERMINATE")

    def test_boolean_status_bit_is_not_an_integer_evidence(self):
        self.assertEqual(evaluate(bit=True).disposition, "INDETERMINATE")

    def test_duplicate_index_on_same_list_is_detected(self):
        self.assertEqual(len(find_duplicate_status_indexes([ENTRY,dict(ENTRY)])),1)

    def test_same_index_on_distinct_lists_is_not_a_collision(self):
        other=dict(ENTRY); other["statusListCredential"]="https://other.example/status/1"
        self.assertEqual(find_duplicate_status_indexes([ENTRY,other]),[])

    def test_integer_equivalent_index_strings_collide(self):
        other=dict(ENTRY); other["statusListIndex"]="00083241"
        self.assertEqual(len(find_duplicate_status_indexes([ENTRY,other])),1)

    def test_distinct_status_purpose_is_a_distinct_slot(self):
        other=dict(ENTRY); other["statusPurpose"]="suspension"
        self.assertEqual(find_duplicate_status_indexes([ENTRY,other]),[])

    def test_current_signed_unset_bit_is_eligible(self):
        self.assertEqual(evaluate().disposition,"ELIGIBLE")

    def test_set_revocation_bit_is_ineligible(self):
        self.assertEqual(evaluate(bit=1).disposition,"INELIGIBLE")

    def test_dereference_url_must_match_entry_pointer(self):
        result=evaluate_bitstring_status(entry=ENTRY,status_list=STATUS_LIST,
            retrieved_from="https://wrong.example/list",
            trusted_status_list_issuers={"did:mycelix:status-authority"},
            decoded_status_bit=0,now=NOW)
        self.assertEqual(result.disposition,"INDETERMINATE")

    def test_optional_status_list_vc_id_is_not_required(self):
        listing=dict(STATUS_LIST); listing.pop("id")
        self.assertEqual(evaluate(listing=listing).disposition,"ELIGIBLE")

    def test_status_list_issuer_is_separately_trusted(self):
        self.assertEqual(evaluate().disposition,"ELIGIBLE")
        listing=dict(STATUS_LIST); listing["issuer"]="did:untrusted"
        self.assertEqual(evaluate(listing=listing).disposition,"INELIGIBLE")

    def test_stale_status_list_holds(self):
        listing=dict(STATUS_LIST); listing["validFrom"]="2026-12-17T11:00:00Z"
        self.assertEqual(evaluate(listing=listing).disposition,"INDETERMINATE")

    def test_expired_status_list_holds(self):
        listing=dict(STATUS_LIST); listing["validUntil"]="2026-12-17T11:59:00Z"
        self.assertEqual(evaluate(listing=listing).disposition,"INDETERMINATE")

    def test_unverified_status_list_holds(self):
        listing=dict(STATUS_LIST); listing["proof_verification"]="UNKNOWN"
        self.assertEqual(evaluate(listing=listing).disposition,"INDETERMINATE")

    def test_missing_subject_encoded_list_holds(self):
        listing=dict(STATUS_LIST); listing["credentialSubject"]=dict(STATUS_LIST["credentialSubject"])
        listing["credentialSubject"].pop("encodedList")
        self.assertEqual(evaluate(listing=listing).disposition,"INDETERMINATE")

    def test_root_encoded_list_does_not_substitute_for_subject_encoded_list(self):
        listing=dict(STATUS_LIST); listing["credentialSubject"]=dict(STATUS_LIST["credentialSubject"])
        listing["credentialSubject"].pop("encodedList")
        listing["encodedList"]="uH4sIA-wrong-location"
        self.assertEqual(evaluate(listing=listing).disposition,"INDETERMINATE")

    def test_status_purpose_string_is_valid(self):
        listing=dict(STATUS_LIST); listing["credentialSubject"]=dict(STATUS_LIST["credentialSubject"])
        listing["credentialSubject"]["statusPurpose"]="revocation"
        self.assertEqual(evaluate(listing=listing).disposition,"ELIGIBLE")

    def test_status_purpose_array_is_valid(self):
        listing=dict(STATUS_LIST); listing["credentialSubject"]=dict(STATUS_LIST["credentialSubject"])
        listing["credentialSubject"]["statusPurpose"]=["revocation","suspension"]
        self.assertEqual(evaluate(listing=listing).disposition,"ELIGIBLE")

    def test_custom_w3c_status_purpose_holds_as_unsupported(self):
        entry = dict(ENTRY)
        entry["statusPurpose"] = "custom-care-purpose"
        listing = dict(STATUS_LIST)
        listing["credentialSubject"] = dict(STATUS_LIST["credentialSubject"])
        listing["credentialSubject"]["statusPurpose"] = ["custom-care-purpose"]
        decision = evaluate(entry=entry, listing=listing)
        self.assertEqual(decision.disposition, "INDETERMINATE")
        self.assertIn("status_purpose_not_supported_by_care_profile", decision.reasons)

    def test_current_mycelix_placeholder_is_not_acceptable(self):
        placeholder=dict(ENTRY,statusListIndex="0",statusListCredential=None)
        self.assertEqual(validate_status_entry_pointer(placeholder).disposition,"INDETERMINATE")


if __name__ == "__main__":
    unittest.main(verbosity=2)
