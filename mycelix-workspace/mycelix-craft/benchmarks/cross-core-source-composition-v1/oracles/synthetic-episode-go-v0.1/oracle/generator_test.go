package oracle

import (
	"encoding/json"
	"testing"
)

func fixtures() ([]byte, []byte) {
	base := []byte(`{"schema_id":"mycelix.craft.synthetic-decision-episode.v0.1","fixture_id":"mini","source_universe":[{"source_id":"calibration-registry"},{"source_id":"utility-telemetry"}],"events":[{"event_id":"EV-003","event_time":"2026-11-28T08:03:00Z","source_id":"utility-telemetry","stream_id":"pump-pressure","epoch":"UT-A","offset":2,"parents":["EV-002"]},{"event_id":"EV-005","event_time":"2026-11-28T08:06:00Z","source_id":"authority-registry","stream_id":"permits","epoch":"AUTH-A","offset":1,"parents":[]},{"event_id":"EV-008","event_time":"2026-11-28T08:30:00Z","source_id":"laboratory-lims","stream_id":"lab-results","epoch":"LIMS-A","offset":2,"parents":["EV-007"]}],"object_relationships":[{"source":"CAL-4","target":"LB-17","qualifier":"calibrates"}],"dependencies":[{"component":"sensor","calibration_root":"CAL-4"},{"component":"lab","calibration_root":"CAL-4"}]}`)
	reg := []byte(`{"schema_id":"mycelix.craft.synthetic-scenario-mutations.v0.1","fixture_id":"mini","seed":20261128,"mutations":[{"id":"SYN-001","mutation":"identity","expected":{"status":"baseline"}},{"id":"SYN-002","mutation":"omit_source:calibration-registry","missingness":"MNAR","expected":{"coverage":"Indeterminate"}},{"id":"SYN-003","mutation":"append_late_event:EV-010","event":{"event_id":"EV-010","event_time":"2026-11-28T08:01:00Z","source_id":"utility-telemetry","stream_id":"pump-pressure","epoch":"UT-A","offset":3,"parents":["EV-002"]},"expected":{"frontier":"recompute"}},{"id":"SYN-004","mutation":"equal_time_without_parent","expected":{"causality":"incomparable"}},{"id":"SYN-005","mutation":"fork_offset:utility-telemetry/UT-A/2","expected":{"frontier":"Invalid"}},{"id":"SYN-006","mutation":"shared_calibration_root","expected":{"independence":"NotEvaluated"}},{"id":"SYN-007","mutation":"policy_no_review_for_rare_zone","selection_policy":{"propensity_for_rare_zone":0},"expected":{"off_policy":"NotEvaluated"}},{"id":"SYN-008","mutation":"unknown_outcome_then_same_scope_mutation","expected":{"mutation":"Rejected"}},{"id":"SYN-009","mutation":"drop_object_relationship:CAL-4/LB-17","expected":{"semantic":"Rejected"}},{"id":"SYN-010","mutation":"valid_signature_selective_event_omission","expected":{"coverage":"Indeterminate"}}]}`)
	return base, reg
}
func TestDeterministicGenerationAndOrdering(t *testing.T) {
	base, reg := fixtures()
	a, e := GenerateJSON(base, reg)
	if e != nil {
		t.Fatal(e)
	}
	b, e := GenerateJSON(base, reg)
	if e != nil {
		t.Fatal(e)
	}
	if string(a) != string(b) {
		t.Fatal("non-deterministic generation")
	}
	var out []Bundle
	if e = json.Unmarshal(a, &out); e != nil {
		t.Fatal(e)
	}
	if len(out) != 10 {
		t.Fatalf("got %d bundles", len(out))
	}
	for i := 1; i < len(out); i++ {
		if out[i-1].ScenarioID >= out[i].ScenarioID {
			t.Fatal("scenario ordering not canonical")
		}
	}
}
func TestMutationOperators(t *testing.T) {
	base, reg := fixtures()
	out, e := Generate(base, reg)
	if e != nil {
		t.Fatal(e)
	}
	byID := map[string]Bundle{}
	for _, b := range out {
		byID[b.ScenarioID] = b
	}
	if len(byID["SYN-002"].Episode["source_universe"].([]any)) != 1 {
		t.Fatal("source omission failed")
	}
	if len(byID["SYN-003"].Episode["events"].([]any)) != 4 {
		t.Fatal("late event append failed")
	}
	if len(byID["SYN-005"].Episode["events"].([]any)) != 4 {
		t.Fatal("fork event append failed")
	}
	if len(byID["SYN-009"].Episode["object_relationships"].([]any)) != 0 {
		t.Fatal("O2O removal failed")
	}
	if len(byID["SYN-010"].Episode["events"].([]any)) != 2 {
		t.Fatal("signed selective omission did not remove EV-008")
	}
	if byID["SYN-010"].Episode["source_feed_attestation"].(map[string]any)["signature_status"] != "fixture_valid" {
		t.Fatal("signed selective omission control absent")
	}
}
func TestDigestBindsRawInputs(t *testing.T) {
	base, reg := fixtures()
	a, e := Generate(base, reg)
	if e != nil {
		t.Fatal(e)
	}
	base = append(append([]byte(nil), base...), byte(' '))
	b, e := Generate(base, reg)
	if e != nil {
		t.Fatal(e)
	}
	if a[0].BaseFixtureDigest == b[0].BaseFixtureDigest {
		t.Fatal("raw base digest did not change")
	}
}
func TestUnknownAndDuplicateMutationFailClosed(t *testing.T) {
	base, _ := fixtures()
	unknown := []byte(`{"schema_id":"mycelix.craft.synthetic-scenario-mutations.v0.1","fixture_id":"mini","seed":1,"mutations":[{"id":"SYN-999","mutation":"unrecognized","expected":{}}]}`)
	if _, e := Generate(base, unknown); e == nil {
		t.Fatal("unknown mutation accepted")
	}
	dup := []byte(`{"schema_id":"mycelix.craft.synthetic-scenario-mutations.v0.1","fixture_id":"mini","seed":1,"mutations":[{"id":"SYN-001","mutation":"identity","expected":{}},{"id":"SYN-001","mutation":"identity","expected":{}}]}`)
	if _, e := Generate(base, dup); e == nil {
		t.Fatal("duplicate scenario ID accepted")
	}
}

func TestStrictJSONAndRegistryParsing(t *testing.T) {
	base, reg := fixtures()
	duplicateKey := []byte(`{"fixture_id":"one","fixture_id":"two"}`)
	if _, err := Generate(duplicateKey, reg); err == nil {
		t.Fatal("duplicate JSON object key accepted")
	}
	if _, err := Generate(base, append(reg, []byte(" }")...)); err == nil {
		t.Fatal("trailing registry JSON accepted")
	}
	unknown := []byte(`{"schema_id":"mycelix.craft.synthetic-scenario-mutations.v0.1","fixture_id":"mini","seed":1,"extra":"not-in-schema","mutations":[{"id":"SYN-001","mutation":"identity","expected":{}}]}`)
	if _, err := Generate(base, unknown); err == nil {
		t.Fatal("unknown registry field accepted")
	}
}
