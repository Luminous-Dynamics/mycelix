package main

import (
	"encoding/json"
	"testing"
)

func TestFrozenPublicFixture(t *testing.T) {
	b, err := readFixture("../service-substitutability-fixtures-v0.1.json.gz")
	if err != nil {
		t.Fatal(err)
	}
	var f Fixture
	if err = json.Unmarshal(b, &f); err != nil {
		t.Fatal(err)
	}
	reports, err := verify(f)
	if err != nil {
		t.Fatal(err)
	}
	if len(reports) != 20 {
		t.Fatalf("expected 20 cases, got %d", len(reports))
	}
}

func TestNoDeclaredCommonDomainIsNotPhysicalIndependence(t *testing.T) {
	b, err := readFixture("../service-substitutability-fixtures-v0.1.json.gz")
	if err != nil {
		t.Fatal(err)
	}
	var f Fixture
	if err = json.Unmarshal(b, &f); err != nil {
		t.Fatal(err)
	}
	r, err := verify(f)
	if err != nil {
		t.Fatal(err)
	}
	if r[0].Disposition != qualifiedStandby {
		t.Fatalf("unexpected disposition: %s", r[0].Disposition)
	}
	if r[0].ServiceDeliveryEstablished || r[0].UnderlyingNeedResolved {
		t.Fatal("composition result overclaimed delivery or need resolution")
	}
}

func loadPublicFixture(t *testing.T) Fixture {
	t.Helper()
	b, err := readFixture("../service-substitutability-fixtures-v0.1.json.gz")
	if err != nil {
		t.Fatal(err)
	}
	var f Fixture
	if err = json.Unmarshal(b, &f); err != nil {
		t.Fatal(err)
	}
	return f
}

func TestUnknownDependencyNeverPasses(t *testing.T) {
	f := loadPublicFixture(t)
	f.Cases[0].Candidate.Dependency.Disposition = "UNKNOWN_DEPENDENCY"
	got := evaluate(f.Cases[0])
	if got.Disposition != unknown {
		t.Fatalf("UNKNOWN dependency promoted: %s", got.Disposition)
	}
}

func TestPendingHandoffRetainsCurrentOwner(t *testing.T) {
	f := loadPublicFixture(t)
	f.Cases[0].Candidate.Handoff.State = "PENDING"
	got := evaluate(f.Cases[0])
	if got.Disposition != qualifiedStandby || got.OwnerAfter != f.Cases[0].Candidate.Handoff.CurrentOwner || got.Accepted {
		t.Fatalf("pending transfer changed ownership: %+v", got)
	}
}

func TestSharedResourceCannotBeCountedTwice(t *testing.T) {
	f := loadPublicFixture(t)
	f.Cases[0].Candidate.Allocation.Status = "DOUBLE_ALLOCATED"
	got := evaluate(f.Cases[0])
	if got.Disposition != unavailable {
		t.Fatalf("double allocation passed: %+v", got)
	}
}

func TestWrongRecipientCannotAcceptHandoff(t *testing.T) {
	f := loadPublicFixture(t)
	f.Cases[0].Candidate.Handoff.State = "ACCEPTED"
	wrong := "not-the-intended-recipient"
	acceptedAt := int64(150)
	f.Cases[0].Candidate.Handoff.AcceptedBy = &wrong
	f.Cases[0].Candidate.Handoff.AcceptedAt = &acceptedAt
	got := evaluate(f.Cases[0])
	if got.Disposition != invalid {
		t.Fatalf("wrong recipient accepted: %+v", got)
	}
}

func TestResidualObligationsCannotBeDropped(t *testing.T) {
	f := loadPublicFixture(t)
	h := &f.Cases[0].Candidate.Handoff
	h.State = "ACCEPTED"
	acceptedAt := int64(150)
	h.AcceptedBy = &h.IntendedRecipient
	h.AcceptedAt = &acceptedAt
	h.ResidualBefore = []string{"repair-A"}
	h.ResidualAfter = []string{}
	got := evaluate(f.Cases[0])
	if got.Disposition != invalid {
		t.Fatalf("residual loss passed: %+v", got)
	}
}

func TestStrictDecoderRejectsUnknownTopLevelField(t *testing.T) {
	_, err := decodeFixture([]byte(`{"profile_version":"0.1","fixture_status":"SYNTHETIC_PUBLIC_DEVELOPMENT_ONLY","claim_ceiling":"x","cases":[],"unreviewed_override":true}`))
	if err == nil {
		t.Fatal("unknown top-level field was accepted")
	}
}

func TestStrictDecoderRejectsUnknownNestedField(t *testing.T) {
	f := loadPublicFixture(t)
	b, err := json.Marshal(f)
	if err != nil {
		t.Fatal(err)
	}
	var payload map[string]any
	if err = json.Unmarshal(b, &payload); err != nil {
		t.Fatal(err)
	}
	cases := payload["cases"].([]any)
	case0 := cases[0].(map[string]any)
	candidate := case0["candidate"].(map[string]any)
	capacity := candidate["capacity"].(map[string]any)
	capacity["operator_assertion_bypasses_evidence"] = true
	mutated, err := json.Marshal(payload)
	if err != nil {
		t.Fatal(err)
	}
	if _, err = decodeFixture(mutated); err == nil {
		t.Fatal("unknown nested field was accepted")
	}
}

func TestMalformedResidualComponentTypeIsRejectedByDecoder(t *testing.T) {
	f := loadPublicFixture(t)
	b, err := json.Marshal(f)
	if err != nil {
		t.Fatal(err)
	}
	var payload map[string]any
	if err = json.Unmarshal(b, &payload); err != nil {
		t.Fatal(err)
	}
	cases := payload["cases"].([]any)
	case0 := cases[0].(map[string]any)
	candidate := case0["candidate"].(map[string]any)
	handoff := candidate["handoff"].(map[string]any)
	handoff["state"] = "ACCEPTED"
	handoff["accepted_by"] = handoff["intended_recipient"]
	handoff["accepted_at"] = float64(150)
	handoff["residual_components_before"] = []any{42}
	handoff["residual_components_after"] = []any{"repair-A"}
	mutated, err := json.Marshal(payload)
	if err != nil {
		t.Fatal(err)
	}
	if _, err = decodeFixture(mutated); err == nil {
		t.Fatal("non-string residual component was accepted")
	}
}

func TestAcceptedHandoffIsSeparateFromUnknownSubstitutability(t *testing.T) {
	f := loadPublicFixture(t)
	c := &f.Cases[0]
	h := &c.Candidate.Handoff
	h.State = "ACCEPTED"
	acceptedAt := int64(150)
	h.AcceptedBy = &h.IntendedRecipient
	h.AcceptedAt = &acceptedAt
	h.ResidualBefore = []string{"repair-A"}
	h.ResidualAfter = []string{"repair-A"}
	c.Candidate.Dependency.Disposition = "UNKNOWN_DEPENDENCY"
	got := evaluate(*c)
	if got.Disposition != unknown || !got.Accepted || got.OwnerAfter != h.IntendedRecipient {
		t.Fatalf("handoff fact was conflated with service substitutability: %+v", got)
	}
}

func TestAcceptedHandoffDoesNotOverrideSharedDependency(t *testing.T) {
	f := loadPublicFixture(t)
	c := &f.Cases[0]
	h := &c.Candidate.Handoff
	h.State = "ACCEPTED"
	acceptedAt := int64(150)
	h.AcceptedBy = &h.IntendedRecipient
	h.AcceptedAt = &acceptedAt
	h.ResidualBefore = []string{}
	h.ResidualAfter = []string{}
	c.Candidate.Dependency.Disposition = "SHARED_DEPENDENCY"
	got := evaluate(*c)
	if got.Disposition != unavailable || !got.Accepted || got.OwnerAfter != h.IntendedRecipient {
		t.Fatalf("accepted transfer incorrectly made shared dependency credible: %+v", got)
	}
}

func TestInvalidScopeDoesNotProjectAcceptedHandoff(t *testing.T) {
	f := loadPublicFixture(t)
	c := &f.Cases[0]
	h := &c.Candidate.Handoff
	h.State = "ACCEPTED"
	acceptedAt := int64(150)
	h.AcceptedBy = &h.IntendedRecipient
	h.AcceptedAt = &acceptedAt
	h.ResidualBefore = []string{}
	h.ResidualAfter = []string{}
	c.Candidate.Capacity.CohortID = "wrong-cohort"
	got := evaluate(*c)
	if got.Disposition != invalid || got.Accepted || got.OwnerAfter != h.CurrentOwner {
		t.Fatalf("invalid scope projected owner transition: %+v", got)
	}
}

func TestSingleJSONValueRequired(t *testing.T) {
	f := loadPublicFixture(t)
	b, err := json.Marshal(f)
	if err != nil {
		t.Fatal(err)
	}
	b = append(b, []byte(` {"profile_version":"0.1"}`)...)
	if _, err = decodeFixture(b); err == nil {
		t.Fatal("trailing JSON value was accepted")
	}
}
