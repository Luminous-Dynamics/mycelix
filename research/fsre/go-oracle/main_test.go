package main

import (
	"crypto/sha256"
	"encoding/hex"
	"encoding/json"
	"os"
	"strings"
	"testing"
)

func loadFixture(t *testing.T) Fixture {
	t.Helper()
	f, err := os.Open("../trajectory-floor-binding-fixtures-v0.1.json")
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	dec := json.NewDecoder(f)
	dec.UseNumber()
	var fixture Fixture
	if err := dec.Decode(&fixture); err != nil {
		t.Fatal(err)
	}
	return fixture
}

func TestFrozenTwentyCases(t *testing.T) {
	fixture := loadFixture(t)
	if len(fixture.Cases) != 21 {
		t.Fatalf("expected 21 cases, got %d", len(fixture.Cases))
	}
	for _, c := range fixture.Cases {
		out := evaluateCase(c)
		if out.Disposition != c.Expected.Disposition {
			t.Errorf("%s: %s != %s", c.CaseID, out.Disposition, c.Expected.Disposition)
		}
	}
}

func TestNoOutputClaimsDeliveryOrNeedResolution(t *testing.T) {
	for _, out := range outputsForFixture(t) {
		if out.ServiceDeliveryEstablished || out.UnderlyingNeedResolved {
			t.Errorf("%s inflated claim", out.CaseID)
		}
	}
}

func TestUnknownIntervalDoesNotPass(t *testing.T) {
	out := outputsForFixture(t)[3]
	if out.Disposition != unknown {
		t.Fatalf("got %s", out.Disposition)
	}
}

func TestAcceptedHandoffCannotOffsetFloorBreach(t *testing.T) {
	out := outputsForFixture(t)[14]
	if !out.TransferAccepted || out.Disposition != floorBreached {
		t.Fatalf("unexpected output: %+v", out)
	}
}

func TestForecastAndObservedRemainDistinct(t *testing.T) {
	out := outputsForFixture(t)
	if out[10].Disposition != unknown || out[11].Disposition != observedOnly {
		t.Fatalf("forecast/observed promotion: %s / %s", out[10].Disposition, out[11].Disposition)
	}
}

func TestFullRecoveryTimestampMustRemainInsideInterval(t *testing.T) {
	fixture := loadFixture(t)
	c := fixture.Cases[1]
	c.TrajectoryReport = strings.Replace(c.TrajectoryReport, "full_recovery_at_seconds=70", "full_recovery_at_seconds=101", 1)
	c.TrajectoryReport = strings.Replace(c.TrajectoryReport, "time_to_full_recovery_seconds=50", "time_to_full_recovery_seconds=81", 1)
	sum := sha256.Sum256([]byte(c.TrajectoryReport))
	c.Binding["trajectory_report_digest"] = "sha256:" + hex.EncodeToString(sum[:])
	out := evaluateCase(c)
	if out.Disposition != invalid || out.ReasonCodes[0] != "FULL_RECOVERY_OUTSIDE_DECLARED_INTERVAL_OR_BEFORE_SAFE_RECOVERY" {
		t.Fatalf("unexpected output: %+v", out)
	}
}

func TestFullRecoveryDurationMustMatchTimestamp(t *testing.T) {
	fixture := loadFixture(t)
	c := fixture.Cases[1]
	c.TrajectoryReport = strings.Replace(c.TrajectoryReport, "time_to_full_recovery_seconds=50", "time_to_full_recovery_seconds=49", 1)
	sum := sha256.Sum256([]byte(c.TrajectoryReport))
	c.Binding["trajectory_report_digest"] = "sha256:" + hex.EncodeToString(sum[:])
	out := evaluateCase(c)
	if out.Disposition != invalid || out.ReasonCodes[0] != "FULL_RECOVERY_FIELDS_INCONSISTENT" {
		t.Fatalf("unexpected output: %+v", out)
	}
}

func TestSourceFrontierAfterCutoffFailsClosed(t *testing.T) {
	out := outputsForFixture(t)[20]
	if out.Disposition != invalid || len(out.ReasonCodes) != 1 || out.ReasonCodes[0] != "SOURCE_FRONTIER_AFTER_DECISION_CUTOFF" {
		t.Fatalf("unexpected source frontier result: %+v", out)
	}
}

func outputsForFixture(t *testing.T) []Output {
	t.Helper()
	fixture := loadFixture(t)
	out := make([]Output, 0, len(fixture.Cases))
	for _, c := range fixture.Cases {
		out = append(out, evaluateCase(c))
	}
	return out
}
