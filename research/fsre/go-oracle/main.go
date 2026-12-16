package main

import (
	"crypto/sha256"
	"encoding/hex"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"math"
	"os"
	"regexp"
	"sort"
	"strconv"
	"strings"
)

const (
	profileVersion = "0.1.0"
	schemaID       = "luminous.fsre.trajectory-floor-binding"
	standby        = "QUALIFIED_STANDBY_OPTION_WITHIN_DECLARED_SCOPE"
	accepted       = "QUALIFIED_ACCEPTED_HANDOFF_OPTION_WITHIN_DECLARED_SCOPE"
	unknownSub     = "UNKNOWN"
	unavailableSub = "UNAVAILABLE_FOR_SCENARIO"
	invalidSub     = "INVALID_INPUT"
	passSimulation = "PROSPECTIVE_SUBSTITUTE_FLOOR_MET_WITHIN_MODEL_SCOPE"
	passHandoff    = "PROSPECTIVE_ACCEPTED_HANDOFF_FLOOR_MET_WITHIN_MODEL_SCOPE"
	observedOnly   = "OBSERVED_HISTORY_FLOOR_MET_ONLY"
	floorBreached  = "SERVICE_FLOOR_BREACHED"
	unknown        = "UNKNOWN"
	unavailable    = "SUBSTITUTE_UNAVAILABLE_FOR_SCENARIO"
	invalid        = "INVALID_INPUT"
)

var digestPattern = regexp.MustCompile("^sha256:[0-9a-f]{64}$")

var reportKeys = []string{
	"report_schema", "service_id", "horizon_seconds", "known_seconds", "unknown_seconds",
	"full_service_seconds", "safe_degraded_seconds", "below_minimum_service_seconds",
	"quality_noncompliant_seconds", "unsafe_service_seconds", "longest_unsafe_episode_seconds",
	"service_deficit_fraction_seconds", "first_known_breach_at_seconds", "recovery_status",
	"safe_recovery_at_seconds", "time_to_safe_recovery_seconds", "full_recovery_at_seconds",
	"time_to_full_recovery_seconds",
}

var manifestKeys = []string{
	"service_id", "cohort_id", "scenario_id", "scenario_digest", "interval_id",
	"interval_start_seconds", "interval_end_seconds", "time_basis_id", "source_manifest_digest",
}

var bindingKeys = []string{
	"schema_id", "schema_version", "service_id", "cohort_id", "scenario_id", "scenario_digest",
	"interval_id", "interval_start_seconds", "interval_end_seconds", "time_basis_id",
	"safe_service_floor_ref", "minimum_safe_service_fraction", "quality_policy_ref", "quality_required",
	"trajectory_kind", "model_owner", "model_ref", "model_version", "model_domain_disposition",
	"trajectory_report_ref", "trajectory_report_digest", "source_manifest_digest",
	"model_domain_evidence_ref", "decision_cutoff_seconds", "source_frontier_max_available_at_seconds", "future_information_used",
}

type Fixture struct {
	ProfileVersion string `json:"profile_version"`
	FixtureStatus  string `json:"fixture_status"`
	ClaimCeiling   string `json:"claim_ceiling"`
	Cases          []Case `json:"cases"`
}

type Case struct {
	CaseID           string         `json:"case_id"`
	Manifest         map[string]any `json:"manifest"`
	Binding          map[string]any `json:"binding"`
	Substitutability map[string]any `json:"substitutability"`
	TrajectoryReport string         `json:"trajectory_report"`
	Expected         Expected       `json:"expected"`
}

type Expected struct {
	Disposition string   `json:"disposition"`
	ReasonCodes []string `json:"reason_codes"`
}

type Output struct {
	CaseID                     string   `json:"case_id"`
	Disposition                string   `json:"disposition"`
	ReasonCodes                []string `json:"reason_codes"`
	TrajectoryKind             any      `json:"trajectory_kind"`
	TransferAccepted           bool     `json:"transfer_accepted"`
	CurrentOwnerBefore         any      `json:"current_owner_before"`
	CurrentOwnerAfter          any      `json:"current_owner_after"`
	ServiceDeliveryEstablished bool     `json:"service_delivery_established"`
	UnderlyingNeedResolved     bool     `json:"underlying_need_resolved"`
	ClaimCeiling               string   `json:"claim_ceiling"`
}

func invalidOutput(id, reason string) Output {
	return Output{
		CaseID: id, Disposition: invalid, ReasonCodes: []string{reason},
		TrajectoryKind: nil, TransferAccepted: false, CurrentOwnerBefore: nil, CurrentOwnerAfter: nil,
		ServiceDeliveryEstablished: false, UnderlyingNeedResolved: false,
		ClaimCeiling: "Invalid input; no service or delivery claim is made.",
	}
}

func stringValue(m map[string]any, key string) (string, error) {
	v, ok := m[key]
	if !ok {
		return "", fmt.Errorf("MISSING_%s", strings.ToUpper(key))
	}
	s, ok := v.(string)
	if !ok || strings.TrimSpace(s) == "" {
		return "", fmt.Errorf("INVALID_%s", strings.ToUpper(key))
	}
	return s, nil
}

func uintValue(m map[string]any, key string) (uint64, error) {
	v, ok := m[key]
	if !ok {
		return 0, fmt.Errorf("MISSING_%s", strings.ToUpper(key))
	}
	n, ok := v.(json.Number)
	if !ok {
		return 0, fmt.Errorf("INVALID_%s", strings.ToUpper(key))
	}
	i, err := strconv.ParseUint(string(n), 10, 64)
	if err != nil {
		return 0, fmt.Errorf("INVALID_%s", strings.ToUpper(key))
	}
	return i, nil
}

func boolValue(m map[string]any, key string) (bool, error) {
	v, ok := m[key]
	if !ok {
		return false, fmt.Errorf("MISSING_%s", strings.ToUpper(key))
	}
	b, ok := v.(bool)
	if !ok {
		return false, fmt.Errorf("INVALID_%s", strings.ToUpper(key))
	}
	return b, nil
}

func digestValue(v any, name string) (string, error) {
	s, ok := v.(string)
	if !ok || !digestPattern.MatchString(s) {
		return "", fmt.Errorf("INVALID_%s", strings.ToUpper(name))
	}
	return s, nil
}

func equalStrings(left, right []string) bool {
	if len(left) != len(right) {
		return false
	}
	for i := range left {
		if left[i] != right[i] {
			return false
		}
	}
	return true
}

func exactKeys(m map[string]any, expected []string) bool {
	if len(m) != len(expected) {
		return false
	}
	for _, key := range expected {
		if _, ok := m[key]; !ok {
			return false
		}
	}
	return true
}

func reportParse(raw string) (map[string]string, error) {
	if len(raw) == 0 || raw[len(raw)-1] != 10 {
		return nil, errors.New("TRAJECTORY_REPORT_MUST_END_WITH_LF")
	}
	fields := map[string]string{}
	body := raw[:len(raw)-1]
	for i, line := range strings.Split(body, string([]byte{10})) {
		if line == "" {
			return nil, fmt.Errorf("MALFORMED_TRAJECTORY_REPORT_LINE_%d", i+1)
		}
		key, value, ok := strings.Cut(line, "=")
		if !ok || key == "" {
			return nil, fmt.Errorf("MALFORMED_TRAJECTORY_REPORT_LINE_%d", i+1)
		}
		if _, exists := fields[key]; exists {
			return nil, fmt.Errorf("DUPLICATE_OR_EMPTY_TRAJECTORY_REPORT_KEY_%d", i+1)
		}
		fields[key] = value
	}
	keys := make([]string, 0, len(fields))
	for key := range fields {
		keys = append(keys, key)
	}
	sort.Strings(keys)
	expected := append([]string(nil), reportKeys...)
	sort.Strings(expected)
	if !equalStrings(keys, expected) {
		return nil, errors.New("TRAJECTORY_REPORT_KEYS_MISMATCH")
	}
	if fields["report_schema"] != "fsre-service-trajectory-report.v0.1" {
		return nil, errors.New("UNSUPPORTED_TRAJECTORY_REPORT_SCHEMA")
	}
	return fields, nil
}

func reportUint(report map[string]string, key string) (uint64, error) {
	raw := report[key]
	if raw == "" {
		return 0, fmt.Errorf("INVALID_REPORT_%s", strings.ToUpper(key))
	}
	n, err := strconv.ParseUint(raw, 10, 64)
	if err != nil {
		return 0, fmt.Errorf("INVALID_REPORT_%s", strings.ToUpper(key))
	}
	return n, nil
}

func reportOptionalUint(report map[string]string, key string) (*uint64, error) {
	raw := report[key]
	if raw == "none" || raw == "not_observed" {
		return nil, nil
	}
	n, err := strconv.ParseUint(raw, 10, 64)
	if err != nil {
		return nil, fmt.Errorf("INVALID_REPORT_%s", strings.ToUpper(key))
	}
	return &n, nil
}

func validateReport(report map[string]string, binding, manifest map[string]any) ([]string, error) {
	start, err := uintValue(binding, "interval_start_seconds")
	if err != nil {
		return nil, err
	}
	end, err := uintValue(binding, "interval_end_seconds")
	if err != nil {
		return nil, err
	}
	if end <= start {
		return nil, errors.New("INVALID_BINDING_INTERVAL")
	}
	service, _ := stringValue(manifest, "service_id")
	if report["service_id"] != service {
		return nil, errors.New("TRAJECTORY_REPORT_SERVICE_ID_MISMATCH")
	}
	horizon, err := reportUint(report, "horizon_seconds")
	if err != nil {
		return nil, err
	}
	if horizon != end-start {
		return nil, errors.New("TRAJECTORY_REPORT_HORIZON_MISMATCH")
	}
	known, err := reportUint(report, "known_seconds")
	if err != nil {
		return nil, err
	}
	unknownSeconds, err := reportUint(report, "unknown_seconds")
	if err != nil {
		return nil, err
	}
	full, err := reportUint(report, "full_service_seconds")
	if err != nil {
		return nil, err
	}
	degraded, err := reportUint(report, "safe_degraded_seconds")
	if err != nil {
		return nil, err
	}
	below, err := reportUint(report, "below_minimum_service_seconds")
	if err != nil {
		return nil, err
	}
	quality, err := reportUint(report, "quality_noncompliant_seconds")
	if err != nil {
		return nil, err
	}
	unsafeSeconds, err := reportUint(report, "unsafe_service_seconds")
	if err != nil {
		return nil, err
	}
	longest, err := reportUint(report, "longest_unsafe_episode_seconds")
	if err != nil {
		return nil, err
	}
	if known > horizon || unknownSeconds != horizon-known {
		return nil, errors.New("TRAJECTORY_TIME_ACCOUNTING_MISMATCH")
	}
	if full > known || degraded > known-full || unsafeSeconds != known-full-degraded {
		return nil, errors.New("TRAJECTORY_SERVICE_STATE_ACCOUNTING_MISMATCH")
	}
	for _, n := range []uint64{full, degraded, unsafeSeconds, below, quality, longest} {
		if n > horizon {
			return nil, errors.New("TRAJECTORY_METRIC_EXCEEDS_HORIZON")
		}
	}
	if longest > unsafeSeconds {
		return nil, errors.New("TRAJECTORY_METRIC_EXCEEDS_HORIZON")
	}
	if below > unsafeSeconds {
		return nil, errors.New("BELOW_FLOOR_TIME_EXCEEDS_UNSAFE_TIME")
	}
	firstBreach, err := reportOptionalUint(report, "first_known_breach_at_seconds")
	if err != nil {
		return nil, err
	}
	if unsafeSeconds > 0 && firstBreach == nil {
		return nil, errors.New("UNSAFE_TRAJECTORY_MISSING_FIRST_BREACH")
	}
	if unsafeSeconds == 0 && firstBreach != nil {
		return nil, errors.New("FIRST_BREACH_WITHOUT_UNSAFE_SERVICE")
	}
	if firstBreach != nil && (*firstBreach < start || *firstBreach >= end) {
		return nil, errors.New("FIRST_BREACH_OUTSIDE_DECLARED_INTERVAL")
	}
	safeRecovery, err := reportOptionalUint(report, "safe_recovery_at_seconds")
	if err != nil {
		return nil, err
	}
	safeElapsed, err := reportOptionalUint(report, "time_to_safe_recovery_seconds")
	if err != nil {
		return nil, err
	}
	fullRecovery, err := reportOptionalUint(report, "full_recovery_at_seconds")
	if err != nil {
		return nil, err
	}
	fullElapsed, err := reportOptionalUint(report, "time_to_full_recovery_seconds")
	if err != nil {
		return nil, err
	}
	if unsafeSeconds == 0 {
		if report["recovery_status"] != "NO_KNOWN_BREACH" || safeRecovery != nil || safeElapsed != nil || fullRecovery != nil || fullElapsed != nil {
			return nil, errors.New("RECOVERY_FIELDS_INCONSISTENT_WITH_NO_BREACH")
		}
	} else if report["recovery_status"] == "SAFE_RECOVERY_OBSERVED" {
		if firstBreach == nil || safeRecovery == nil || safeElapsed == nil || *safeElapsed != *safeRecovery-*firstBreach {
			return nil, errors.New("SAFE_RECOVERY_FIELDS_INCONSISTENT")
		}
	} else if report["recovery_status"] == "SAFE_RECOVERY_NOT_OBSERVED_WITHIN_HORIZON" {
		if safeRecovery != nil || safeElapsed != nil {
			return nil, errors.New("UNOBSERVED_SAFE_RECOVERY_FIELDS_INCONSISTENT")
		}
	} else {
		return nil, errors.New("UNSUPPORTED_RECOVERY_STATUS")
	}
	if safeRecovery != nil && (*safeRecovery < start || *safeRecovery >= end) {
		return nil, errors.New("SAFE_RECOVERY_OUTSIDE_DECLARED_INTERVAL")
	}
	if fullRecovery != nil {
		if safeRecovery == nil || *fullRecovery < *safeRecovery || *fullRecovery < start || *fullRecovery >= end {
			return nil, errors.New("FULL_RECOVERY_OUTSIDE_DECLARED_INTERVAL_OR_BEFORE_SAFE_RECOVERY")
		}
		if firstBreach == nil || fullElapsed == nil || *fullElapsed != *fullRecovery-*firstBreach {
			return nil, errors.New("FULL_RECOVERY_FIELDS_INCONSISTENT")
		}
	} else if fullElapsed != nil {
		return nil, errors.New("FULL_RECOVERY_DURATION_WITHOUT_RECOVERY_TIME")
	}
	deficit, err := strconv.ParseFloat(report["service_deficit_fraction_seconds"], 64)
	if err != nil || math.IsNaN(deficit) || math.IsInf(deficit, 0) || deficit < 0 || deficit > float64(known) {
		return nil, errors.New("INVALID_SERVICE_DEFICIT")
	}
	floorValue, _ := binding["minimum_safe_service_fraction"].(json.Number)
	floor, _ := strconv.ParseFloat(string(floorValue), 64)
	if floor == 0 && below > 0 {
		return nil, errors.New("BELOW_FLOOR_TIME_CONTRADICTS_ZERO_FLOOR")
	}
	if floor == 1 && degraded > 0 {
		return nil, errors.New("SAFE_DEGRADED_TIME_CONTRADICTS_FULL_SERVICE_FLOOR")
	}
	qualityRequired, err := boolValue(binding, "quality_required")
	if err != nil {
		return nil, err
	}
	reasons := []string{}
	if unknownSeconds > 0 {
		reasons = append(reasons, "TRAJECTORY_HAS_UNKNOWN_INTERVALS")
	}
	if below > 0 {
		reasons = append(reasons, "SERVICE_BELOW_DECLARED_MINIMUM_FLOOR")
	}
	if qualityRequired && quality > 0 {
		reasons = append(reasons, "REQUIRED_QUALITY_NONCOMPLIANCE")
	}
	if unsafeSeconds > 0 && len(reasons) == 0 {
		return nil, errors.New("UNSAFE_TIME_NOT_EXPLAINED_BY_DECLARED_FLOOR_OR_QUALITY")
	}
	return reasons, nil
}

func evaluateCase(c Case) Output {
	invalidCase := func(err error) Output { return invalidOutput(c.CaseID, err.Error()) }
	m, b, s := c.Manifest, c.Binding, c.Substitutability
	if !exactKeys(m, manifestKeys) {
		return invalidCase(errors.New("MANIFEST_KEYS_MISMATCH"))
	}
	if !exactKeys(b, bindingKeys) {
		return invalidCase(errors.New("BINDING_KEYS_MISMATCH"))
	}
	if schema, _ := stringValue(b, "schema_id"); schema != schemaID {
		return invalidCase(errors.New("UNSUPPORTED_BINDING_SCHEMA"))
	}
	if version, _ := stringValue(b, "schema_version"); version != profileVersion {
		return invalidCase(errors.New("UNSUPPORTED_BINDING_SCHEMA"))
	}
	for _, key := range []string{"service_id", "cohort_id", "scenario_id", "interval_id", "time_basis_id"} {
		bv, err := stringValue(b, key)
		if err != nil {
			return invalidCase(err)
		}
		mv, err := stringValue(m, key)
		if err != nil {
			return invalidCase(err)
		}
		if bv != mv {
			return invalidCase(fmt.Errorf("BINDING_%s_MISMATCH", strings.ToUpper(key)))
		}
	}
	for _, key := range []string{"interval_start_seconds", "interval_end_seconds"} {
		bv, err := uintValue(b, key)
		if err != nil {
			return invalidCase(err)
		}
		mv, err := uintValue(m, key)
		if err != nil {
			return invalidCase(err)
		}
		if bv != mv {
			return invalidCase(fmt.Errorf("BINDING_%s_MISMATCH", strings.ToUpper(key)))
		}
	}
	for _, key := range []string{"scenario_digest", "source_manifest_digest"} {
		bv, err := digestValue(b[key], key)
		if err != nil {
			return invalidCase(err)
		}
		mv, err := digestValue(m[key], key)
		if err != nil {
			return invalidCase(err)
		}
		if bv != mv {
			return invalidCase(fmt.Errorf("BINDING_%s_MISMATCH", strings.ToUpper(key)))
		}
	}
	_, err := digestValue(b["trajectory_report_digest"], "trajectory_report_digest")
	if err != nil {
		return invalidCase(err)
	}
	for _, key := range []string{"trajectory_report_ref", "safe_service_floor_ref", "quality_policy_ref"} {
		if _, err := stringValue(b, key); err != nil {
			return invalidCase(err)
		}
	}
	floor, ok := b["minimum_safe_service_fraction"].(json.Number)
	if !ok {
		return invalidCase(errors.New("INVALID_MINIMUM_SAFE_SERVICE_FRACTION"))
	}
	floorN, err := strconv.ParseFloat(string(floor), 64)
	if err != nil || math.IsNaN(floorN) || math.IsInf(floorN, 0) || floorN < 0 || floorN > 1 {
		return invalidCase(errors.New("INVALID_MINIMUM_SAFE_SERVICE_FRACTION"))
	}
	cutoff, err := uintValue(b, "decision_cutoff_seconds")
	if err != nil {
		return invalidCase(err)
	}
	frontierAvailable, err := uintValue(b, "source_frontier_max_available_at_seconds")
	if err != nil {
		return invalidCase(err)
	}
	if frontierAvailable > cutoff {
		return invalidCase(errors.New("SOURCE_FRONTIER_AFTER_DECISION_CUTOFF"))
	}
	if _, err := stringValue(b, "model_domain_evidence_ref"); err != nil {
		return invalidCase(err)
	}
	future, err := boolValue(b, "future_information_used")
	if err != nil {
		return invalidCase(err)
	}
	if future {
		return invalidCase(errors.New("FUTURE_INFORMATION_USED"))
	}
	clock, _ := stringValue(b, "time_basis_id")
	if clock != "UTC_UNIX_SECONDS_V1" {
		return invalidCase(errors.New("UNSUPPORTED_TIME_BASIS"))
	}

	digest := sha256.Sum256([]byte(c.TrajectoryReport))
	actual := "sha256:" + hex.EncodeToString(digest[:])
	if actual != b["trajectory_report_digest"] {
		return invalidCase(errors.New("TRAJECTORY_REPORT_DIGEST_MISMATCH"))
	}
	report, err := reportParse(c.TrajectoryReport)
	if err != nil {
		return invalidCase(err)
	}
	trajectoryReasons, err := validateReport(report, b, m)
	if err != nil {
		return invalidCase(err)
	}
	kind, err := stringValue(b, "trajectory_kind")
	if err != nil {
		return invalidCase(err)
	}
	modelStatus, err := stringValue(b, "model_domain_disposition")
	if err != nil {
		return invalidCase(err)
	}
	for _, key := range []string{"model_owner", "model_ref", "model_version"} {
		if _, err := stringValue(b, key); err != nil {
			return invalidCase(err)
		}
	}
	if kind != "SCENARIO_SIMULATION" && kind != "FORECAST" && kind != "OBSERVED" {
		return invalidCase(errors.New("UNSUPPORTED_TRAJECTORY_KIND"))
	}
	if kind == "OBSERVED" && modelStatus != "NOT_APPLICABLE" {
		return invalidCase(errors.New("OBSERVED_TRAJECTORY_MODEL_STATUS_MUST_BE_NOT_APPLICABLE"))
	}
	if kind != "OBSERVED" && modelStatus != "QUALIFIED_FOR_SCOPE" && modelStatus != "OUT_OF_DOMAIN" && modelStatus != "NOT_QUALIFIED" && modelStatus != "UNKNOWN" {
		return invalidCase(errors.New("INVALID_MODEL_DOMAIN_DISPOSITION"))
	}

	subDisposition, err := stringValue(s, "disposition")
	if err != nil {
		return invalidCase(err)
	}
	transfer, err := boolValue(s, "transfer_accepted")
	if err != nil {
		return invalidCase(err)
	}
	delivered, err := boolValue(s, "service_delivery_established")
	if err != nil {
		return invalidCase(err)
	}
	before, err := stringValue(s, "current_owner_before")
	if err != nil {
		return invalidCase(err)
	}
	after, err := stringValue(s, "current_owner_after")
	if err != nil {
		return invalidCase(err)
	}
	if delivered {
		return invalidCase(errors.New("HANDOFF_OR_PROVIDER_ASSERTION_CANNOT_ESTABLISH_DELIVERY"))
	}
	if transfer && before == after {
		return invalidCase(errors.New("ACCEPTED_HANDOFF_WITHOUT_OWNER_CHANGE"))
	}
	if !transfer && before != after {
		return invalidCase(errors.New("OWNER_CHANGED_WITHOUT_ACCEPTED_HANDOFF"))
	}
	if subDisposition == accepted && !transfer {
		return invalidCase(errors.New("ACCEPTED_HANDOFF_DISPOSITION_WITHOUT_ACCEPTANCE"))
	}
	if subDisposition != standby && subDisposition != accepted && subDisposition != unknownSub && subDisposition != unavailableSub && subDisposition != invalidSub {
		return invalidCase(errors.New("UNSUPPORTED_SUBSTITUTABILITY_DISPOSITION"))
	}

	disposition, reasons := "", []string{}
	switch {
	case subDisposition == invalidSub:
		disposition, reasons = invalid, []string{"SUBSTITUTABILITY_INPUT_INVALID"}
	case modelStatus != "QUALIFIED_FOR_SCOPE" && kind != "OBSERVED":
		disposition, reasons = unknown, []string{"MODEL_DOMAIN_NOT_QUALIFIED"}
	case hasFloorBreach(trajectoryReasons):
		disposition, reasons = floorBreached, trajectoryReasons
	case subDisposition == unavailableSub:
		disposition, reasons = unavailable, []string{"SUBSTITUTABILITY_UNAVAILABLE_FOR_SCENARIO"}
	case subDisposition == unknownSub:
		disposition, reasons = unknown, []string{"SUBSTITUTABILITY_NOT_ESTABLISHED"}
	case len(trajectoryReasons) > 0:
		disposition, reasons = unknown, trajectoryReasons
	case kind == "FORECAST":
		disposition, reasons = unknown, []string{"FORECAST_REQUIRES_SEPARATE_CALIBRATION_PROFILE"}
	case kind == "OBSERVED":
		disposition, reasons = observedOnly, []string{"HISTORICAL_OBSERVATION_DOES_NOT_ESTABLISH_FUTURE_SUBSTITUTABILITY"}
	case subDisposition == accepted:
		disposition, reasons = passHandoff, []string{"SERVICE_FLOOR_MET_IN_DECLARED_SCENARIO_MODEL", "HANDOFF_ACCEPTANCE_REMAINS_SEPARATE_FROM_DELIVERY"}
	default:
		disposition, reasons = passSimulation, []string{"SERVICE_FLOOR_MET_IN_DECLARED_SCENARIO_MODEL", "MODEL_RESULT_IS_NOT_FIELD_DELIVERY"}
	}
	sort.Strings(reasons)
	return Output{
		CaseID: c.CaseID, Disposition: disposition, ReasonCodes: reasons, TrajectoryKind: kind,
		TransferAccepted: transfer, CurrentOwnerBefore: before, CurrentOwnerAfter: after,
		ServiceDeliveryEstablished: false, UnderlyingNeedResolved: false,
		ClaimCeiling: "A passing scenario result is a model-bound prospective assessment only. It is not observed delivery, causal benefit, physical/statistical independence, legal entitlement, or authority to dispatch.",
	}
}

func hasFloorBreach(reasons []string) bool {
	for _, reason := range reasons {
		if reason == "SERVICE_BELOW_DECLARED_MINIMUM_FLOOR" || reason == "REQUIRED_QUALITY_NONCOMPLIANCE" || reason == "TRAJECTORY_REPORT_MARKS_UNSAFE_SERVICE" {
			return true
		}
	}
	return false
}

func run(path string) error {
	file, err := os.Open(path)
	if err != nil {
		return err
	}
	defer file.Close()
	dec := json.NewDecoder(file)
	dec.UseNumber()
	dec.DisallowUnknownFields()
	var fixture Fixture
	if err := dec.Decode(&fixture); err != nil {
		return err
	}
	var trailing any
	if err := dec.Decode(&trailing); err != io.EOF {
		return errors.New("TRAILING_JSON_VALUE")
	}
	if fixture.ProfileVersion != profileVersion || fixture.FixtureStatus != "SYNTHETIC_PUBLIC_DEVELOPMENT_ONLY" || len(fixture.Cases) == 0 {
		return errors.New("UNSUPPORTED_FIXTURE_PROFILE")
	}
	seen := map[string]bool{}
	outputs := make([]Output, 0, len(fixture.Cases))
	for _, c := range fixture.Cases {
		if c.CaseID == "" || seen[c.CaseID] {
			return errors.New("CASE_IDS_MISSING_OR_DUPLICATED")
		}
		seen[c.CaseID] = true
		out := evaluateCase(c)
		wantReasons := append([]string(nil), c.Expected.ReasonCodes...)
		sort.Strings(wantReasons)
		if out.Disposition != c.Expected.Disposition || !equalStrings(out.ReasonCodes, wantReasons) {
			return fmt.Errorf("%s:EXPECTED_MISMATCH:%s:%v!=%s:%v", c.CaseID, out.Disposition, out.ReasonCodes, c.Expected.Disposition, wantReasons)
		}
		outputs = append(outputs, out)
	}
	enc := json.NewEncoder(os.Stdout)
	enc.SetIndent("", "  ")
	enc.SetEscapeHTML(false)
	return enc.Encode(map[string]any{"profile_version": profileVersion, "reports": outputs})
}

func main() {
	if len(os.Args) != 2 {
		fmt.Fprintln(os.Stderr, "usage: trajectory-floor-binding-oracle <fixture.json>")
		os.Exit(2)
	}
	if err := run(os.Args[1]); err != nil {
		fmt.Fprintln(os.Stderr, "VALIDATION_ERROR:", err)
		os.Exit(2)
	}
}
