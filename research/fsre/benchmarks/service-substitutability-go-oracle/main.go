// Command fsre-substitutability-oracle is a separately authored Go verifier for
// the public FSRE service-substitutability composition fixtures. It consumes
// owner-qualified records; it does not implement graph closure, scheduling,
// authority issuance, or service delivery.
package main

import (
	"bytes"
	"compress/gzip"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"os"
	"regexp"
	"sort"
	"strings"
)

const (
	qualifiedStandby  = "QUALIFIED_STANDBY_OPTION_WITHIN_DECLARED_SCOPE"
	qualifiedAccepted = "QUALIFIED_ACCEPTED_HANDOFF_OPTION_WITHIN_DECLARED_SCOPE"
	unknown           = "UNKNOWN"
	unavailable       = "UNAVAILABLE_FOR_SCENARIO"
	invalid           = "INVALID_INPUT"
	claimCeiling      = "Composition conformance only: owner-qualified option, dependency, capacity, access, authority and handoff inputs within the declared scenario/scope/time. Not proof of physical/statistical independence, hidden-cause absence, service-floor satisfaction (trajectory gate not yet bound), delivery, need resolution, legal entitlement, or operational authorization."
)

var digestPattern = regexp.MustCompile("^sha256:[0-9a-f]{64}$")

type Scope struct {
	ServiceID  string `json:"service_id"`
	CohortID   string `json:"cohort_id"`
	ScenarioID string `json:"scenario_id"`
	IntervalID string `json:"interval_id"`
	TimeBasis  string `json:"time_basis"`
}

type Interval struct {
	Start int64 `json:"start"`
	End   int64 `json:"end"`
}

type Scenario struct {
	Scope
	FailureDomainType string   `json:"failure_domain_type"`
	FailureDomainID   string   `json:"failure_domain_id"`
	AsOf              int64    `json:"as_of"`
	Interval          Interval `json:"interval"`
	RequiredCapacity  int64    `json:"required_capacity"`
	CapacityUnit      string   `json:"capacity_unit"`
}

type Recovery struct {
	Scope
	Disposition      string `json:"disposition"`
	ValidFrom        int64  `json:"valid_from"`
	ValidUntil       int64  `json:"valid_until"`
	QualificationRef string `json:"qualification_ref"`
}

type Dependency struct {
	Scope
	Disposition       string `json:"disposition"`
	DependencyDomain  string `json:"dependency_domain"`
	FailureDomainID   string `json:"failure_domain_id"`
	SnapshotDigest    string `json:"snapshot_digest"`
	InventoryComplete bool   `json:"inventory_complete"`
	FrontierComplete  bool   `json:"frontier_complete"`
	SourceSetComplete bool   `json:"source_set_complete"`
	ValidFrom         int64  `json:"valid_from"`
	ValidUntil        int64  `json:"valid_until"`
	QueryRef          string `json:"query_ref"`
}

type Capacity struct {
	Scope
	Status           string `json:"status"`
	ValidFrom        int64  `json:"valid_from"`
	ValidUntil       int64  `json:"valid_until"`
	Quantity         int64  `json:"quantity"`
	ReservedQuantity int64  `json:"reserved_quantity"`
	Unit             string `json:"unit"`
	EvidenceRef      string `json:"evidence_ref"`
}

type Access struct {
	Scope
	Status      string `json:"status"`
	ValidFrom   int64  `json:"valid_from"`
	ValidUntil  int64  `json:"valid_until"`
	EvidenceRef string `json:"evidence_ref"`
}

type Authority struct {
	Scope
	Status       string `json:"status"`
	Purpose      string `json:"purpose"`
	ValidFrom    int64  `json:"valid_from"`
	ValidUntil   int64  `json:"valid_until"`
	AuthorityRef string `json:"authority_ref"`
}

type Allocation struct {
	Scope
	Status         string `json:"status"`
	ValidFrom      int64  `json:"valid_from"`
	ValidUntil     int64  `json:"valid_until"`
	ReservationRef string `json:"reservation_ref"`
}

type Handoff struct {
	Scope
	HandoffRef        string   `json:"handoff_ref"`
	State             string   `json:"state"`
	CurrentOwner      string   `json:"current_owner"`
	IntendedRecipient string   `json:"intended_recipient"`
	AcceptedBy        *string  `json:"accepted_by"`
	AcceptedAt        *int64   `json:"accepted_at"`
	ResidualBefore    []string `json:"residual_components_before"`
	ResidualAfter     []string `json:"residual_components_after"`
}

type Candidate struct {
	OptionID   string     `json:"option_id"`
	Recovery   Recovery   `json:"recovery_qualification"`
	Dependency Dependency `json:"dependency_assessment"`
	Capacity   Capacity   `json:"capacity"`
	Access     Access     `json:"access"`
	Authority  Authority  `json:"authority"`
	Allocation Allocation `json:"resource_allocation"`
	Handoff    Handoff    `json:"handoff"`
}

type Expected struct {
	Disposition string   `json:"disposition"`
	ReasonCodes []string `json:"reason_codes"`
}

type Case struct {
	CaseID    string    `json:"case_id"`
	Scenario  Scenario  `json:"scenario"`
	Candidate Candidate `json:"candidate"`
	Expected  Expected  `json:"expected"`
}

type Fixture struct {
	ProfileVersion string `json:"profile_version"`
	FixtureStatus  string `json:"fixture_status"`
	ClaimCeiling   string `json:"claim_ceiling"`
	Cases          []Case `json:"cases"`
}

type Report struct {
	CaseID                     string   `json:"case_id"`
	Disposition                string   `json:"disposition"`
	ReasonCodes                []string `json:"reason_codes"`
	CurrentOwnerBefore         string   `json:"current_owner_before"`
	CurrentOwnerAfter          string   `json:"current_owner_after"`
	TransferAccepted           bool     `json:"transfer_accepted"`
	ServiceDeliveryEstablished bool     `json:"service_delivery_established"`
	UnderlyingNeedResolved     bool     `json:"underlying_need_resolved"`
	ClaimCeiling               string   `json:"claim_ceiling"`
}

type Evaluation struct {
	Disposition string
	Reasons     []string
	OwnerAfter  string
	Accepted    bool
}

func addUnique(dst *[]string, value string) {
	for _, existing := range *dst {
		if existing == value {
			return
		}
	}
	*dst = append(*dst, value)
}

func sortedUnique(values []string) []string {
	sort.Strings(values)
	out := make([]string, 0, len(values))
	for _, v := range values {
		if len(out) == 0 || out[len(out)-1] != v {
			out = append(out, v)
		}
	}
	return out
}

func scopeMatches(got, want Scope) bool { return got == want }

func intervalCovers(from, until int64, required Interval) bool {
	return until > from && required.End > required.Start && from <= required.Start && until >= required.End
}

func nonemptyStrings(values []string) bool {
	for _, value := range values {
		if strings.TrimSpace(value) == "" {
			return false
		}
	}
	return true
}

func subset(before, after []string) bool {
	set := make(map[string]bool, len(after))
	for _, item := range after {
		set[item] = true
	}
	for _, item := range before {
		if !set[item] {
			return false
		}
	}
	return true
}

func evaluate(c Case) Evaluation {
	var bad, unknowns, unavailableReasons []string
	s := c.Scenario
	x := c.Candidate
	ownerAfter := x.Handoff.CurrentOwner
	accepted := false

	if s.Interval.End <= s.Interval.Start || s.AsOf < s.Interval.Start || s.AsOf >= s.Interval.End {
		addUnique(&bad, "INVALID_SCENARIO_TIME_WINDOW")
	}

	pairs := []struct {
		name string
		got  Scope
	}{
		{"RECOVERY_QUALIFICATION", x.Recovery.Scope},
		{"DEPENDENCY_ASSESSMENT", x.Dependency.Scope},
		{"CAPACITY", x.Capacity.Scope},
		{"ACCESS", x.Access.Scope},
		{"AUTHORITY", x.Authority.Scope},
		{"RESOURCE_ALLOCATION", x.Allocation.Scope},
		{"HANDOFF", x.Handoff.Scope},
	}
	for _, p := range pairs {
		if !scopeMatches(p.got, s.Scope) {
			addUnique(&bad, p.name+"_SCOPE_MISMATCH")
		}
	}

	if strings.TrimSpace(x.Recovery.QualificationRef) == "" {
		addUnique(&bad, "RECOVERY_QUALIFICATION_REFERENCE_MISSING")
	}
	if x.Recovery.Disposition == "NOT_QUALIFIED" {
		addUnique(&unavailableReasons, "RECOVERY_OPTION_NOT_QUALIFIED")
	} else if x.Recovery.Disposition != "QUALIFIED" {
		addUnique(&unknowns, "RECOVERY_QUALIFICATION_UNKNOWN")
	}
	if !intervalCovers(x.Recovery.ValidFrom, x.Recovery.ValidUntil, s.Interval) {
		addUnique(&unknowns, "RECOVERY_QUALIFICATION_NOT_VALID_FOR_FULL_INTERVAL")
	}

	d := x.Dependency
	if strings.TrimSpace(d.QueryRef) == "" {
		addUnique(&bad, "DEPENDENCY_QUERY_REFERENCE_MISSING")
	}
	if d.DependencyDomain != s.FailureDomainType {
		addUnique(&bad, "DEPENDENCY_DOMAIN_MISMATCH")
	}
	if d.FailureDomainID != s.FailureDomainID {
		addUnique(&bad, "FAILURE_DOMAIN_ID_MISMATCH")
	}
	if !digestPattern.MatchString(d.SnapshotDigest) {
		addUnique(&bad, "INVALID_DEPENDENCY_SNAPSHOT_DIGEST")
	}
	if !d.InventoryComplete || !d.FrontierComplete || !d.SourceSetComplete {
		addUnique(&unknowns, "DEPENDENCY_INVENTORY_OR_FRONTIER_INCOMPLETE")
	}
	if !intervalCovers(d.ValidFrom, d.ValidUntil, s.Interval) {
		addUnique(&unknowns, "DEPENDENCY_ASSESSMENT_NOT_VALID_FOR_FULL_INTERVAL")
	}
	switch d.Disposition {
	case "SHARED_DEPENDENCY":
		addUnique(&unavailableReasons, "SHARES_DECLARED_FAILURE_DOMAIN")
	case "UNKNOWN_DEPENDENCY":
		addUnique(&unknowns, "DEPENDENCY_LINEAGE_UNKNOWN")
	case "NO_DECLARED_COMMON_DOMAIN":
	default:
		addUnique(&bad, "UNSUPPORTED_DEPENDENCY_DISPOSITION")
	}

	cap := x.Capacity
	switch cap.Status {
	case "UNAVAILABLE":
		addUnique(&unavailableReasons, "CAPACITY_UNAVAILABLE")
	case "CONFIRMED":
	default:
		addUnique(&unknowns, "CAPACITY_NOT_CONFIRMED")
	}
	if !intervalCovers(cap.ValidFrom, cap.ValidUntil, s.Interval) {
		addUnique(&unknowns, "CAPACITY_NOT_VALID_FOR_FULL_INTERVAL")
	}
	if cap.Quantity < 0 || cap.ReservedQuantity < 0 || s.RequiredCapacity < 0 || cap.ReservedQuantity > cap.Quantity {
		addUnique(&bad, "INVALID_CAPACITY_ARITHMETIC")
	} else {
		if cap.Unit != s.CapacityUnit {
			addUnique(&bad, "CAPACITY_UNIT_MISMATCH")
		}
		if cap.Quantity-cap.ReservedQuantity < s.RequiredCapacity {
			addUnique(&unavailableReasons, "INSUFFICIENT_UNCOMMITTED_CAPACITY")
		}
	}
	if strings.TrimSpace(cap.EvidenceRef) == "" {
		addUnique(&bad, "CAPACITY_EVIDENCE_REFERENCE_MISSING")
	}

	if strings.TrimSpace(x.Access.EvidenceRef) == "" {
		addUnique(&bad, "ACCESS_EVIDENCE_REFERENCE_MISSING")
	}
	switch x.Access.Status {
	case "INACCESSIBLE":
		addUnique(&unavailableReasons, "ACCESS_UNAVAILABLE")
	case "REACHABLE":
	default:
		addUnique(&unknowns, "ACCESS_STATUS_UNKNOWN")
	}
	if !intervalCovers(x.Access.ValidFrom, x.Access.ValidUntil, s.Interval) {
		addUnique(&unknowns, "ACCESS_NOT_VALID_FOR_FULL_INTERVAL")
	}

	a := x.Authority
	switch a.Status {
	case "REVOKED", "EXPIRED", "DENIED":
		addUnique(&unavailableReasons, "AUTHORITY_NOT_ACTIVE")
	case "ACTIVE":
	default:
		addUnique(&unknowns, "AUTHORITY_STATUS_UNKNOWN")
	}
	if a.Purpose != "service_delivery" {
		addUnique(&bad, "AUTHORITY_PURPOSE_MISMATCH")
	}
	if !intervalCovers(a.ValidFrom, a.ValidUntil, s.Interval) {
		addUnique(&unavailableReasons, "AUTHORITY_NOT_VALID_FOR_FULL_INTERVAL")
	}
	if strings.TrimSpace(a.AuthorityRef) == "" {
		addUnique(&bad, "AUTHORITY_REFERENCE_MISSING")
	}

	r := x.Allocation
	switch r.Status {
	case "DOUBLE_ALLOCATED":
		addUnique(&unavailableReasons, "RESOURCE_DOUBLE_ALLOCATION")
	case "INFEASIBLE":
		addUnique(&unavailableReasons, "RESOURCE_ALLOCATION_INFEASIBLE")
	case "FEASIBLE":
	default:
		addUnique(&unknowns, "RESOURCE_ALLOCATION_UNKNOWN")
	}
	if !intervalCovers(r.ValidFrom, r.ValidUntil, s.Interval) {
		addUnique(&unknowns, "RESOURCE_ALLOCATION_NOT_VALID_FOR_FULL_INTERVAL")
	}
	if strings.TrimSpace(r.ReservationRef) == "" {
		addUnique(&bad, "RESOURCE_RESERVATION_REFERENCE_MISSING")
	}

	h := x.Handoff
	if strings.TrimSpace(h.HandoffRef) == "" {
		addUnique(&bad, "HANDOFF_REFERENCE_MISSING")
	}
	if h.CurrentOwner == "" || h.IntendedRecipient == "" || h.CurrentOwner == h.IntendedRecipient {
		addUnique(&bad, "INVALID_HANDOFF_PARTIES")
	}
	switch h.State {
	case "REJECTED":
		addUnique(&unavailableReasons, "RECIPIENT_DECLINED_TRANSFER")
	case "ACCEPTED":
		if h.AcceptedBy == nil || *h.AcceptedBy != h.IntendedRecipient {
			addUnique(&bad, "TRANSFER_ACCEPTED_BY_WRONG_RECIPIENT")
		} else if h.AcceptedAt == nil || *h.AcceptedAt > s.AsOf || *h.AcceptedAt < s.Interval.Start {
			addUnique(&bad, "TRANSFER_ACCEPTANCE_OUTSIDE_AS_OF_WINDOW")
		} else if !nonemptyStrings(h.ResidualBefore) || !nonemptyStrings(h.ResidualAfter) {
			addUnique(&bad, "INVALID_RESIDUAL_COMPONENT_LIST")
		} else if !subset(h.ResidualBefore, h.ResidualAfter) {
			addUnique(&bad, "RESIDUAL_OBLIGATION_LOST_ON_TRANSFER")
		} else {
			accepted = true
			ownerAfter = h.IntendedRecipient
		}
	case "NOT_REQUESTED", "PENDING":
		if h.AcceptedBy != nil || h.AcceptedAt != nil {
			addUnique(&bad, "PENDING_HANDOFF_HAS_ACCEPTANCE_FIELDS")
		}
	default:
		addUnique(&bad, "UNSUPPORTED_HANDOFF_STATE")
	}

	if len(bad) > 0 {
		// Invalid scope/lineage prevents this composition from projecting an owner transition.
		return Evaluation{invalid, sortedUnique(bad), h.CurrentOwner, false}
	}
	if len(unavailableReasons) > 0 {
		// A valid recipient acceptance is a separate owner-native fact; it does not
		// make the alternate service credible when another hard gate fails.
		return Evaluation{unavailable, sortedUnique(append(unavailableReasons, unknowns...)), ownerAfter, accepted}
	}
	if len(unknowns) > 0 {
		return Evaluation{unknown, sortedUnique(unknowns), ownerAfter, accepted}
	}
	if accepted {
		return Evaluation{qualifiedAccepted, sortedUnique([]string{"NO_DECLARED_COMMON_DOMAIN_IN_COMPLETE_SCOPED_INVENTORY", "OWNER_TRANSFER_ACCEPTED_RESIDUALS_PRESERVED"}), ownerAfter, true}
	}
	reason := "HANDOFF_NOT_REQUESTED"
	if h.State == "PENDING" {
		reason = "RECIPIENT_ACCEPTANCE_PENDING"
	}
	return Evaluation{qualifiedStandby, sortedUnique([]string{"NO_DECLARED_COMMON_DOMAIN_IN_COMPLETE_SCOPED_INVENTORY", "QUALIFIED_WITHIN_DECLARED_SCOPE", reason}), ownerAfter, false}
}

func verify(f Fixture) ([]Report, error) {
	if f.ProfileVersion != "0.1" {
		return nil, errors.New("UNSUPPORTED_PROFILE_VERSION")
	}
	if len(f.Cases) == 0 {
		return nil, errors.New("CASES_MUST_BE_NONEMPTY_ARRAY")
	}
	seen := make(map[string]bool)
	reports := make([]Report, 0, len(f.Cases))
	for _, c := range f.Cases {
		if c.CaseID == "" || seen[c.CaseID] {
			return nil, fmt.Errorf("MISSING_OR_DUPLICATE_CASE_ID:%s", c.CaseID)
		}
		seen[c.CaseID] = true
		e := evaluate(c)
		wantReasons := sortedUnique(append([]string{}, c.Expected.ReasonCodes...))
		if e.Disposition != c.Expected.Disposition || fmt.Sprint(e.Reasons) != fmt.Sprint(wantReasons) {
			return nil, fmt.Errorf("%s:EXPECTED_MISMATCH: got %s %v; want %s %v", c.CaseID, e.Disposition, e.Reasons, c.Expected.Disposition, wantReasons)
		}
		reports = append(reports, Report{CaseID: c.CaseID, Disposition: e.Disposition, ReasonCodes: e.Reasons, CurrentOwnerBefore: c.Candidate.Handoff.CurrentOwner, CurrentOwnerAfter: e.OwnerAfter, TransferAccepted: e.Accepted, ServiceDeliveryEstablished: false, UnderlyingNeedResolved: false, ClaimCeiling: claimCeiling})
	}
	return reports, nil
}

func readFixture(path string) ([]byte, error) {
	raw, err := os.ReadFile(path)
	if err != nil {
		return nil, err
	}
	if !strings.HasSuffix(path, ".json.gz") {
		return raw, nil
	}
	reader, err := gzip.NewReader(bytes.NewReader(raw))
	if err != nil {
		return nil, err
	}
	defer reader.Close()
	return io.ReadAll(reader)
}

func decodeFixture(raw []byte) (Fixture, error) {
	var fixture Fixture
	decoder := json.NewDecoder(bytes.NewReader(raw))
	decoder.DisallowUnknownFields()
	if err := decoder.Decode(&fixture); err != nil {
		return Fixture{}, err
	}
	var trailing any
	if err := decoder.Decode(&trailing); err != io.EOF {
		if err == nil {
			return Fixture{}, errors.New("TRAILING_JSON_VALUE")
		}
		return Fixture{}, err
	}
	return fixture, nil
}

func main() {
	if len(os.Args) != 2 {
		fmt.Fprintln(os.Stderr, "usage: go run . <fixture.json[.gz]>")
		os.Exit(2)
	}
	b, err := readFixture(os.Args[1])
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
	fixture, err := decodeFixture(b)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
	reports, err := verify(fixture)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
	out := struct {
		ProfileVersion string   `json:"profile_version"`
		Reports        []Report `json:"reports"`
	}{"0.1", reports}
	enc := json.NewEncoder(os.Stdout)
	enc.SetIndent("", "  ")
	if err = enc.Encode(out); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}
}
