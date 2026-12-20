package temporalrange

import (
	"bytes"
	"crypto/sha256"
	"encoding/binary"
	"errors"
	"sort"
)

type TemporalFrontierProjectionDispositionV1 string

const (
	ProjectionMatchesAllSuppliedOwnerInventoriesV1 TemporalFrontierProjectionDispositionV1 = "ProjectionMatchesAllSuppliedOwnerInventories"
)

type TemporalFrontierProjectionReplayResultV1 struct {
	Disposition                     TemporalFrontierProjectionDispositionV1
	ReceiptInventoryAuthentication  ReceiptInventoryAuthenticationV1
	ProjectionMappingAuthentication ProjectionMappingAuthenticationV1
	OwnerCount                      int
	HasOwnerGaps                    bool
	OwnerAudits                     []OwnerProjectionReplayAuditV1
}

var (
	ErrForestProjectionOwnerSetMismatch  = errors.New("projection inventory owner set does not match accepted frontier")
	ErrForestProjectionInventoryMismatch = errors.New("projection inventories do not match forest owner bindings")
)

// VerifyTemporalFrontierProjectionReplayV1 verifies that every declared owner index root in the
// exact forest manifest is reproducible from the supplied owner-local accepted receipt inventory.
//
// The expected forest root and owner set must come from a separately verified checkpoint/frontier.
// This function proves only that each supplied inventory deterministically projects to its
// committed per-owner interval-index root, recomputes the complete RFC 9162 owner-log root
// from canonical receipt bytes, and verifies the projection-audit digest. The checkpoint/frontier
// layer must authenticate the forest/log roots. The semantic derivation of supplied interval
// fields from assertion payload bytes remains a separate qualified adapter obligation.
func VerifyTemporalFrontierProjectionReplayV1(
	expectedVerifier string,
	expectedPolicyEpoch string,
	expectedFrontierDigest string,
	expectedScope IntervalScopeV1,
	expectedOwnerRefs []string,
	expectedForestRoot [32]byte,
	manifest TemporalFrontierIndexManifestV1,
	inventories []AcceptedReceiptInventoryV1,
) (TemporalFrontierProjectionReplayResultV1, error) {
	if expectedScope.VerifierRef != expectedVerifier ||
		expectedScope.PolicyEpochRef != expectedPolicyEpoch ||
		expectedScope.SourceFrontierDigest != expectedFrontierDigest ||
		validateIntervalScopeV1(expectedScope) != nil {
		return TemporalFrontierProjectionReplayResultV1{}, ErrForestScopeMismatch
	}
	if manifest.VerifierRef != expectedVerifier ||
		manifest.PolicyEpochRef != expectedPolicyEpoch ||
		manifest.FrontierDigest != expectedFrontierDigest ||
		manifest.QueryScope != expectedScope {
		return TemporalFrontierProjectionReplayResultV1{}, ErrForestFrontierMismatch
	}
	if err := validateTemporalFrontierManifestV1(manifest); err != nil {
		return TemporalFrontierProjectionReplayResultV1{}, err
	}

	expected := append([]string(nil), expectedOwnerRefs...)
	sort.Strings(expected)
	if len(expected) != len(manifest.Owners) || len(inventories) != len(manifest.Owners) {
		return TemporalFrontierProjectionReplayResultV1{}, ErrForestProjectionOwnerSetMismatch
	}
	for i, owner := range expected {
		if validateForestStringV1(owner) != nil || (i > 0 && expected[i-1] == owner) {
			return TemporalFrontierProjectionReplayResultV1{}, ErrForestMalformed
		}
		if manifest.Owners[i].OwnerRef != owner {
			return TemporalFrontierProjectionReplayResultV1{}, ErrForestProjectionOwnerSetMismatch
		}
	}

	root, err := TemporalFrontierForestRootV1(manifest)
	if err != nil {
		return TemporalFrontierProjectionReplayResultV1{}, err
	}
	if root != expectedForestRoot {
		return TemporalFrontierProjectionReplayResultV1{}, ErrForestRootMismatch
	}

	result := TemporalFrontierProjectionReplayResultV1{
		Disposition:                     ProjectionMatchesAllSuppliedOwnerInventoriesV1,
		ReceiptInventoryAuthentication:  ReceiptLogRootRecomputedButTrustExternalV1,
		ProjectionMappingAuthentication: ProjectionMappingAuthenticationNotEvaluatedV1,
		OwnerCount:                      len(manifest.Owners),
		OwnerAudits:                     make([]OwnerProjectionReplayAuditV1, 0, len(manifest.Owners)),
	}
	for i, binding := range manifest.Owners {
		if inventories[i].OwnerRef != binding.OwnerRef {
			return TemporalFrontierProjectionReplayResultV1{}, ErrForestProjectionInventoryMismatch
		}
		audit, err := VerifyOwnerProjectionReplayAuditV1(expectedScope, binding, inventories[i])
		if err != nil {
			return TemporalFrontierProjectionReplayResultV1{}, err
		}
		result.OwnerAudits = append(result.OwnerAudits, audit)
		if audit.HasOwnerGaps {
			result.HasOwnerGaps = true
		}
	}
	return result, nil
}


// TemporalFrontierEndpointProjectionReplayResultV1 is the forest-wide result for
// strict MYCITAE1 payload-to-interval mapping. The generic legacy replay above
// deliberately retains MappingAuthentication=NotEvaluated.
type TemporalFrontierEndpointProjectionReplayResultV1 struct {
	Disposition                     TemporalFrontierProjectionDispositionV1
	ReceiptInventoryAuthentication  ReceiptInventoryAuthenticationV1
	ProjectionMappingAuthentication ProjectionMappingAuthenticationV1
	OwnerCount                      int
	HasOwnerGaps                    bool
	ForestRoot                      [32]byte
	MappingDigest                   [32]byte
	OwnerAudits                     []OwnerProjectionReplayAuditV1
}

// VerifyTemporalFrontierEndpointProjectionReplayV1 verifies exact owner coverage
// against an externally authenticated frontier and composes strict endpoint
// mapping/replay over every owner inventory in canonical owner order.
func VerifyTemporalFrontierEndpointProjectionReplayV1(
	expectedVerifier string,
	expectedPolicyEpoch string,
	expectedFrontierDigest string,
	expectedScope IntervalScopeV1,
	expectedOwnerRefs []string,
	expectedForestRoot [32]byte,
	manifest TemporalFrontierIndexManifestV1,
	inventories []AcceptedReceiptInventoryV1,
) (TemporalFrontierEndpointProjectionReplayResultV1, error) {
	if expectedScope.VerifierRef != expectedVerifier ||
		expectedScope.PolicyEpochRef != expectedPolicyEpoch ||
		expectedScope.SourceFrontierDigest != expectedFrontierDigest ||
		validateIntervalScopeV1(expectedScope) != nil {
		return TemporalFrontierEndpointProjectionReplayResultV1{}, ErrForestScopeMismatch
	}
	if manifest.VerifierRef != expectedVerifier ||
		manifest.PolicyEpochRef != expectedPolicyEpoch ||
		manifest.FrontierDigest != expectedFrontierDigest ||
		manifest.QueryScope != expectedScope {
		return TemporalFrontierEndpointProjectionReplayResultV1{}, ErrForestFrontierMismatch
	}
	if err := validateTemporalFrontierManifestV1(manifest); err != nil {
		return TemporalFrontierEndpointProjectionReplayResultV1{}, err
	}

	expected := append([]string(nil), expectedOwnerRefs...)
	sort.Strings(expected)
	if len(expected) != len(manifest.Owners) || len(inventories) != len(manifest.Owners) {
		return TemporalFrontierEndpointProjectionReplayResultV1{}, ErrForestProjectionOwnerSetMismatch
	}
	for i, owner := range expected {
		if validateForestStringV1(owner) != nil || (i > 0 && expected[i-1] == owner) {
			return TemporalFrontierEndpointProjectionReplayResultV1{}, ErrForestMalformed
		}
		if manifest.Owners[i].OwnerRef != owner {
			return TemporalFrontierEndpointProjectionReplayResultV1{}, ErrForestProjectionOwnerSetMismatch
		}
		if inventories[i].OwnerRef != owner {
			return TemporalFrontierEndpointProjectionReplayResultV1{}, ErrForestProjectionInventoryMismatch
		}
	}

	root, err := TemporalFrontierForestRootV1(manifest)
	if err != nil {
		return TemporalFrontierEndpointProjectionReplayResultV1{}, err
	}
	if root != expectedForestRoot {
		return TemporalFrontierEndpointProjectionReplayResultV1{}, ErrForestRootMismatch
	}

	result := TemporalFrontierEndpointProjectionReplayResultV1{
		Disposition:                     ProjectionMatchesAllSuppliedOwnerInventoriesV1,
		ReceiptInventoryAuthentication:  ReceiptLogRootRecomputedButTrustExternalV1,
		ProjectionMappingAuthentication: ProjectionMappedFromCanonicalValidityEndpointsV1,
		OwnerCount:                      len(manifest.Owners),
		ForestRoot:                      root,
		OwnerAudits:                     make([]OwnerProjectionReplayAuditV1, 0, len(manifest.Owners)),
	}
	var aggregate bytes.Buffer
	aggregate.WriteByte(0x63)
	aggregate.WriteString("MYCELIX-TEMPORAL-FRONTIER-ENDPOINT-REPLAY-V1\x00")
	aggregate.Write(appendIntervalScopeV1(nil, expectedScope))
	appendForestStringV1(&aggregate, expectedVerifier)
	appendForestStringV1(&aggregate, expectedPolicyEpoch)
	appendForestStringV1(&aggregate, expectedFrontierDigest)
	aggregate.Write(root[:])
	for i, binding := range manifest.Owners {
		audit, err := VerifyOwnerEndpointProjectionReplayAuditV1(expectedScope, binding, inventories[i])
		if err != nil {
			return TemporalFrontierEndpointProjectionReplayResultV1{}, err
		}
		result.OwnerAudits = append(result.OwnerAudits, audit)
		if audit.HasOwnerGaps {
			result.HasOwnerGaps = true
		}
		appendForestStringV1(&aggregate, binding.OwnerRef)
		appendForestStringV1(&aggregate, binding.OwnerHistoryRef)
		var encoded [8]byte
		binary.BigEndian.PutUint64(encoded[:], binding.OwnerSequence)
		aggregate.Write(encoded[:])
		binary.BigEndian.PutUint64(encoded[:], binding.TreeSize)
		aggregate.Write(encoded[:])
		aggregate.Write(audit.InventoryDigest[:])
		aggregate.Write(audit.DerivedIntervalIndexRoot[:])
		aggregate.Write(audit.AuditDigest[:])
	}
	result.MappingDigest = sha256.Sum256(aggregate.Bytes())
	return result, nil
}
