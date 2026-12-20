package temporalrange

// TemporalFrontierEndpointAwareQueryResultV1 composes an authenticated interval
// point query with strict endpoint mapping replay for every owner inventory.
type TemporalFrontierEndpointAwareQueryResultV1 struct {
	Query            TemporalFrontierQueryResultV1
	ProjectionReplay TemporalFrontierEndpointProjectionReplayResultV1
}

// VerifyTemporalFrontierEndpointAwareQueryV1 verifies both:
//  1. the query proof against the exact declared forest root; and
//  2. every owner interval root against a complete canonical MYCITAE1 endpoint
//     projection replay over the supplied accepted owner-log prefix.
//
// A successful result is mapped for the declared owner inventories only. The
// caller still needs a trusted checkpoint/frontier and must inspect HasOwnerGaps.
// This does not imply truth, completeness beyond the declared cut, or authority.
func VerifyTemporalFrontierEndpointAwareQueryV1(
	expectedVerifier string,
	expectedPolicyEpoch string,
	expectedFrontierDigest string,
	expectedScope IntervalScopeV1,
	expectedOwnerRefs []string,
	expectedQuery IntervalInstantV1,
	proof TemporalFrontierQueryProofV1,
	expectedForestRoot [32]byte,
	inventories []AcceptedReceiptInventoryV1,
) (TemporalFrontierEndpointAwareQueryResultV1, error) {
	queryResult, err := VerifyTemporalFrontierQueryProofV1(
		expectedVerifier, expectedPolicyEpoch, expectedFrontierDigest,
		expectedScope, expectedOwnerRefs, expectedQuery, proof, expectedForestRoot,
	)
	if err != nil {
		return TemporalFrontierEndpointAwareQueryResultV1{}, err
	}
	projectionResult, err := VerifyTemporalFrontierEndpointProjectionReplayV1(
		expectedVerifier, expectedPolicyEpoch, expectedFrontierDigest,
		expectedScope, expectedOwnerRefs, expectedForestRoot, proof.Manifest, inventories,
	)
	if err != nil {
		return TemporalFrontierEndpointAwareQueryResultV1{}, err
	}
	if projectionResult.OwnerCount != queryResult.OwnerCount ||
		projectionResult.ForestRoot != expectedForestRoot {
		return TemporalFrontierEndpointAwareQueryResultV1{}, ErrForestProjectionInventoryMismatch
	}
	queryResult.ProjectionCompleteness = ProjectionMappedForDeclaredOwnerInventoriesV1
	queryResult.HasOwnerGaps = queryResult.HasOwnerGaps || projectionResult.HasOwnerGaps
	return TemporalFrontierEndpointAwareQueryResultV1{
		Query: queryResult, ProjectionReplay: projectionResult,
	}, nil
}
