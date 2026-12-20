package temporalrange

import (
	"fmt"
	"testing"
)

func benchmarkTemporalEndpointInventoryV1(
	b *testing.B,
	scope IntervalScopeV1,
	intervalCount int,
) (OwnerIntervalIndexBindingV1, AcceptedReceiptInventoryV1) {
	b.Helper()
	leafCount := intervalCount * 2
	owner := "owner:temporal-benchmark"
	history := "history:temporal-benchmark:v1"
	leaves := make([]OwnerLogLeafV1, 0, leafCount)
	receipts := make([]AcceptedReceiptProjectionV1, 0, leafCount)
	entries := make([][]byte, 0, leafCount)

	for i := 0; i < intervalCount; i++ {
		intervalRef := fmt.Sprintf("interval:%08d", i)
		startSeconds := int64(i * 2)
		endSeconds := startSeconds + 1
		endpoints := []TemporalEndpointAssertionV1{
			{
				AssertionID:         fmt.Sprintf("assertion:%08d:start", i),
				SubjectRef:          scope.SubjectRef,
				ClaimID:             scope.ClaimID,
				ValidityIntervalRef: intervalRef,
				Kind:                TemporalEndpointValidFromV1,
				Instant:             IntervalInstantV1{Seconds: startSeconds},
			},
			{
				AssertionID:         fmt.Sprintf("assertion:%08d:end", i),
				SubjectRef:          scope.SubjectRef,
				ClaimID:             scope.ClaimID,
				ValidityIntervalRef: intervalRef,
				Kind:                TemporalEndpointValidToV1,
				Instant:             IntervalInstantV1{Seconds: endSeconds},
			},
		}
		for j, endpoint := range endpoints {
			sequence := uint64(2*i + j + 1)
			payload, err := EncodeTemporalEndpointAssertionV1(endpoint)
			if err != nil {
				b.Fatalf("encode benchmark endpoint: %v", err)
			}
			assertionDigest := receiptDigestFixtureV1(payload)
			entry := canonicalReceiptFixtureV1(
				scope,
				fmt.Sprintf("receipt:%08d", sequence),
				endpoint.AssertionID,
				assertionDigest,
				owner,
				sequence,
			)
			receiptDigest := receiptDigestFixtureV1(entry)
			leafIndex := sequence - 1
			leaves = append(leaves, OwnerLogLeafV1{
				LeafIndex:     leafIndex,
				OwnerSequence: sequence,
				EntryBytes:    entry,
			})
			entries = append(entries, entry)
			receipts = append(receipts, AcceptedReceiptProjectionV1{
				ReceiptLogLeafIndex:        leafIndex,
				OwnerSequence:              sequence,
				ReceiptDigest:              receiptDigest,
				AssertionDigest:            assertionDigest,
				AssertionPayloadBytes:      payload,
				CanonicalReceiptEntryBytes: entry,
				AssertionID:                endpoint.AssertionID,
				Class:                      ReceiptProjectsIntervalAssertionV1,
			})
		}
	}

	logRoot := rfc9162TreeHashLeavesV1(leaves)
	binding := OwnerIntervalIndexBindingV1{
		OwnerRef:           owner,
		OwnerHistoryRef:    history,
		OwnerSequence:      uint64(leafCount),
		TreeSize:           uint64(leafCount),
		OwnerLogRootDigest: fmt.Sprintf("sha256:%x", logRoot),
	}
	inventory := AcceptedReceiptInventoryV1{
		OwnerRef:           binding.OwnerRef,
		OwnerHistoryRef:    binding.OwnerHistoryRef,
		OwnerSequenceCut:   binding.OwnerSequence,
		TreeSize:           binding.TreeSize,
		OwnerLogRootDigest: binding.OwnerLogRootDigest,
		LogLeaves:          leaves,
		Receipts:           receipts,
	}

	projections, err := ProjectTemporalEndpointIntervalsV1(scope, binding, inventory)
	if err != nil {
		b.Fatalf("prepare endpoint benchmark projection: %v", err)
	}
	records := make([]IntervalRecordV1, len(projections))
	for i, projection := range projections {
		records[i] = projection.Record
	}
	tree, err := NewIntervalTreeV1(scope, records)
	if err != nil {
		b.Fatalf("prepare endpoint benchmark root: %v", err)
	}
	binding.IntervalIndexRoot = tree.RootHash()
	return binding, inventory
}

func BenchmarkTemporalEndpointProjectionReplayV1(b *testing.B) {
	for _, intervalCount := range []int{100, 1_000, 10_000, 50_000} {
		b.Run(fmt.Sprintf("intervals_%d", intervalCount), func(b *testing.B) {
			scope := intervalScopeFixtureV1()
			binding, inventory := benchmarkTemporalEndpointInventoryV1(b, scope, intervalCount)
			b.ReportAllocs()
			b.ReportMetric(float64(inventory.TreeSize), "owner-leaves/op")
			b.ReportMetric(float64(intervalCount), "intervals/op")
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				audit, err := ComputeOwnerEndpointProjectionReplayAuditV1(scope, binding, inventory)
				if err != nil {
					b.Fatal(err)
				}
				if audit.IntervalAssertionCount != uint64(intervalCount) ||
					audit.ProjectionMappingAuthentication != ProjectionMappedFromCanonicalValidityEndpointsV1 {
					b.Fatalf("unexpected endpoint replay audit: %+v", audit)
				}
			}
		})
	}
}
