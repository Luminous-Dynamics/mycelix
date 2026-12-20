package correctioncone

import (
	"fmt"
	"testing"
)

func correctionConeBenchmarkFixture(
	b *testing.B,
	stepCount int,
	shape string,
) (Correction, []ReceiptRecord, []ExecutionStep) {
	b.Helper()
	oldReceipt := digestFixture("benchmark:receipt:old")
	correctionReceipt := digestFixture("benchmark:receipt:correction")
	receipts := []ReceiptRecord{
		{Digest: oldReceipt, OwnerRef: "owner:A", OwnerSequence: 1},
		{Digest: correctionReceipt, OwnerRef: "owner:A", OwnerSequence: 2},
	}
	correction := Correction{
		ReceiptDigest:            correctionReceipt,
		OwnerRef:                 "owner:A",
		OwnerSequence:            2,
		AcceptedFrontier:         frontier(2, 2),
		SupersededReceiptDigests: []string{oldReceipt},
		CausalDependencyDigests:  []string{oldReceipt},
	}
	steps := make([]ExecutionStep, stepCount)
	f0 := frontier(1, 1)
	for i := 0; i < stepCount; i++ {
		id := fmt.Sprintf("step-%08d", i)
		var parents []string
		if i > 0 {
			switch shape {
			case "chain":
				parents = []string{fmt.Sprintf("step-%08d", i-1)}
			case "fanout":
				parents = []string{"step-00000000"}
			case "mixed":
				if i < stepCount/2 {
					parents = []string{"step-00000000"}
				}
			default:
				b.Fatalf("unknown DAG shape %q", shape)
			}
		}
		var consumed []string
		if i == 0 {
			consumed = []string{oldReceipt}
		}
		steps[i] = stepFixture(id, f0, consumed, parents...)
	}
	return correction, receipts, steps
}

func BenchmarkCorrectionImpactConeV1(b *testing.B) {
	for _, count := range []int{1_000, 10_000, 100_000} {
		for _, shape := range []string{"chain", "fanout", "mixed"} {
			b.Run(fmt.Sprintf("%s/%d_steps", shape, count), func(b *testing.B) {
				correction, receipts, steps := correctionConeBenchmarkFixture(b, count, shape)
				b.ReportAllocs()
				b.ReportMetric(float64(count), "steps/op")
				b.ResetTimer()
				for i := 0; i < b.N; i++ {
					result, err := ComputeImpactCone(correction, receipts, steps)
					if err != nil {
						b.Fatal(err)
					}
					wantImpact := count
					if shape == "mixed" {
						wantImpact = count / 2
					}
					if len(result.ImpactStepIDs) != wantImpact {
						b.Fatalf("impact set has %d steps, want %d", len(result.ImpactStepIDs), wantImpact)
					}
					b.ReportMetric(float64(len(result.ImpactStepIDs)), "impacted/op")
					b.ReportMetric(float64(count-len(result.ImpactStepIDs)), "unaffected/op")
				}
			})
		}
	}
}


func BenchmarkValidatedExecutionGraphReuseV1(b *testing.B) {
	for _, count := range []int{1_000, 10_000, 100_000} {
		b.Run(fmt.Sprintf("mixed/%d_steps", count), func(b *testing.B) {
			correction, receipts, steps := correctionConeBenchmarkFixture(b, count, "mixed")
			graph, err := BuildValidatedExecutionGraphV1(graphContextFixture(2, 2), receipts, steps)
			if err != nil {
				b.Fatal(err)
			}
			b.ReportMetric(float64(count), "steps/op")
			b.Run("admission", func(b *testing.B) {
				b.ReportAllocs()
				b.ResetTimer()
				for i := 0; i < b.N; i++ {
					if _, err := BuildValidatedExecutionGraphV1(graphContextFixture(2, 2), receipts, steps); err != nil {
						b.Fatal(err)
					}
				}
			})
			b.Run("reused_graph_query", func(b *testing.B) {
				b.ReportAllocs()
				b.ResetTimer()
				for i := 0; i < b.N; i++ {
					result, err := graph.ComputeImpactCone(correction)
					if err != nil {
						b.Fatal(err)
					}
					if len(result.ImpactStepIDs) != count/2 {
						b.Fatalf("reused graph impact=%d want=%d", len(result.ImpactStepIDs), count/2)
					}
				}
			})
			b.Run("one_shot_build_plus_query", func(b *testing.B) {
				b.ReportAllocs()
				b.ResetTimer()
				for i := 0; i < b.N; i++ {
					result, err := ComputeImpactCone(correction, receipts, steps)
					if err != nil {
						b.Fatal(err)
					}
					if len(result.ImpactStepIDs) != count/2 {
						b.Fatalf("one-shot impact=%d want=%d", len(result.ImpactStepIDs), count/2)
					}
				}
			})
		})
	}
}
