package compiler

import (
	"fmt"
	"testing"
)

func BenchmarkMinimizeEvidenceExact(b *testing.B) {
	for _, candidateCount := range []int{8, 12, 16} {
		b.Run(fmt.Sprintf("candidates_%02d", candidateCount), func(b *testing.B) {
			children := make([]ObligationNode, candidateCount)
			candidates := make([]Candidate, candidateCount)
			for i := 0; i < candidateCount; i++ {
				id := fmt.Sprintf("obligation-%02d", i)
				children[i] = ObligationNode{ID: fmt.Sprintf("node-%02d", i), Kind: Atom, ObligationID: id}
				candidates[i] = candidate(fmt.Sprintf("candidate-%02d", i), []string{id}, uint64(i+1))
			}
			root := ObligationNode{ID: "root", Kind: All, Children: children}
			ctx := testContext()
			ctx.MaxSubsets = uint64(1) << uint(candidateCount)
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				if _, err := MinimizeEvidence(root, candidates, ctx); err != nil {
					b.Fatal(err)
				}
			}
		})
	}
}
