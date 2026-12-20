package temporalrange

import (
	"errors"
	"fmt"
)

const (
	maxRFC9162InclusionProofNodesV1   = 64
	maxRFC9162ConsistencyProofNodesV1 = 65
)

var (
	ErrRFC9162EmptyTree           = errors.New("RFC 9162 inclusion proof cannot target an empty tree")
	ErrRFC9162LeafIndexOutOfRange = errors.New("RFC 9162 inclusion leaf index is outside the declared tree")
	ErrRFC9162TreeSizeRegression  = errors.New("RFC 9162 consistency new tree is smaller than old tree")
	ErrRFC9162ProofTooLong        = errors.New("RFC 9162 proof exceeds the bounded path length")
	ErrRFC9162EmptyConsistency    = errors.New("RFC 9162 non-trivial consistency proof is empty")
	ErrRFC9162MalformedProof      = errors.New("RFC 9162 proof path is malformed")
	ErrRFC9162RootMismatch        = errors.New("RFC 9162 computed root does not match expected root")
)

// VerifyRFC9162InclusionProofV1 verifies one leaf under a supplied RFC 9162
// root. The root must be authenticated by a separate checkpoint/trust layer.
func VerifyRFC9162InclusionProofV1(
	entry []byte,
	leafIndex uint64,
	treeSize uint64,
	proof [][32]byte,
	expectedRoot [32]byte,
) error {
	return VerifyRFC9162InclusionHashV1(
		rfc9162LeafHashV1(entry), leafIndex, treeSize, proof, expectedRoot,
	)
}

// VerifyRFC9162InclusionHashV1 verifies an already-computed RFC 9162 leaf hash.
func VerifyRFC9162InclusionHashV1(
	leafHash [32]byte,
	leafIndex uint64,
	treeSize uint64,
	proof [][32]byte,
	expectedRoot [32]byte,
) error {
	if treeSize == 0 {
		return ErrRFC9162EmptyTree
	}
	if leafIndex >= treeSize {
		return ErrRFC9162LeafIndexOutOfRange
	}
	if len(proof) > maxRFC9162InclusionProofNodesV1 {
		return ErrRFC9162ProofTooLong
	}

	fn := leafIndex
	sn := treeSize - 1
	root := leafHash
	for _, sibling := range proof {
		if sn == 0 {
			return ErrRFC9162MalformedProof
		}
		if fn&1 == 1 || fn == sn {
			root = rfc9162NodeHashV1(sibling, root)
			if fn&1 == 0 {
				for fn != 0 && fn&1 == 0 {
					fn >>= 1
					sn >>= 1
				}
			}
		} else {
			root = rfc9162NodeHashV1(root, sibling)
		}
		fn >>= 1
		sn >>= 1
	}
	if sn == 0 && root == expectedRoot {
		return nil
	}
	return ErrRFC9162RootMismatch
}

// VerifyRFC9162ConsistencyProofV1 verifies that newRoot is an append-only
// extension of oldRoot. It does not authenticate either supplied root.
func VerifyRFC9162ConsistencyProofV1(
	oldSize uint64,
	newSize uint64,
	oldRoot [32]byte,
	newRoot [32]byte,
	proof [][32]byte,
) error {
	if oldSize > newSize {
		return ErrRFC9162TreeSizeRegression
	}
	if len(proof) > maxRFC9162ConsistencyProofNodesV1 {
		return ErrRFC9162ProofTooLong
	}

	emptyRoot := sha256EmptyV1()
	if oldSize == 0 {
		if len(proof) == 0 && oldRoot == emptyRoot {
			return nil
		}
		return ErrRFC9162RootMismatch
	}
	if oldSize == newSize {
		if len(proof) == 0 && oldRoot == newRoot {
			return nil
		}
		return ErrRFC9162RootMismatch
	}
	if len(proof) == 0 {
		return ErrRFC9162EmptyConsistency
	}

	path := make([][32]byte, 0, len(proof)+1)
	if oldSize&(oldSize-1) == 0 {
		path = append(path, oldRoot)
	}
	path = append(path, proof...)

	fn := oldSize - 1
	sn := newSize - 1
	for fn&1 == 1 {
		fn >>= 1
		sn >>= 1
	}
	if len(path) == 0 {
		return ErrRFC9162EmptyConsistency
	}
	firstRoot := path[0]
	secondRoot := path[0]
	for _, sibling := range path[1:] {
		if sn == 0 {
			return ErrRFC9162MalformedProof
		}
		if fn&1 == 1 || fn == sn {
			firstRoot = rfc9162NodeHashV1(sibling, firstRoot)
			secondRoot = rfc9162NodeHashV1(sibling, secondRoot)
			if fn&1 == 0 {
				for fn != 0 && fn&1 == 0 {
					fn >>= 1
					sn >>= 1
				}
			}
		} else {
			secondRoot = rfc9162NodeHashV1(secondRoot, sibling)
		}
		fn >>= 1
		sn >>= 1
	}
	if sn == 0 && firstRoot == oldRoot && secondRoot == newRoot {
		return nil
	}
	return fmt.Errorf("%w", ErrRFC9162RootMismatch)
}

func sha256EmptyV1() [32]byte {
	return rfc9162TreeHashV1(nil)
}
