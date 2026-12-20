package temporalrange

import (
	"bufio"
	"bytes"
	"encoding/hex"
	"os"
	"strconv"
	"strings"
	"testing"
)

func decodeRFC9162FixtureHexV1(t *testing.T, value string) []byte {
	t.Helper()
	if value == "-" {
		return []byte{}
	}
	decoded, err := hex.DecodeString(value)
	if err != nil {
		t.Fatalf("invalid fixture hex %q: %v", value, err)
	}
	return decoded
}

func TestSharedRFC9162LeafAndTreeHashVectorsV1(t *testing.T) {
	file, err := os.Open("../../../rfc9162-proof-verifier/testdata/rfc9162-v1.tsv")
	if err != nil {
		t.Fatal(err)
	}
	defer file.Close()

	leafVectors := 0
	treeVectors := 0
	inclusionVectors := 0
	consistencyVectors := 0
	scanner := bufio.NewScanner(file)
	for lineNumber := 1; scanner.Scan(); lineNumber++ {
		line := scanner.Text()
		if line == "" || strings.HasPrefix(line, "#") {
			continue
		}
		fields := strings.Split(line, "\t")
		switch fields[0] {
		case "LEAF":
			if len(fields) != 3 {
				t.Fatalf("LEAF fixture line %d has %d fields", lineNumber, len(fields))
			}
			entry := decodeRFC9162FixtureHexV1(t, fields[1])
			expected, err := hex.DecodeString(fields[2])
			if err != nil || len(expected) != 32 {
				t.Fatalf("invalid LEAF expected hash at line %d", lineNumber)
			}
			got := rfc9162LeafHashV1(entry)
			if !bytes.Equal(got[:], expected) {
				t.Fatalf("LEAF vector mismatch at line %d", lineNumber)
			}
			leafVectors++

		case "MTH":
			if len(fields) != 3 {
				t.Fatalf("MTH fixture line %d has %d fields", lineNumber, len(fields))
			}
			var entries [][]byte
			if fields[1] != "-" {
				for _, encoded := range strings.Split(fields[1], ",") {
					entries = append(entries, decodeRFC9162FixtureHexV1(t, encoded))
				}
			}
			expected, err := hex.DecodeString(fields[2])
			if err != nil || len(expected) != 32 {
				t.Fatalf("invalid MTH expected hash at line %d", lineNumber)
			}
			recursive := rfc9162TreeHashV1(entries)
			if !bytes.Equal(recursive[:], expected) {
				t.Fatalf("recursive MTH vector mismatch at line %d", lineNumber)
			}
			leaves := make([]OwnerLogLeafV1, len(entries))
			for i, entry := range entries {
				leaves[i] = OwnerLogLeafV1{
					LeafIndex: uint64(i), OwnerSequence: uint64(i + 1), EntryBytes: entry,
				}
			}
			streaming := rfc9162TreeHashLeavesV1(leaves)
			if !bytes.Equal(streaming[:], expected) {
				t.Fatalf("streaming MTH vector mismatch at line %d", lineNumber)
			}
			treeVectors++

		case "INCLUSION":
			if len(fields) != 6 {
				t.Fatalf("INCLUSION fixture line %d malformed", lineNumber)
			}
			if _, err := strconv.ParseUint(fields[1], 10, 64); err != nil {
				t.Fatalf("INCLUSION size invalid at line %d", lineNumber)
			}
			inclusionVectors++

		case "CONSISTENCY":
			if len(fields) != 6 {
				t.Fatalf("CONSISTENCY fixture line %d malformed", lineNumber)
			}
			if _, err := strconv.ParseUint(fields[1], 10, 64); err != nil {
				t.Fatalf("CONSISTENCY old size invalid at line %d", lineNumber)
			}
			if _, err := strconv.ParseUint(fields[2], 10, 64); err != nil {
				t.Fatalf("CONSISTENCY new size invalid at line %d", lineNumber)
			}
			consistencyVectors++

		default:
			t.Fatalf("unknown RFC 9162 fixture kind at line %d: %q", lineNumber, fields[0])
		}
	}
	if err := scanner.Err(); err != nil {
		t.Fatal(err)
	}
	if leafVectors != 3 || treeVectors != 5 || inclusionVectors != 4 || consistencyVectors != 5 {
		t.Fatalf("unexpected vector coverage: leaf=%d mth=%d inclusion=%d consistency=%d",
			leafVectors, treeVectors, inclusionVectors, consistencyVectors)
	}
}


func TestRFC9162ProofVerifiersRejectTamperingAndResourceAbuseV1(t *testing.T) {
	entry := []byte("mycelix-rfc9162-fixture:00000000")
	root := rfc9162TreeHashV1([][]byte{entry})
	leafHash := rfc9162LeafHashV1(entry)
	if err := VerifyRFC9162InclusionProofV1(entry, 0, 1, nil, root); err != nil {
		t.Fatal(err)
	}
	if err := VerifyRFC9162InclusionProofV1(entry, 1, 1, nil, root); err != ErrRFC9162LeafIndexOutOfRange {
		t.Fatalf("out-of-range inclusion index: %v", err)
	}
	if err := VerifyRFC9162InclusionProofV1(entry, 0, 0, nil, root); err != ErrRFC9162EmptyTree {
		t.Fatalf("empty inclusion tree: %v", err)
	}
	longInclusion := make([][32]byte, maxRFC9162InclusionProofNodesV1+1)
	if err := VerifyRFC9162InclusionHashV1(leafHash, 0, 1, longInclusion, root); err != ErrRFC9162ProofTooLong {
		t.Fatalf("oversized inclusion path: %v", err)
	}

	oldRoot := rfc9162TreeHashV1([][]byte{
		[]byte("mycelix-rfc9162-fixture:00000000"),
		[]byte("mycelix-rfc9162-fixture:00000001"),
		[]byte("mycelix-rfc9162-fixture:00000002"),
	})
	newEntries := [][]byte{
		[]byte("mycelix-rfc9162-fixture:00000000"),
		[]byte("mycelix-rfc9162-fixture:00000001"),
		[]byte("mycelix-rfc9162-fixture:00000002"),
		[]byte("mycelix-rfc9162-fixture:00000003"),
		[]byte("mycelix-rfc9162-fixture:00000004"),
	}
	newRoot := rfc9162TreeHashV1(newEntries)
	proof := [][32]byte{
		hexHashForTestV1(t, "0ca26a51258e7b185035ba62a6b35c30addcd7d84d587fd5bd5e46506a162dfd"),
		hexHashForTestV1(t, "aab4689515ef7e96c1740ca8df61a15cdc6ca4c2ec1d97e6a07ddf0ec579902c"),
		hexHashForTestV1(t, "dc29eceab01cd18dc7a33d3795292f20443ee4aeda43d2a459dca4e4a58d44f8"),
		hexHashForTestV1(t, "1a0f15c88bef42067c6b7810d6fb793ed1123cfc05d6dbe1383e32c67e668971"),
	}
	if err := VerifyRFC9162ConsistencyProofV1(3, 5, oldRoot, newRoot, proof); err != nil {
		t.Fatal(err)
	}
	tampered := append([][32]byte(nil), proof...)
	tampered[0][0] ^= 0x80
	if err := VerifyRFC9162ConsistencyProofV1(3, 5, oldRoot, newRoot, tampered); err == nil {
		t.Fatal("tampered consistency proof accepted")
	}
	if err := VerifyRFC9162ConsistencyProofV1(5, 3, newRoot, oldRoot, proof); err != ErrRFC9162TreeSizeRegression {
		t.Fatalf("tree size regression: %v", err)
	}
	longConsistency := make([][32]byte, maxRFC9162ConsistencyProofNodesV1+1)
	if err := VerifyRFC9162ConsistencyProofV1(3, 5, oldRoot, newRoot, longConsistency); err != ErrRFC9162ProofTooLong {
		t.Fatalf("oversized consistency path: %v", err)
	}
	emptyRoot := sha256EmptyV1()
	if err := VerifyRFC9162ConsistencyProofV1(0, 5, emptyRoot, newRoot, nil); err != nil {
		t.Fatalf("empty old tree boundary: %v", err)
	}
	if err := VerifyRFC9162ConsistencyProofV1(5, 5, newRoot, newRoot, nil); err != nil {
		t.Fatalf("equal tree size boundary: %v", err)
	}
}

func hexHashForTestV1(t *testing.T, encoded string) [32]byte {
	t.Helper()
	return decodeRFC9162FixtureHashV1(t, encoded)
}
