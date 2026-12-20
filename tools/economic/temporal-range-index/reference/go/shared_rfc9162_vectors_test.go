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
