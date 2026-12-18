#!/usr/bin/env python3
"""Decode the public gzip+base64 IPB-S16 JSONL fixture."""
import argparse
import base64
import gzip
from pathlib import Path

def main():
    p=argparse.ArgumentParser()
    p.add_argument("encoded",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args()
    raw=base64.b64decode(args.encoded.read_text(encoding="ascii").strip(),validate=True)
    data=gzip.decompress(raw)
    # Fail closed on malformed JSONL before writing it.
    import json
    rows=[json.loads(line) for line in data.decode("utf-8").splitlines() if line.strip()]
    if len(rows)!=22 or len({row["case_id"] for row in rows})!=22:
        raise SystemExit("unexpected case count or duplicate case IDs")
    args.output.write_bytes(data)
    print(f"decoded {len(rows)} cases to {args.output}")

if __name__=="__main__":
    main()
