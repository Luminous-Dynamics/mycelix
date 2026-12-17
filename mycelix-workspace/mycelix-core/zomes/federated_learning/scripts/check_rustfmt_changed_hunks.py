#!/usr/bin/env python3
"""Check Rustfmt only where this change edits Rust source.

The FL zome workspace contains legacy files with pre-existing formatting drift.
A whole-file rustfmt check would fail on untouched lines and force unrelated
reformatting. This checker formats every changed Rust file, then fails only when
Rustfmt would change a line in a PR-added/replaced hunk (plus nearby context).

No third-party Python packages are required.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from difflib import SequenceMatcher
from pathlib import Path


def run_git(*args: str) -> str:
    result = subprocess.run(
        ["git", *args],
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        raise RuntimeError(result.stderr.strip() or f"git {' '.join(args)} failed")
    return result.stdout


def changed_rust_files(base: str, head: str) -> list[str]:
    output = run_git(
        "diff",
        "--name-only",
        "--diff-filter=ACMRT",
        base,
        head,
        "--",
        "*.rs",
    )
    return sorted(line for line in output.splitlines() if line.endswith(".rs"))


def changed_line_mask(base_text: str, head_text: str, context: int = 0) -> set[int]:
    """Return zero-based current-file lines changed from base, with context."""
    base_lines = base_text.splitlines()
    head_lines = head_text.splitlines()
    matcher = SequenceMatcher(a=base_lines, b=head_lines, autojunk=False)
    mask: set[int] = set()
    for tag, _i1, _i2, j1, j2 in matcher.get_opcodes():
        if tag == "equal":
            continue
        # For pure deletions, j1 == j2. Include the neighboring line(s), since
        # removing a line can change formatting of an adjacent expression.
        start = max(0, j1 - context)
        end = min(len(head_lines), max(j2, j1 + 1) + context)
        mask.update(range(start, end))
    return mask


def rustfmt_output(path: str) -> str:
    result = subprocess.run(
        [
            "rustfmt",
            "--edition",
            "2024",
            "--config",
            "skip_children=true",
            "--emit",
            "stdout",
            path,
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        raise RuntimeError(
            f"rustfmt could not parse {path}: {result.stderr.strip()}"
        )
    output = result.stdout
    # rustfmt --emit stdout prefixes a filename header followed by a blank line.
    # Strip it before comparing source lines, otherwise the synthetic header can
    # shift the diff and falsely overlap a touched first-page hunk.
    output_lines = output.splitlines()
    if output_lines and output_lines[0].endswith(":"):
        output = "\n".join(output_lines[2:]) + ("\n" if result.stdout.endswith("\n") else "")
    return output


def formatting_diffs_in_changed_hunks(
    current_text: str,
    formatted_text: str,
    changed_mask: set[int],
    context: int = 0,
) -> list[tuple[int, int]]:
    current_lines = current_text.splitlines()
    formatted_lines = formatted_text.splitlines()
    matcher = SequenceMatcher(a=current_lines, b=formatted_lines, autojunk=False)
    offending: list[tuple[int, int]] = []
    for tag, i1, i2, _j1, _j2 in matcher.get_opcodes():
        if tag == "equal":
            continue
            # Restrict the gate to current-file lines actually changed in this PR.
        start = max(0, i1 - context)
        end = min(len(current_lines), max(i2, i1 + 1) + context)
        overlap = sorted(line for line in changed_mask if start <= line < end)
        if overlap:
            offending.append((overlap[0] + 1, overlap[-1] + 1))
    return offending


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--base", required=True, help="Base commit SHA")
    parser.add_argument("--head", default="HEAD", help="Head ref (default: HEAD)")
    args = parser.parse_args()

    try:
        files = changed_rust_files(args.base, args.head)
        if not files:
            print("No changed Rust files; formatting gate is not applicable.")
            return 0

        failures: list[str] = []
        for path in files:
            base_text = run_git("show", f"{args.base}:{path}")
            current_text = Path(path).read_text(encoding="utf-8")
            mask = changed_line_mask(base_text, current_text)
            formatted = rustfmt_output(path)
            offending = formatting_diffs_in_changed_hunks(current_text, formatted, mask)
            if offending:
                rendered = ", ".join(
                    f"{start}" if start == end else f"{start}-{end}"
                    for start, end in offending
                )
                failures.append(f"{path}: Rustfmt would change modified lines near {rendered}")
                current_lines = current_text.splitlines()
                formatted_lines = formatted.splitlines()
                matcher = SequenceMatcher(a=current_lines, b=formatted_lines, autojunk=False)
                for tag, i1, i2, j1, j2 in matcher.get_opcodes():
                    if tag == "equal":
                        continue
                    start = max(0, i1 - 2)
                    end = min(len(current_lines), max(i2, i1 + 1) + 2)
                    if not any(start <= line < end for line in mask):
                        continue
                    print(f"FORMAT-DIFF {path}:{i1 + 1}", file=sys.stderr)
                    for line in current_lines[start:end]:
                        print(f"  < {line}", file=sys.stderr)
                    for line in formatted_lines[max(0, j1 - 2):min(len(formatted_lines), max(j2, j1 + 1) + 2)]:
                        print(f"  > {line}", file=sys.stderr)
            else:
                print(f"PASS {path}: changed Rust hunks are rustfmt-clean")

        if failures:
            print("\nRustfmt failures in changed hunks:", file=sys.stderr)
            for failure in failures:
                print(f"  - {failure}", file=sys.stderr)
            return 1

        print(f"PASS: {len(files)} changed Rust file(s) have rustfmt-clean modified hunks.")
        print("Note: pre-existing formatting outside this change is intentionally not rewritten.")
        return 0
    except Exception as exc:  # Fail closed on missing base, parse errors, or tool errors.
        print(f"ERROR: changed-hunk rustfmt check failed closed: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
