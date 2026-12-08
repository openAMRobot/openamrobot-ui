#!/usr/bin/env python3
"""Reject line-start conflict markers in tracked text (Git's binary detection)."""
import argparse
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    try:
        result = subprocess.run(
            ["git", "-C", str(args.repo), "grep", "--no-color", "-n", "-I",
             "-e", "^<<<<<<<", "-e", "^>>>>>>>", "--"],
            capture_output=True, text=True, encoding="utf-8", errors="replace",
            check=False,
        )
    except OSError as error:
        print(f"Conflict-marker scan could not run: {error}", file=sys.stderr)
        return 2
    if result.returncode == 0:
        print("Conflict markers found in tracked text:", file=sys.stderr)
        print(result.stdout, end="", file=sys.stderr)
        return 1
    if result.returncode != 1:
        print(f"Conflict-marker scan failed: {result.stderr}", file=sys.stderr)
        return 2
    print("No line-start conflict markers in tracked text.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
