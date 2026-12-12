#!/usr/bin/env python3
"""Inject and restore three faults in a CI-installed UI (no ROS/hardware calls)."""
import argparse
import json
from pathlib import Path
import subprocess
import sys


def probe(expected, actual):
    command = [sys.executable, str(Path(__file__).with_name("check_frontend_bundle.py")), "--expected", str(expected), "--actual", str(actual)]
    subprocess.run(command, check=True)
    index = actual / "index.html"
    original = index.read_bytes()
    backup = actual.parent / "issue59-index-backup.html"
    extra = actual / "static/js/issue59-obsolete.js"
    if backup.exists() or backup.is_symlink() or extra.exists() or extra.is_symlink():
        raise RuntimeError("Fault-control paths already exist; refusing to overwrite them")
    results = {}

    def rejected(name, reason):
        result = subprocess.run(command, capture_output=True, text=True)
        if result.returncode != 1 or reason not in result.stderr:
            raise RuntimeError(f"{name} fault was not rejected by the bundle guard")
        results[name] = "rejected"

    try:
        index.write_bytes(original + b"<!-- stale install -->")
        rejected("changed", "changed=")
    finally:
        index.write_bytes(original)
    try:
        index.rename(backup)
        rejected("missing", "missing nonempty index.html")
    finally:
        if backup.exists() or backup.is_symlink():
            backup.rename(index)
    try:
        extra.write_bytes(b"obsolete install asset")
        rejected("extra", "extra=")
    finally:
        extra.unlink(missing_ok=True)
    subprocess.run(command, check=True)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expected", required=True, type=Path)
    parser.add_argument("--actual", required=True, type=Path)
    parser.add_argument("--json", required=True, type=Path)
    args = parser.parse_args()
    result = probe(args.expected, args.actual)
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print("Installed-bundle fault controls: changed, missing and extra assets rejected; original restored")


if __name__ == "__main__":
    main()
