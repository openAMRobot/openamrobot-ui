#!/usr/bin/env python3
"""Compare a fresh frontend build with the staged or installed ROS payload.

Only the package's root README.md scaffold is excluded. No ROS imports.
Installed asset symlinks are followed; directory cycles fail explicitly.
"""
import argparse
import importlib.util
import json
from pathlib import Path
import sys

# Load the shared inventory without shadowing the installed ROS package used
# by check_served_frontend.py.
_source = Path(__file__).resolve().parents[1] / "ros2/src/openamr_ui_package"
_spec = importlib.util.spec_from_file_location(
    "frontend_bundle", _source / "openamr_ui_package/frontend_bundle.py"
)
_bundle = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_bundle)
BundleError = _bundle.BundleError
compare = _bundle.compare
inventory = _bundle.inventory
write_build_info = _bundle.write_build_info
verify_build_info = _bundle.verify_build_info


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expected", required=True, help="Fresh web/build from this workflow checkout")
    parser.add_argument("--actual", help="Staged or installed app directory")
    parser.add_argument("--stamp-commit", help="Write build-info.json into the fresh build")
    parser.add_argument("--json", help="Write a comparison receipt")
    args = parser.parse_args(argv)
    if bool(args.actual) == bool(args.stamp_commit):
        parser.error("provide either --actual or --stamp-commit")
    try:
        if args.stamp_commit:
            write_build_info(args.expected, args.stamp_commit)
            return 0
        result = compare(args.expected, args.actual)
        if args.json:
            receipt = Path(args.json)
            receipt.parent.mkdir(parents=True, exist_ok=True)
            receipt.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        print(f"Frontend bundle matches: {result['files_verified']} files, payload SHA-256 {result['payload_sha256']}")
        return 0
    except (BundleError, OSError) as error:
        print(f"ERROR: {error}. Rebuild frontend, sync it, then rebuild the ROS package.", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
