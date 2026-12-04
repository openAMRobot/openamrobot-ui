#!/usr/bin/env python3
"""Compare a fresh frontend build with the staged or installed ROS payload.

Only the package's root README.md scaffold is excluded. No ROS imports.
Installed asset symlinks are followed; directory cycles fail explicitly.
"""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import sys


class BundleError(ValueError):
    pass


def inventory(folder):
    root = Path(folder).resolve()
    if not root.is_dir():
        raise BundleError(f"Bundle directory missing: {folder}")
    files = {}

    def visit(directory, ancestors):
        real = directory.resolve()
        if real in ancestors:
            raise BundleError("Bundle contains a directory symlink cycle")
        for child in sorted(directory.iterdir()):
            if child.is_dir():
                visit(child, ancestors | {real})
            elif child.is_file():
                name = child.relative_to(root).as_posix()
                if name != "README.md":
                    files[name] = hashlib.sha256(child.read_bytes()).hexdigest()
            else:
                raise BundleError(f"Unreadable or broken bundle asset: {child.name}")

    visit(root, set())
    for required in ("index.html", "asset-manifest.json"):
        if required not in files or not (root / required).stat().st_size:
            raise BundleError(f"Bundle missing nonempty {required}")
    try:
        manifest = json.loads((root / "asset-manifest.json").read_text(encoding="utf-8"))
        declared = manifest["files"]
        if not isinstance(declared, dict) or "main.js" not in declared:
            raise BundleError("Manifest must declare main.js")
        values = list(declared.values())
        entrypoints = manifest.get("entrypoints", [])
        if not isinstance(entrypoints, list):
            raise BundleError("Manifest entrypoints must be a list")
        for value in values + entrypoints:
            if not isinstance(value, str) or not value or any(c in value for c in ("\\", "\x00", ":", "?", "#")) or value.startswith("//"):
                raise BundleError("Manifest contains an unsafe asset path")
            relative = PurePosixPath(value.lstrip("/"))
            if ".." in relative.parts or relative.as_posix() not in files:
                raise BundleError(f"Manifest asset missing or unsafe: {value}")
    except (OSError, json.JSONDecodeError, UnicodeError, KeyError, TypeError) as error:
        raise BundleError("Unreadable frontend asset manifest") from error
    return files


def compare(expected, actual):
    wanted, found = inventory(expected), inventory(actual)
    missing = sorted(wanted.keys() - found.keys())
    extra = sorted(found.keys() - wanted.keys())
    changed = sorted(name for name in wanted.keys() & found.keys() if wanted[name] != found[name])
    if missing or extra or changed:
        raise BundleError(f"Frontend bundle drift: missing={missing}, extra={extra}, changed={changed}")
    digest = hashlib.sha256(json.dumps(wanted, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    return {"files_verified": len(wanted), "payload_sha256": digest}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expected", required=True, help="Fresh web/build from this workflow checkout")
    parser.add_argument("--actual", required=True, help="Staged or installed app directory")
    parser.add_argument("--json", help="Write a comparison receipt")
    args = parser.parse_args(argv)
    try:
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
