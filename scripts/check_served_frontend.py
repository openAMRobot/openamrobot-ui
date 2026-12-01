#!/usr/bin/env python3
"""Read-only Flask test-client check of the installed UI's actual asset routes."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from urllib.parse import quote

from check_frontend_bundle import BundleError, compare, inventory


def verify_served(expected, app):
    files = inventory(expected)
    client = app.test_client()
    for name, digest in sorted(files.items()):
        if name.startswith("api/"):
            raise BundleError("Frontend payload collides with backend API routes")
        response = client.get("/" if name == "index.html" else "/" + quote(name, safe="/"))
        if response.status_code != 200 or hashlib.sha256(response.data).hexdigest() != digest:
            raise BundleError(f"Served frontend differs from fresh build: {name} (HTTP {response.status_code})")
    return {"files_served_verified": len(files)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--expected", required=True)
    parser.add_argument("--json", required=True)
    args = parser.parse_args()
    try:
        # Import the installed backend, without starting ROS nodes or a server.
        from openamr_ui_package import flask_app
        compare(args.expected, flask_app.REACT_BUILD_DIR)
        result = verify_served(args.expected, flask_app.app)
        target = Path(args.json)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        print(f"Installed Flask serves {result['files_served_verified']} exact frontend files")
        return 0
    except (BundleError, OSError, ImportError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
