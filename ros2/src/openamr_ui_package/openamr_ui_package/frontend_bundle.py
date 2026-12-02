"""Inventory and verify frontend bytes in the build tree and ROS installation."""
import hashlib
import json
from pathlib import Path, PurePosixPath
import re
import tempfile


BUILD_INFO = "build-info.json"


class BundleError(ValueError):
    pass


def inventory(folder, *, include_build_info=True):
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
                if name != "README.md" and (include_build_info or name != BUILD_INFO):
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
    digest = payload_digest(wanted)
    return {"files_verified": len(wanted), "payload_sha256": digest}


def payload_digest(files):
    serialized = json.dumps(files, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(serialized).hexdigest()


def write_build_info(folder, commit):
    if not re.fullmatch(r"[a-f0-9]{40}", commit):
        raise BundleError("Build info requires a full Git commit SHA")
    files = inventory(folder, include_build_info=False)
    info = {"commit": commit, "content_sha256": payload_digest(files)}
    target = Path(folder) / BUILD_INFO
    with tempfile.NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=target.parent.parent, delete=False
    ) as handle:
        temporary = Path(handle.name)
        try:
            json.dump(info, handle, sort_keys=True)
            handle.write("\n")
        except BaseException:
            handle.close()
            temporary.unlink(missing_ok=True)
            raise
    try:
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)


def verify_build_info(folder):
    try:
        info = json.loads((Path(folder) / BUILD_INFO).read_text(encoding="utf-8"))
        commit = info["commit"]
        if not isinstance(commit, str) or not re.fullmatch(r"[a-f0-9]{40}", commit):
            raise BundleError("Invalid frontend build commit")
        files = inventory(folder)
        content_digest = payload_digest({name: digest for name, digest in files.items() if name != BUILD_INFO})
        if info["content_sha256"] != content_digest:
            raise BundleError("Frontend payload differs from its build info")
    except (OSError, UnicodeError, json.JSONDecodeError, KeyError, TypeError) as error:
        raise BundleError("No readable frontend build info") from error
    return {"ok": True, "commit": commit, "payload_sha256": payload_digest(files)}
