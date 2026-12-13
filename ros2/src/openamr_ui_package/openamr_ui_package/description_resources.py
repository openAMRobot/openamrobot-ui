"""Bounded description resources; no ROS imports or arbitrary package access."""
from pathlib import Path, PurePosixPath

DESCRIPTION_PACKAGES = ("openamrobot_description", "openamrobot_upperbody_description", "openarm_description")

def asset_path(roots, filename):
    if not isinstance(filename, str) or "\\" in filename or "\x00" in filename:
        return None
    parts = PurePosixPath(filename).parts
    if not parts or filename.startswith("/") or ".." in parts:
        return None
    package = "openamrobot_description"
    if parts[0] == "packages":
        if len(parts) < 3:
            return None
        package, parts = parts[1], parts[2:]
    if package not in DESCRIPTION_PACKAGES or package not in roots:
        return None
    root = Path(roots[package]).resolve()
    # Installed package shares are trusted inputs. Colcon --symlink-install
    # links their resources back into src/, so containment is lexical: reject
    # unsafe URL components above, but do not resolve the installed symlink.
    target = root.joinpath(*parts)
    if not target.is_relative_to(root) or not target.is_file():
        return None
    return target
