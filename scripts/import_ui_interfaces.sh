#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
destination="${repo_root}/ros2/src/openamrobot-interfaces"
revision=50ed777be7990edbd3465f33fd97a158e7e3b88b

if [[ -e "$destination" || -L "$destination" ]]; then
  echo "Interface source already exists at $destination" >&2
  exit 1
fi

scratch="$(mktemp -d)"
trap 'rm -rf -- "$scratch"' EXIT
git init -q "$scratch/repo"
git -C "$scratch/repo" fetch -q --depth 1 https://github.com/openAMRobot/openamrobot-interfaces.git "$revision"
test "$(git -C "$scratch/repo" rev-parse FETCH_HEAD)" = "$revision"
git -C "$scratch/repo" checkout -q --detach FETCH_HEAD
test -f "$scratch/repo/ros2/openamr_ui_msgs/package.xml"
mkdir "$destination"
cp -R "$scratch/repo/ros2/openamr_ui_msgs" "$destination/"
