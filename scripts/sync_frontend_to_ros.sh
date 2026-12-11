#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WEB_BUILD_DIR="${REPO_ROOT}/web/build"

ROS_APP_DIR="${REPO_ROOT}/ros2/src/openamr_ui_package/openamr_ui_package/static/app"

if [ ! -f "${WEB_BUILD_DIR}/index.html" ]; then
  echo "ERROR: web build not found: ${WEB_BUILD_DIR}"
  echo "Run: bash scripts/build_frontend.sh"
  exit 1
fi

BUILD_COMMIT="${OPENAMR_UI_COMMIT:-$(git -C "${REPO_ROOT}" rev-parse HEAD)}"
python3 "${REPO_ROOT}/scripts/check_frontend_bundle.py" \
  --expected "${WEB_BUILD_DIR}" --stamp-commit "${BUILD_COMMIT}"

mkdir -p "${ROS_APP_DIR}"

echo "[sync] Cleaning existing ROS package React build..."
find "${ROS_APP_DIR}" -mindepth 1 ! -name README.md -exec rm -rf {} +

echo "[sync] Copying full React build into ROS2 package static/app/ ..."
cp -a "${WEB_BUILD_DIR}/." "${ROS_APP_DIR}/"

python3 "${REPO_ROOT}/scripts/check_frontend_bundle.py" \
  --expected "${WEB_BUILD_DIR}" --actual "${ROS_APP_DIR}"

echo "[sync] OK: Synced frontend build to ${ROS_APP_DIR}"
