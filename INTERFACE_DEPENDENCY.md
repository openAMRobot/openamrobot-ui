# Interface Dependencies

The UI workspace depends on `openamr_ui_msgs` from `openamrobot-interfaces`.

## Canonical Source

For RC.2, `openamr_ui_msgs` is provided exclusively by the shared interface package:
- Repository: https://github.com/openAMRobot/openamrobot-interfaces
- Path: `ros2/openamr_ui_msgs`

This contract change (RC.2) removes the duplicate local copy.

## Build Requirements

### Standalone UI build (scripts/build_ros.sh)
Requires the canonical interfaces package installed or available as an underlay:
```bash
# Option 1: Include in the workspace
bash scripts/import_ui_interfaces.sh

# Option 2: Use as an underlay (source install first)
source /opt/ros/jazzy/setup.bash
source ~/openamrobot-interfaces/install/setup.bash  # or deployed location
./scripts/build_ros.sh
```

### Docker build
CI and Docker import only `openamr_ui_msgs` at [50ed777](https://github.com/openAMRobot/openamrobot-interfaces/commit/50ed777be7990edbd3465f33fd97a158e7e3b88b) into the UI workspace before building.

## Import Verification

Waypoint exchange tests verify that the browser and Python consumers use the same message types from the canonical source.
