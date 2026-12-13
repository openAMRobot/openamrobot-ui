# Interface Dependencies

The UI workspace depends on `openamr_ui_msgs` from `openamrobot-interfaces`.

## Canonical Source

After RC.2, `openamr_ui_msgs` is provided exclusively by the shared interface package:
- Repository: https://github.com/openAMRobot/openamrobot-interfaces
- Path: `ros2/openamr_ui_msgs`

This contract change (RC.2) removes the duplicate local copy.

## Build Requirements

### Standalone UI build (scripts/build_ros.sh)
Requires the canonical interfaces package installed or available as an underlay:
```bash
# Option 1: Include in the workspace
git clone https://github.com/openAMRobot/openamrobot-interfaces ros2/src/openamrobot-interfaces

# Option 2: Use as an underlay (source install first)
source /opt/ros/jazzy/setup.bash
source ~/openamrobot-interfaces/install/setup.bash  # or deployed location
./scripts/build_ros.sh
```

### Docker build
The Dockerfile should fetch openamrobot-interfaces as an underlay before building the UI ROS workspace.

## Import Verification

Waypoint exchange tests verify that the browser and Python consumers use the same message types from the canonical source.
