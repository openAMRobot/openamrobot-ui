# Digital twin UI

Build and stage the frontend, then build and source the UI ROS overlay with
the platform simulation workspace. The opt-in Twin e2e workflow pins the
platform to the merge of openamr-platform-sw #90 and documents the full
Linux and ROS Jazzy setup.

```bash
ros2 launch openamr_ui_bringup twin.launch.py
```

Open http://127.0.0.1:5050. The default profile starts the platform simulator
with docking disabled. Use `stack:=none` to attach to an existing twin or
`stack:=build1` with the upperbody Build 1 simulation workspace sourced.

Flask and rosbridge bind to loopback by default. A wider rosbridge bind
requires an explicit `bridge_address` and `bridge_exposure_reason`. The twin
has a narrower bridge policy than the main UI and manual drive is off by
default. The main UI allowlist test checks classification for both profiles.

Twin e2e runs on demand and is separate from required CI. It verifies
the installed and served frontend against the fresh build, captures the
simulation graph and runs the browser flow from the Map page at `/`.
The workflow uploads the run evidence. This covers simulation only.
