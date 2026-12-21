<div align="left">

# OpenAMRobot UI

**Browser dashboard for ROS 2 mobile robots.**

> [!TIP]
> **Join the team.** This repository is part of the OpenAMRobot track **Operator UI**. The web app people use to drive, teach and monitor the robot: maps, missions, camera views and teleoperation. Most tasks start in simulation, no hardware needed. Take a [good first issue](https://github.com/search?q=org%3AopenAMRobot+label%3A%22good+first+issue%22+state%3Aopen&type=issues), open a draft pull request, and grow from one issue to owning a module. A maintainer answers within two working days, and contributors are credited on the [Team page](https://botshare.ai/team).
>
> **[See all ten tracks →](https://botshare.ai/contribute)** · **[Contributing guide →](CONTRIBUTING.md)**

Mapping, manual driving, Nav2 goals, camera views, saved routes, visual programs,
missions, health diagnostics and recordings in one interface. No ROS tooling on the client.

[![CI](https://github.com/openAMRobot/openamrobot-ui/actions/workflows/ci.yml/badge.svg)](https://github.com/openAMRobot/openamrobot-ui/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/github/license/openAMRobot/openamrobot-ui)](LICENSE)
[![Node](https://img.shields.io/badge/node-18--20-339933?logo=node.js&logoColor=white)](web/package.json)
[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](docs/installation.md)

<a href="https://youtu.be/orwzcDPvAEs" target="_blank" rel="noopener noreferrer">
  <img src="https://img.youtube.com/vi/orwzcDPvAEs/maxresdefault.jpg" width="820" alt="OpenAMRobot UI feature tour: map, robot pose, joystick and telemetry in the browser">
</a>

**<a href="https://youtu.be/orwzcDPvAEs" target="_blank" rel="noopener noreferrer">▶ Watch the feature tour, with narration</a>**

[Quick start](#quick-start) · [Lessons](docs/lessons/README.md) · [Installation](docs/installation.md) · [Full platform release](https://github.com/openAMRobot/openamrobot-release/releases/latest)

</div>

---

**No robot? No problem.** Demo Mode runs the entire interface on browser-side sample
data, so you can explore every page without a robot or a ROS connection.

```bash
git clone https://github.com/openAMRobot/openamrobot-ui.git
cd openamrobot-ui
docker compose up --build
# open http://127.0.0.1:5050 and choose "Explore without a robot"
```

|  |  |
| --- | --- |
| 🗺️ **Map and drive** | Live map, robot pose, click-to-goal, joystick, docking, waypoints |
| 🧭 **Routes and missions** | Reusable waypoint sequences, schedules, multi-step missions |
| 🧩 **Visual programs** | Blockly blocks plus Voice Command backed by an Anthropic key |
| 📷 **See everything** | Camera streams, telemetry, battery, URDF model, live joint state |
| 🩺 **Health and history** | Topic freshness, lifecycle, diagnostics, metrics, events, rosbag replay |
| 🔌 **Extendable** | Add a panel, a device or a Blockly block. MIT licensed |

## Contents

- [Quick start](#quick-start)
- [Requirements](#requirements)
- [Installation](#installation)
- [Main pages](#main-pages)
- [Architecture](#architecture)
- [Security and access](#security-and-access)
- [Data and backups](#data-and-backups)
- [Documentation](#documentation)
- [Development](#development)
- [Troubleshooting](#troubleshooting)
- [Project](#project)
  - [Support the project](#support-the-project)
  - [Third-party notices](#third-party-notices)

## Quick start

Requirements: Docker Engine and the Docker Compose plugin.

```bash
git clone https://github.com/openAMRobot/openamrobot-ui.git
cd openamrobot-ui
docker compose up --build
```

Then:

1. Open `http://127.0.0.1:5050/`.
2. Choose **Explore without a robot** in the first-run guide (or open
   `/config` and enable **Demo Mode** if the guide doesn't appear).
3. Confirm the purple Demo Mode banner and the green connection indicator.
4. Follow [Lesson 00 — Your First 10 Minutes](docs/lessons/00-your-first-10-minutes.md).

That's the fastest path to a running UI. For every Docker flag, the manual
(non-Docker) install, and what a healthy startup looks like, see
[Installation](#installation) below.

### Connecting to a real robot or simulation

The robot stack and the UI are separate workspaces — start the robot or
simulation first, then launch the UI against it:

```text
Robot/simulation workspace → Nav2, localization, sensors, drivers, simulator
UI workspace               → dashboard, rosbridge, camera server, relays
```

```bash
cd ~/openamrobot-ui/ros2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch openamr_ui_bringup ui.launch.py
```

Before enabling motion:

> [!CAUTION]
> **Stop (software)** in the status bar engages the platform's software stop
> lock, cancels every active navigation and docking goal, and aborts running
> programs and missions. The lock is latched: while it is engaged, or while
> its state is unknown (for example when rosbridge is disconnected), manual
> drive, programs, missions and new navigation goals are disabled, and a
> "Stopped (software)" banner stays on screen. Only **Resume** in that banner
> releases the lock, after a confirmation. Manual drive also stays disabled
> while the robot clock is not synced. Until the platform provides the stop
> lock (openamr-platform-sw#90), its state stays unknown and these controls
> stay disabled.
>
> Stop (software) is a functional stop. It is not safety-rated, not
> independent of the browser, network, rosbridge, or robot controller, and
> not an emergency stop. Keep a tested physical emergency stop within reach
> whenever you operate real hardware.

1. Turn Demo Mode off.
2. Confirm the correct robot connection profile.
3. Check that the connection indicator is green.
4. Open **Health** and confirm the required topics are fresh.
5. Confirm the displayed map and robot pose match the physical robot.
6. Use conservative speed limits and clear the operating area.
7. Test the physical emergency stop.

## Requirements

| Use case | Required |
| --- | --- |
| Docker demo/deployment | Docker Engine and Docker Compose; Linux or WSL is recommended for host networking |
| Manual installation | Ubuntu 24.04, ROS 2 Jazzy, Python 3, `colcon`, Node.js, and npm (see [Compatibility](#compatibility) for the supported Node range) |
| Live operation | A separately running OpenAMRobot robot or simulation stack |
| Remote browser access | TCP ports `5050`, `9090`, and optionally `8080` reachable |
| Voice Command | An Anthropic API key supplied to the backend at runtime |

### Compatibility

| Component | Current target | Status |
| --- | --- | --- |
| Ubuntu | 24.04 LTS | Manual-install target |
| ROS 2 | Jazzy | Required by the documented packages and commands |
| Node.js | 18–20 | Enforced by `web/package.json` `engines` (`>=18 <21`); CI validates on Node 20 |
| `openamr-platform-sw` | `main` branch | Pin it to a commit you've validated against this UI version — treat that pin as part of your deployment configuration, not a fixed release |
| Robot hardware | Topic-compatible OpenAMRobot platform | Hardware revision is not yet pinned; validate drivers, limits, docking, and E-stop behavior per robot |
| Operator panel | Getac ZX80 | Target panel for OpenAMRobot 2.0; not yet verified on the device |

For complete installation details, Docker Desktop networking, simulation
commands, and dependency explanations, see the
[installation and launch guide](docs/installation.md).

## Installation

Choose Docker or manual installation — don't run both on the same ports.

### Docker Compose

```bash
docker compose up --build   # build and run in the foreground
docker compose up -d        # ...or run in the background
docker compose logs -f      # follow logs
docker compose down         # stop (saved backend data is kept)
```

To enable Voice Command, pass the key at runtime rather than baking it into
the image:

```bash
ANTHROPIC_API_KEY="your-key" docker compose up
```

Real `.env` files are excluded from Docker images.

The image also builds `openamrobot_description` from openamr-platform-sw at
the commit pinned in the Dockerfile (`OPENAMR_PLATFORM_SW_COMMIT`, the same
commit as in [installation](docs/installation.md)), so the Robot page has its
model. Building the image needs network access to GitHub.

**Success check:** the dashboard opens on port `5050`, and the logs show
`flask_app`, `rosbridge_websocket`, `map_volatile_relay`, and `nav_relays`.
The optional camera node appears only when `web_video_server` is installed.

### Manual install

Install ROS 2 Jazzy, Node.js, npm, and the declared ROS dependencies
(including Xacro, needed for the Robot Description page). The robot model
comes from the `openamrobot_description` package of
[openamr-platform-sw](https://github.com/openAMRobot/openamr-platform-sw);
source that workspace before the UI one (see
[installation](docs/installation.md)). Then:

```bash
cd ~/openamrobot-ui
bash scripts/build_frontend.sh
bash scripts/sync_frontend_to_ros.sh

cd ros2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source ~/openamr-platform-sw/install/setup.bash
source install/setup.bash
ros2 launch openamr_ui_bringup ui.launch.py
```

The full dependency command and `rosdep` workflow are in the
[manual installation guide](docs/installation.md#manual-installation).

**Success check:**

```bash
ros2 pkg list | grep openamr_ui
```

This should list `openamr_ui_bringup`, `openamr_ui_msgs`, and
`openamr_ui_package`.

## Main pages

| Page | URL | Use it for |
| --- | --- | --- |
| Map | `/` | Map, goals, pose, joystick, docking, and waypoints |
| Routes | `/route` | Reusable waypoint sequences |
| Maps | `/maps` | Create, save, switch, rename, and organize maps |
| Programs | `/blocks` | Blockly visual programs and Voice Command |
| Scheduler | `/scheduler` | Time-triggered browser-side actions |
| Missions | `/missions` | Multi-step browser-side missions |
| Status | `/info` | Camera, telemetry, battery, and system health |
| Robot | `/robot` | URDF/Xacro model and live joint information |
| Devices | `/devices` | External-device registry and serial detection |
| Health | `/health` | Readiness, topic freshness, lifecycle, and diagnostics |
| Metrics | `/metrics` | Distance, uptime, and success statistics |
| Recordings | `/recordings` | Rosbag recording and replay |
| Events | `/events` | Filterable event history |
| Console | `/console` | `/rosout` and topic echo |
| Parameters | `/params` | Read or change Nav2 parameters |
| Fleet | `/fleet` | Robot profiles and active-robot selection |
| Config | `/config` | Connections, Demo Mode, limits, and preferences |
| Notes | `/notes` | Example plugin page (added by `web/src/plugins/notesPlugin`) |

Scheduler and Missions run in the browser tab — keep the tab open for
scheduled actions, and don't assume an interrupted browser session resumes
safely.

See [Lesson 06](docs/lessons/06-the-pages.md) for screenshots, dependencies,
and task-based page guidance.

## Architecture

![OpenAMRobot UI architecture diagram](docs/assets/openamr_ui_architecture.svg)

| Service | Default | Purpose |
| --- | --- | --- |
| Flask UI | `http://127.0.0.1:5050` | Serves the React dashboard and REST API |
| Rosbridge | `ws://127.0.0.1:9090` | Browser-to-ROS communication |
| Web video | `http://127.0.0.1:8080` | Optional camera streams |

Map/route file operations and route-following helpers also require:

```bash
ros2 launch openamr_ui_package physnode_launch.py
```

For the communication and topic model, read
[Lesson 03](docs/lessons/03-how-the-browser-talks-to-ros.md),
[Lesson 04](docs/lessons/04-data-flow-and-relays.md), and
[Lesson 10](docs/lessons/10-topics-as-the-contract.md).

## Security and access

The proposed rosbridge allowlist (#63/#64) filters publishing, subscribing and
service calls separately. A stale client cannot publish `/cmd_vel` or any
`cmd_vel_*` input; manual drive enters only on `/ui/cmd_vel`. `/rosapi/*`
introspection remains callable (including the topic graph); it does not grant
permission to subscribe to every discovered topic. Direct subscriptions still
use `topics_sub_glob`. Parameter access through rosapi is denied by its empty
`params_glob`. This filter provides no authentication or safety acceptance.

Dock/undock status, sensor status and the three explicit camera topics remain
subscribable. The Camera panel itself streams MJPEG through web_video_server
HTTP, separately from rosbridge; this topic filter does not secure that HTTP
endpoint. The unused `SET_POINT` constant grants no publish permission; tests
fail if it gains a caller before its policy is reviewed.


Only unauthenticated `AUTH_MODE=open` is implemented today. Anyone who can
reach the configured UI and rosbridge ports can potentially view data and
command the robot.

- rosbridge accepts only the topics, services and parameters this UI uses
  (`ROSBRIDGE_ALLOWLIST` in `new_ui_launch.py`); `/cmd_vel` is never
  publishable from a browser. This limits a client, it does not authenticate one.
- Keep the dashboard on a trusted local network.
- Don't expose ports `5050`, `9090`, or `8080` directly to the internet.
- Use firewall rules or an authenticated reverse proxy when network isolation
  isn't enough on its own.
- Don't commit `.env` files or API keys.
- Read [SECURITY.md](SECURITY.md) before deploying outside a private lab
  network, or to report a vulnerability.

`local` and `external` are reserved for future authentication modes.
Requesting either currently falls back to `open` and shows a warning.

## Data and backups

| Data | Location |
| --- | --- |
| Backend programs, locations, history, recordings, and certificates | `~/.openamr_ui/` (the data directory) |
| Maps | `OPENAMROBOT_MAPS_DIR`; default `~/.openamr_ui/maps/` |
| Routes and the active map/route selection | `~/.openamr_ui/paths/`, `~/.openamr_ui/current_map_route.yaml` |
| Docker backend data | Named `openamr_ui_data` volume, mounted at the container's `~/.openamr_ui/` |
| Docker maps | Named `openamrobot_maps` volume at `/data/maps` (`OPENAMROBOT_MAPS_DIR=/data/maps`) |
| Schedules, missions, devices, profiles, metrics, and preferences | Current browser profile's `localStorage` |

The UI writes maps to the maps directory (`OPENAMROBOT_MAPS_DIR`) and routes
to the data directory, never into the package share directory or the source
tree, so rebuilding or reinstalling the package keeps saved maps and routes.
On the first start of a data directory it copies the example maps and routes
shipped in `ros2/src/openamr_ui_package/maps/` and `paths/`, once, without
overwriting files that are already there.

In Docker, maps are on the `openamrobot_maps` volume at `/data/maps`, so the
platform map saver and map server can reach the same files. The platform
must mount the same volume at `/data/maps`; that is a pending platform-sw
change. When `OPENAMROBOT_MAPS_DIR` is first set on an installation that
already has maps in `~/.openamr_ui/maps/`, they are copied into it once;
the old folder is left unchanged as a backup.

### Recording replay policy

Replay publishes only the telemetry topics listed in
`ros2/src/openamr_ui_package/param/replay_topics.yaml`; the backend passes
exactly those to `ros2 bag play --topics`. `/cmd_vel`, `/ui/cmd_vel`, any
`cmd_vel*` topic, `/tf`, `/tf_static`, `/goal_pose`, `/initialpose`,
`/safety/*` and action or service topics are never played.

- Without a topic list, a replay plays the recording's topics that are on
  the allowlist and lists every other topic as skipped, with the reason. A
  recording made with "Record all topics" therefore replays its telemetry
  only.
- A request that names one of the never-played topics is refused (HTTP
  400, with the reason) before any process starts.

Browser-local data doesn't automatically move to another browser or computer.
Back it up before reinstalling, clearing browser storage, or removing Docker
volumes.

## Documentation

| Start here | Purpose |
| --- | --- |
| [Lesson 00](docs/lessons/00-your-first-10-minutes.md) | Safe first session and Demo Mode |
| [Lessons 00–13](docs/lessons/README.md) | Operator and architecture learning paths |
| [Glossary](docs/lessons/glossary.md) | ROS/UI term lookup |
| [Extension guides](docs/extending/README.md) | Add a panel, device, or Blockly block |
| [Installation guide](docs/installation.md) | Docker, manual installation, networking, and launch options |
| [Development guide](docs/development.md) | Frontend and ROS workflows, tests, and generated files |
| [Troubleshooting guide](docs/troubleshooting.md) | Symptom-based checks and ROS commands |
| [Frontend guide](web/README.md) | React development |
| [Blockly guide](web/src/features/blocks/README.md) | Blocks, execution, Voice Command, and troubleshooting |
| [Contributing](CONTRIBUTING.md) | Development and pull-request expectations |
| [Security](SECURITY.md) | Private vulnerability reporting and deployment guidance |

## Development

Frontend:

```bash
cd web
npm ci
npm run dev
```

Production build:

```bash
bash scripts/build_frontend.sh
bash scripts/sync_frontend_to_ros.sh
source /opt/ros/jazzy/setup.bash
bash scripts/build_ros.sh
```

Run tests:

```bash
cd web
CI=true npm test -- --watchAll=false
npm run build

cd ../ros2
source /opt/ros/jazzy/setup.bash
colcon test --packages-select openamr_ui_package openamr_ui_msgs
colcon test-result --verbose
```

Read [CONTRIBUTING.md](CONTRIBUTING.md) before changing robot controls,
topics, persistence, networking, or safety behavior.

## Troubleshooting

| Symptom | First check |
| --- | --- |
| Page does not open | UI process and port `5050` |
| Page opens, connection is red | Rosbridge process, configured host, and port `9090` |
| Connection is green, map/pose is frozen | Health page topic freshness; do not drive |
| Map alone is blank | `/map`, `/ui/map`, and `map_volatile_relay` |
| Camera alone is blank | Selected image topic and optional port `8080` service |
| Route/map buttons fail | Optional `physnode_launch.py` helpers |
| UI changes do not appear | Rebuild, sync, rebuild ROS package, then hard-refresh |

Continue with [Lesson 12](docs/lessons/12-debugging-with-ros-cli.md) or the
[troubleshooting guide](docs/troubleshooting.md).

## Project

OpenAMRobot UI is available under the [MIT License](LICENSE).

### Support the project

Support open-source robotics, ROS 2 development, AI robotics education, and
dual-arm mobile robot research.

You can support the project through [GitHub Sponsors](https://github.com/sponsors/openAMRobot).

### Third-party notices

OpenAMRobot UI serves a small number of third-party JavaScript libraries as
static files under `web/public/ros/` (copied into the production build, not
installed through npm — see [web/README.md](web/README.md)) so the browser
can load them without a bundler. Their original copyright and license
notices are reproduced below.

**roslibjs** — `web/public/ros/roslib.js` —
[RobotWebTools/roslibjs](https://github.com/RobotWebTools/roslibjs) — BSD
License:

```
Software License Agreement (BSD License)

Copyright (c) 2014, Worcester Polytechnic Institute, Robert Bosch
LLC, Yujin Robot. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:

 * Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
 * Redistributions in binary form must reproduce the above
   copyright notice, this list of conditions and the following
   disclaimer in the documentation and/or other materials provided
   with the distribution.
 * Neither the name of Worcester Polytechnic Institute, Robert
   Bosch LLC, Yujin Robot nor the names of its contributors may be
   used to endorse or promote products derived from this software
   without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
```

roslib.js also bundles a small CBOR encode/decode library:
[paroga/cbor-js](https://github.com/paroga/cbor-js), copyright (c) 2014
Patrick Gansterer \<paroga@paroga.com\>, MIT License, reproduced in full at
the top of that bundled module inside `roslib.js`.

**ros2djs** — `web/public/ros/ros2d.js` —
[RobotWebTools/ros2djs](https://github.com/RobotWebTools/ros2djs) — BSD
License:

```
Software License Agreement (BSD License)

Copyright (c) 2013, Robert Bosch LLC, Willow Garage Inc., Worcester
Polytechnic Institute, Yujin Robot. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:

 * Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
 * Redistributions in binary form must reproduce the above
   copyright notice, this list of conditions and the following
   disclaimer in the documentation and/or other materials provided
   with the distribution.
 * Neither the name of Robert Bosch LLC, Willow Garage Inc.,
   Worcester Polytechnic Institute, Yujin Robot nor the names of its
   contributors may be used to endorse or promote products derived
   from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
```

**nav2djs** — `web/public/ros/nav2d.js`, `web/public/ros/nav2d-old.js` —
[GT-RAIL/nav2djs](https://github.com/GT-RAIL/nav2djs) — BSD License:

```
Software License Agreement (BSD License)

Copyright (c) 2013, Worcester Polytechnic Institute.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:

 * Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
 * Redistributions in binary form must reproduce the above
   copyright notice, this list of conditions and the following
   disclaimer in the documentation and/or other materials provided
   with the distribution.
 * Neither the name of Worcester Polytechnic Institute nor the
   names of its contributors may be used to endorse or promote
   products derived from this software without specific prior
   written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
```

**EaselJS** — `web/public/ros/easeljs.js` —
[CreateJS/EaselJS](http://createjs.com/) — copyright (c) 2011–2013
gskinner.com, inc. — MIT License, per the notice embedded at the top of the
file: "Distributed under the terms of the MIT license.
http://www.opensource.org/licenses/mit-license.html"

**EventEmitter2** — `web/public/ros/eventemitter2.min.js`, and bundled again
inside `web/public/ros/roslib.js` —
[hij1nx/EventEmitter2](https://github.com/hij1nx/EventEmitter2) — copyright
(c) 2013 hij1nx — MIT License, per the notice embedded at the top of the
file.

Dependencies installed through `web/package.json` carry their own licenses,
tracked by npm and not reproduced here.

## Ownership, licensing, and contributions

OpenAMRobot is a project initiated, operated, and controlled by **Botshare LTD** (Cyprus Company ID HE479056). Botshare LTD owns the original OpenAMRobot material it created or that was assigned to it, and holds a permanent, sublicensable licence to contributions whose authors keep ownership. Third-party material remains subject to its respective ownership, licences, and notices.

Original OpenAMRobot software and firmware are licensed under MIT, documentation under CC BY 4.0, and hardware design source under CERN-OHL-P-2.0, as mapped in [`LICENSING.md`](LICENSING.md). Public distribution grants the permissions stated in the applicable licence; it does not transfer ownership of underlying copyright, trademarks, patents, or other intellectual property.

Accepted external contributions require DCO sign-off and a recorded Individual or Corporate contributor agreement ([process](https://github.com/openAMRobot/.github/blob/main/CLA.md)). Under version 2.0 contributors keep ownership and license Botshare LTD; contributions accepted under version 1.1 were assigned. Contributor attribution and legally non-waivable authorship or moral rights remain recognized.

See the organization [IP Policy](https://github.com/openAMRobot/.github/blob/main/IP_POLICY.md), [Contribution Guide](https://github.com/openAMRobot/.github/blob/main/CONTRIBUTING.md), and [Contributor Agreement Process](https://github.com/openAMRobot/.github/blob/main/CLA.md).

## Frontend bundle integrity (#59)

Before launching an updated checkout, all three steps are mandatory:

```bash
bash scripts/build_frontend.sh
bash scripts/sync_frontend_to_ros.sh
bash scripts/build_ros.sh
```

Generated `static/app/` output is no longer tracked in Git. Its README is a
scaffold, not a usable UI. Sync must follow a fresh frontend build; the ROS
build wrapper refuses missing or different staged assets before installation
and compares the installed bundle afterward. It also cleans obsolete installed
assets using the existing isolated-install path.

To check an existing isolated install explicitly:

```bash
python3 scripts/check_frontend_bundle.py --expected web/build \
  --actual ros2/install/openamr_ui_package/share/openamr_ui_package/app
```

CI builds `web/` once, transports that exact workflow artifact to ROS, compares
all staged and installed filenames/bytes, rejects stale/missing/extra assets,
and checks every expected asset through the installed Flask test client.
Reports are retained in `frontend-bundle-evidence`. Only the root package
README scaffold is excluded; CSS, images and ROS JavaScript are checked too.
Installed file/directory symlinks are supported; broken links and cycles fail.

This verifies the CI/canonical build pipeline. It does not identify an already
running old deployment, make direct `colcon build` a substitute for the steps
above, or prove robot behavior. The proposed runtime build-info endpoint remains
separate in #62. No ROS endpoint or command behavior is changed here.

### Proposed combined-model viewer (#55)

The existing Robot Description page retains the platform view and can load a
combined description received on `/robot_description`. Source the installed
`openamrobot_description`, `openamrobot_upperbody_description` and
`openarm_description` packages before starting the existing Flask backend.
Its existing asset route maps only those installed package shares. A missing
package, mesh or texture is an error, not evidence that the model loaded fully.
No source checkout is fetched or Xacro configuration selected by this viewer.

Description Mode sliders change only the local model. Prismatic units are
metres/millimetres; bounds and local reset positions come from the parsed URDF,
not a fixed lift travel value. Live Mode remains read-only. Missing, invalid,
expired or disconnected model measurements are unknown. A model pose is not
an authoritative robot position or a readiness indication.

Configuration identity, deployed source revision and calibration references
remain unknown until their owner-approved producer exists. The prototype's
historical checked-against revision is not a running-revision claim.

Pure resource and bridge checks (without ROS):

```sh
python3 -m pytest -q ros2/src/openamr_ui_package/test/test_description_resources.py ros2/src/openamr_ui_package/test/test_rosbridge_allowlist.py
```

The existing Playwright command also exercises a synthetic combined model at
the two configured viewport sizes. CI retains its JUnit and screenshots in
`browser-test-evidence`. These fixtures do not validate an installed robot
model, simulator integration, calibration or hardware.

Installed description shares are trusted server inputs. Both normal installs
and colcon `--symlink-install` resources are supported; URL traversal is
rejected before joining paths, while installed file/directory symlinks may
point into the source checkout. This is not a sandbox for untrusted writable
package shares. Camera changes belong exclusively to #72; no head-camera
option or runtime role binding is introduced by #55.
