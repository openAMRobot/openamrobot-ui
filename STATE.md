# STATE: openamrobot-ui

Working state of this repository for contributors and agents. Read it before
starting work; update it in the same pull request (AGENTS.md, Decisions).

Last updated: 12 Dec 2026, base `main` at
`e3fe82f4819b812b25a4d1f66c5ff57a87462c8b` (#83 gripper convention merged). The B items below
were written against `main` at `0ca798b424cadbb77d6791f5298bb4f7e0f37a89`.

This file covers the backend and process items for v2.0.0-rc.1 listed
below (B1 to B10) and the Gate A UI command path (A1, at the end). Reporting
Mode is tracked by its own pull request.

## Ownership

Decision of 19 Oct: Parth Keshari (UI lead, Reporting Mode owner); Mohamed
Sayed and ND (reviewers); Nikolai (simulation checks); Kunal (platform
side). Every item below is an open draft pull request that stays draft until
Parth writes adopt, adapt or reject in its thread.

## Items

Each item is one draft pull request from `main`. "Evidence" is the highest
layer reached; none of these items has been run in simulation, on the Getac
ZX80 or on a robot.

### B1 `ui/no-ui-nav-launch` (part of #32)

- Maps actions no longer run `ros2 launch`, `ros2 run` or `ros2 lifecycle`,
  and no longer publish `/initialpose`. Save map calls the platform map saver
  (`nav2_msgs/SaveMap`, parameter `map_save_service`, default
  `/map_saver/save_map`) and then `/map_server/load_map`. Build map only
  explains that mapping runs on the platform.
- To confirm: the platform's map saver service name; whether the platform
  map_server can read the UI data directory (see B8).
- Evidence: unit tests (pure and rclpy).

### B2 `ui/remove-legacy-launch` (part of #32)

- Deletes `launch/map_server_launch.py` (unreferenced). Keeps
  `mapping_launch.py`, `navigation_launch.py`, `gmapping_launch.py`,
  `move_base_launch.py`, `amcl_launch.py` and `param/move_base/`, because
  `folders_handler.py` on `main` still launches them.
- Next step: once B1 is merged, delete the kept files in a follow-up.
- Evidence: unit test (pure).

### B3 `ui/lifecycle-read-only`

- The lifecycle panel only calls `GetState`; the Prepare, Start, Pause and
  Reset buttons are gone.
- Evidence: component tests.

### B4 `ui/replay-policy` (part of #33)

- Replay plays only the allowlist in `param/replay_topics.yaml` via
  `--topics`, and refuses (HTTP 400) any request or recording containing
  command, transform, goal, pose-reset, safety, action or service topics.
- To confirm: the allowlist contents (proposed default). A recording made
  with "Record all topics" can no longer be replayed.
- Evidence: unit tests (pure and Flask test client).

### B5 `ui/bag-process-recovery`

- Bag processes are recorded in `~/.openamr_ui/recordings/bag_processes.json`
  (pid, start time, command line). On server start a leftover is stopped only
  when all three match, and its recording is marked interrupted.
- Evidence: unit tests (fake process table and one real process).

### B6 `ui/voice-bounds` (part of #35)

- `param/voice_limits.yaml`, `GET /api/limits`, and `/api/voice-plan`
  rejecting (HTTP 422) non-finite or over-limit plans. The Blocks page reads
  the limits from the backend.
- To confirm: distance per action 5 m and duration per action 30 s are
  proposed defaults (ND and Parth).
- Evidence: unit tests (pure, Flask test client, Jest).

### B7 `ui/route-outcomes` (part of #36)

- Route following reports SUCCEEDED, ABORTED, CANCELED or TIMEOUT per
  waypoint; a route succeeds only if every waypoint did. `nav_relays.py`
  repeats the AMCL pose only while the map to odom transform is younger
  than `pose_stale_after_s` (2.0 s).
- To confirm: `waypoint_timeout_s` default 300 s (proposed); the 2.0 s
  threshold against the platform's AMCL `transform_tolerance`.
- Not done here: mission outcomes in the browser mission runner (left to the
  UI command path work).
- Evidence: unit tests (pure and rclpy with a fake navigator).

### B8 `ui/persistent-maps-routes` (part of #37)

- Maps, routes and `current_map_route.yaml` live in `~/.openamr_ui`, seeded
  from the package without overwriting. `docker-compose.yml` already keeps
  that directory on the `openamr_ui_data` volume.
- Evidence: unit tests (pure and rclpy).

### B9 `ui/ci`

- CI gains a `ros` job (ros:jazzy container, colcon build and test, fails on
  zero executed tests) and an `e2e` job (Playwright, every page in Demo Mode
  at 1280 x 800 and 1920 x 1200, no console errors).
- The zero-test guard is `scripts/count_test_results.py`. It reads the JUnit
  files colcon writes, prints total, skipped and executed separately, and
  fails when no result file exists or executed (total minus skipped) is 0,
  so an all-skipped run fails (review of #48). Its own tests
  (`scripts/test_count_test_results.py`) run as a step of the same job.
- Malformed or unreadable XML under the build folder also fails the guard,
  even when another result file has executed tests; it names each such file
  and labels the counts incomplete. Well-formed non-JUnit XML is still
  ignored. This fix is Mohamed's #57, merged into `ui/ci` as
  `bd82a1ada6f5a02dcb1f1d25385fb44e65e63216` (second review of #48).
- Evidence: job steps reproduced locally; the jobs themselves run on the
  pull request.

### B10 `ui/docs-ownership`

- README and docs: Stop (software), Getac ZX80, data directory, replay
  policy; AGENTS.md ownership line; CODEOWNERS adds @parthkeshari; issue #19
  body updated.
- Merge after B4 and B8, whose behaviour it documents.
- Evidence: Jest docs consistency test.

### Proposed (owner decision) `proposed/rc1-remove-public-prices` (22 Nov 2026)

- README.md "Support the project": backer-tier prices and payment links
  removed, one GitHub Sponsors sentence kept (rc.1 audit, release #18).
- Alex decides. Merging moves the rc.1 pin in manifest #23.
- Evidence: check_public_extract.py on README.md, 13 price findings before,
  0 after.

## Known gaps

- The Stop (software) lock is not on `main` yet; see A1 below.
- The Blocks page loads Blockly sounds and sprites from
  `blockly-demo.appspot.com`, which an offline robot cannot reach.
- `test_flake8.py`, `test_pep257.py` and `test_copyright.py` are skipped
  without a tracking issue, and most existing Python files are not flake8
  clean.

## A1 `ui/gate-a-command-path` (part of #31, part of #34)

Base `main` at `51b4af38d6b7eeb260610e8ab2ebde0a340beea9`, merged into the
branch at `d527ea65` (branched from `0ca798b4`). Merge only after
openamr-platform-sw#90, the source of the interfaces below. The interfaces
were checked at #90 `710c98bc3d384a3d0612e87ff5e8c0c00b804dc0` and the stop
gate tick rate at `a23bca14`. #90's current head
`2dd1c7425cd907939a543a0c260a30faadf29e1c` (open, 21 Nov) is not
re-checked: refresh the pin once #90's D-13 changes are accepted, and
re-check topic names, QoS and timings at its merged commit. Evidence from
the older heads is not current for #90's final interface.

- Manual drive (joystick, gamepad, map page drive controls, Blockly drive,
  rotate and stop blocks, voice-planned drive actions run through Blockly)
  goes through one module, `web/src/shared/motion/uiCommand.js`. It
  publishes `geometry_msgs/TwistStamped` on `/ui/cmd_vel` only, at 20 Hz
  while held and one zero on release. No UI code publishes `/cmd_vel` or
  any `cmd_vel_*` topic; a Jest static guard and a page runtime test check
  it. There is no keyboard teleop in the UI.
- Manual drive is enabled only when rosbridge is connected, the platform
  stop lock (`/safety/stop_lock`) is known and released, and the robot
  clock is synced. Simulation stamps with the latest `/clock`; the real
  robot stamps from `/rosapi/get_time` samples (rosbridge_suite 2.7.1
  returns wall time from it even with `use_sim_time` true). The mode
  follows `/ui_cmd_vel_relay_node`'s own `use_sim_time`.
- Stop (software) engages `/safety/stop_lock_engage`, cancels every active
  `navigate_to_pose`, `compute_path_to_pose`, `dock_robot` and
  `undock_robot` goal, and aborts UI programs, missions and the map page
  waypoint queue. Resume is the only call to `/safety/stop_lock_release`,
  behind a confirmation. It is a functional stop (E-01, issue #34), not the
  hardwired E-stop and not a safety function.
- `new_ui_launch.py` passes `use_sim_time` to every node it starts.
- Until #90 is merged, manual driving from the UI is intentionally inert on
  `main` (the lock stays unknown).
- Gate A (6 Nov): needs A1 merged after #90. #31 and #34 stay open until
  Nikolai's simulation reruns S4, S6 and S7a pass.
- Confirmed by Parth (1 Nov) and Kunal (4 Nov): 10 ms `/clock` throttle,
  1 s stop lock staleness (20 missed ticks at the gate's 20 Hz), 2 s retry
  for the relay parameter read.
- Stamping (Kunal, 4 Nov, platform-sw#110): the browser stamps on the
  robot clock as above; the relay does not restamp, so a replayed or
  delayed command still ages out. #110 is resolved by this design.
- Parth adopted A1 on 1 Nov; merge after #90. Before merge, re-check topic
  names, QoS and timings against #90's merged commit.
- Stop (software) also latches locally at once (`motionGate` `localStop`),
  before the engage request answers; held input, programs, missions and
  goals stay blocked until a confirmed Resume whose release succeeds. A
  released lock sample or a reconnect does not clear it (review of #50).
- While the lock is engaged or unknown, no Nav2 goal is sent from the map
  page (goal, home, waypoints, queue, docking), missions, route planning or
  programs; the reason is shown (`shared/motion/navGoalGate.js`).
- README and docs/ describe the latched Stop (software), the explicit
  Resume and the disabled controls (`web/src/shared/motion/stopDocs.test.js`).
  Draft #49 describes the earlier one-shot stop; where both change the same
  lines, keep this PR's text.
- Legacy launch (P0-D audit, 22 Nov): `launch/move_base_launch.py`, which
  `mapping_launch.py` and `navigation_launch.py` include and
  `folders_handler.py` (`physnode_launch.py`, not started by default) runs
  from the Maps page, remapped its `controller_server` to `/cmd_vel`,
  bypassing the #90 chain. Its `cmd_vel_topic` default is now `cmd_vel_nav`,
  twist_mux's navigation input at #90 `a00e4976`. The file stays until
  B1/B2 remove it. `test/test_no_direct_cmd_vel.py` (pure Python) fails if
  a UI launch file, UI Python node or web source writes `/cmd_vel`. Read in
  the source, not run in simulation.
- Platform gap (openamr-platform-sw, owner Kunal): the `dock_trigger.py`
  docking sequence is not an action and cannot be cancelled by the UI. At
  #90 `2dd1c742` the stop gate calls a `dock_trigger` `~/abort` service on
  engage (read in the source, not run).
- A lock engaged by something other than this UI (review of #50): this UI
  blocks new goals and aborts its own runs, but sends no cancels itself.
  At #90 `2dd1c742` the gate cancels every goal on `navigate_to_pose`,
  `navigate_through_poses`, `dock_robot` and `undock_robot` on any engage,
  whatever its origin, and again on every tick while locked (read in the
  source, not run). `compute_path_to_pose`, which only plans, is cancelled
  by this UI's own Stop only.
- A remount or a new effect run of `MotionBridge` while connected no longer
  drops held input or aborts runs; only a disconnect does (review of #50).
- `.github/decisions.yaml`: the UI command topic and the stop lock
  interface are entry UI-MANUAL-VELOCITY-INPUT on openAMRobot/.github
  `main` (status open, Proposed until #90 merges and the owner accepts it;
  review by 11 Dec 2026). The new `use_sim_time` launch argument of
  `new_ui_launch.py` is not in the register.
- Evidence: unit and component tests (Jest, mocked ROSLIB), pure launch
  test. Not run in a browser, in simulation, on the Getac ZX80 or on a
  robot.

## A2 `proposal/rosbridge-allowlist` (Proposed, #63)

Stacked on A1 at `21e95b9e83ea473c0b8d727ce4326a770f475ef4`; draft into
`ui/gate-a-command-path`. Proposed until the software lead accepts
contract change request #63.

- Without globs rosbridge accepted any topic, so a client (for example a tab
  still running the old UI) could publish `/cmd_vel` and skip the #90 chain.
- `new_ui_launch.py` now passes one constant, `ROSBRIDGE_ALLOWLIST`
  (`topics_pub_glob` 10, `topics_sub_glob` 28, `services_glob` 29 plus the
  `/rosapi/*` rosbridge adds itself, `actions_glob` empty), to
  `rosbridge_websocket`, and `ROSAPI_ALLOWLIST` (`params_glob` empty) to
  `rosapi_node`. Exact names only; `/cmd_vel` and every `cmd_vel_*` input
  are not publishable. Parameter names checked in rosbridge_suite 2.7.1:
  `rosbridge_websocket` has no `params_glob`, rosapi does.
- `test/test_rosbridge_allowlist.py` (pure Python, fnmatch as rosbridge
  uses) fails if `/cmd_vel` or a glob matching it is allowed, if a web app
  name is refused, or if the web app gains a name the test table lacks.
- Narrowed: Topic echo, Devices page status topics and Params page nodes
  outside the default rows reach only listed names.
- `test/test_rosbridge_allowlist_live.py` starts `rosbridge_websocket` 2.7.1
  with these parameters and publishes over a websocket: `/ui/cmd_vel` must
  arrive, `/cmd_vel` must not. Runs under colcon test only (imports rclpy).
- Evidence: CI only. Not run in a browser, in simulation or on a robot.

Open issues on 30 Oct: #19, #28, #29, #31, #32, #33, #34, #35, #36, #37,
#39. Open pull requests on 30 Oct: drafts #21 and #40 to #46, plus A1.

## Focused B9 follow-up, 30 October 2026 (#57)

Written in #57, which was stacked on #48 at
`216f79629636023c924fd070701f8b814f860cbd` and is now merged into `ui/ci`
(#48) as `bd82a1ada6f5a02dcb1f1d25385fb44e65e63216`. The inherited item
summaries above are not whole-stack acceptance.

The counter now fails on malformed or unreadable XML under the requested
build directory even when another result contains executed tests. It names
each unreadable file and labels the counts incomplete. Well-formed
non-JUnit XML remains ignored. Existing skipped-test counting is unchanged;
colcon test-result still owns ordinary test-failure reporting.

The existing standard-library test command runs nine cases with no skips.
Keeping these tests and restoring the original helper produces three
failures and one error; the fixed helper passes all nine. No ROS, Docker,
web build, simulation or hardware run was performed locally for this fix.
#48 merged on 10 Nov 2026 as 51b4af3, owned by the platform lead. #51 incorporates the fix by merging `ui/ci`; integration candidate
#56 must be rebuilt by its owner to include it.


## Proposed camera-only integration preparation (28 November 2026)

- Documentation-only proposal in docs/camera-view-integration-proposal.md, based on main 2cf9179. Reuses Camera.jsx and the UI #68/#55/#62 inventory; upperbody #148 already owns the model handoff.
- No source behavior, dependency, topic, allowlist or rc.1 pin changes. Camera source identities and freshness semantics require owner agreement. Every new ROS caller must update #64's exact allowlist and tests; HTTP streaming is a separate boundary.
- Agent draft stays Proposed until work-package owner adopt/adapt/reject. No camera, browser, ROS or hardware validation claimed. Model start remains after the rc.1 tag; telemetry, controls and overlays retain their contract gates.


## Proposed executable camera lifecycle update (28 November 2026, #72)

- Supersedes the initial documentation-only status of #72: existing Camera.jsx now resets its HTTP image on robot host/port, topic or quality changes; requires Start again; invalidates old callbacks and mounts a fresh image on retry.
- Adds accessible source/quality labels and explicit stream display states. Capture timestamps/freshness remain unknown; this is not readiness or authentication.
- Reuses the existing Camera panel in Map and Status. No new ROS callers, motion paths, topics, packages, backend, dependencies or rc.1 pins; #64 allowlist unchanged. Its new-caller rule remains required for future consumers.
- Component regressions and synthetic production-browser checks are included. Exact commands, counts and negative-control results belong in the current-head PR body. Actual camera/MJPEG timing, ROS, robot and safety acceptance are not established. Agent PR remains Proposed/draft pending work-package owner adopt/adapt/reject.
- Combined-model work remains with #55 after the rc.1 tag. Telemetry/readiness, I1/controller ownership and perception-overlay contract gates remain in place.


### Camera metadata availability follow-up (#72)

- Existing viewer exposes a collapsible source/metadata readout: configured stream label and image topic, with physical identity, capture timestamp, coordinate frame and calibration ID explicitly Not reported. A topic is never assigned to a head/wrist/base role by inference.
- Runtime role bindings and metadata producers are not approved by the C9 recording proposal (interfaces main a029d2c, docs/c9-lerobot-dataset-contract.md remains Proposed). Upperbody #90 perception output is also Proposed; no consumer or overlay is connected here.
- No inferred target, plan/preview/execute action, model inference dependency or new ROS caller is added. User/owners are asked for approved stream/profile and metadata sources. Existing camera-only display stays usable without a detector.
## #64 owner-feedback update (26 November 2026)

Explicit docking/sensor/camera subscriptions added; AppConfig and nav2d key sets
are derived from source and must be completely classified. Inactive SET_POINT
is explicitly denied until it has a reviewed caller. Camera options are derived
from constants; their default must be selectable. README distinguishes publish,
subscribe, rosapi introspection/parameter access and the separate HTTP stream.
Link checks retry transient failures without accepting 503. ROS JUnit is retained
as a workflow artifact on success/failure. Proposed #63; owner adoption pending.

## #64 strict link-check owner correction (28 November 2026)

Owner comment 7239575295 supersedes the earlier gateway acceptance policy.
The existing blocking link check accepts only 200/206/429, with five retries,
a five-second retry wait and a 30-second timeout. Persistent 502/503/504 and
404 responses fail. Retry settings do not guarantee HTTP 5xx responses are
retried: local lychee 0.24.2 rejected the first returned 503 immediately.
The earlier 8650c4c policy accepted gateway errors as success and is replaced.
The rosbridge implementation is unchanged; #63 owner adoption remains pending.

## Proposed #59 frontend bundle-drift guard (29 November 2026)

Based on main b643dc367a03e10732f5f3d53f8733647cf5d6ec. Web CI builds once
and uploads the exact payload for ROS CI; staging and the isolated installed
app are compared by filename and SHA-256, including public ROS libraries,
CSS and other assets. Missing/changed/extra files, invalid manifests and
broken links/cycles fail; the package root README scaffold alone is excluded.
Existing sync/build scripts now invoke the guard. Existing installed-app
cleanup is exercised with an obsolete-asset seed before the real colcon build.
The installed Flask test client must serve every expected file byte-for-byte.
Fault controls reject changed/missing/extra assets and restore the test install.

Untracked 24 legacy generated static/app copies while preserving their README
and all original web sources/licence notices. No generated replacement is
committed. No dependency manifest, backend API, ROS caller, command/safety
path or release pin changes. Full receipts belong in workflow artifacts.

Overlap checked with #62, which owns the proposed runtime build-info API;
that API and twin work are not duplicated here. #51 frontend media and
#55/#72 CI/STATE work need ordinary rebase/integration, not a second build
pipeline. UI/backend owner adoption and review are required before merge.
This does not verify an already running stale deployment or real robot.

Local verification: 15 portable standard-library tests pass. Two real symlink
cases are reserved for Linux CI because this Windows host lacks file-symlink
privilege; no skip was added. Disabling mismatch rejection produces five
failures and one error in the same 15 cases; restoring the guard passes all.
Bash syntax checks, Python compilation, workflow YAML and diff checks pass.
Actual frontend/colcon/served-asset validation requires the hosted CI run.

## #74 missing frontend startup correction (30 November 2026)

The Flask executable now rejects a missing installed app/index.html before
initializing ROS, constructing its node or starting HTTP. The RuntimeError
names the installed directory, both frontend build/sync scripts and the need
to rebuild the ROS workspace. A directory named index.html is also rejected.
Regression tests exercise these two failures and successful startup when the
file is present, with ROS/node/HTTP boundaries mocked so no robot commands
or listener are started. Existing bundle comparisons remain unchanged.
This is the focused correction requested in review 6110282500; owner review
and adoption are still required and #74 remains draft. No docs install change.

Local isolated main() control-flow check runs the committed three regression
cases: baseline 5cde60d fails both missing/directory cases and passes the valid
file control; corrected code passes all three. ROS/node/HTTP boundaries are
stubbed locally, so this is not a full ROS-module execution claim. The existing
15 portable bundle tests also pass; the two symlink cases remain for Linux CI.
### Camera draft integration after #64 merge (28 November 2026)

Merged main def54951c4c9b0389f7edb84586162103b577d70 into #72, preserving
both STATE histories, accepted bridge restrictions, strict link checking and
ROS JUnit retention. Camera implementation is unchanged. The existing camera
browser JUnit/screenshots retention is retained. Final-head hosted results
are required; this stays Proposed/draft pending UI-owner adoption. Metadata
producer bindings, authentication (#71), overlays and hardware remain separate.

## #72 raw stream-topic review correction (29 November 2026)

Integrated main b643dc3 (DCO configuration). New raw-src regressions cover
all three existing topic choices. Hosted run 46253804995 on tests-only head
12500a2 demonstrates the encoded-topic failure before this fix. The stream
URL now keeps topic raw and uses URLSearchParams only for the other options.
The browser fixture models a server that does not decode topic values and
asserts the raw src, rather than silently accepting an encoded topic.
Camera roles and physical identity, timestamp, frame and calibration remain
Not reported; no new ROS caller or runtime mapping is introduced. #55 drops
its camera component/test/option changes; #72 owns them. No live stream is
approved, so this verification remains fixture/component evidence.

## #74 integration after camera #72 (30 November 2026)

Integrated main edaee3b4a1a0c24fe8c3c0df77b4805c71ef2e59 after camera #72
merged, preserving both STATE histories and camera browser/JUnit retention
alongside the single-artifact bundle pipeline. No guard or startup behavior
is changed by this integration. An intermediate merge committed STATE conflict
markers after a shell continued past a failed validation; this follow-up
removes all three markers and preserves both complete sections. Fresh final-
head checks are required; intermediate merge results are not acceptance.

## #75 tracked-text conflict-marker guard (1 December 2026)

Adds an independent CI job scanning all tracked text for line-start opening
and closing conflict markers using Git's binary detection. The CLI fails on
matches and Git errors. Disposable-repository regression tests exercise both
markers, CRLF/path diagnostics, unstaged tracked edits, inline examples,
binary/untracked exclusions and command errors. No product, ROS interface,
dependency or robot-control behavior changes. Closes the repository guard
follow-up to the #74 process incident; fail-fast mutation sequencing remains
required independently of CI.

## ROS CI apt retrieval retries (4 December 2026)

The ROS dependency install raises apt's default of 3 retries to 5 in the CI container. Both apt-get update and the apt commands invoked by rosdep use the setting. Dependency versions and CI failure behavior after retries are unchanged.

## README contributor box (7 December 2026)

Adds a short "Join the team" box near the top of README.md (Operator UI track, good first issues, links to botshare.ai/contribute and the contributing guide). Documentation only; no UI, ROS interface, dependency or CI change.

## Proposed #70 gripper convention

The UI constants and documentation mirror the corrected per-side MoveIt named states from upperbody #66. No UI command or telemetry consumer is added.

The convention guide cross-links the simulator proposal in upperbody #152 and records the tolerance requirement for future measured-state consumers.

## #55 combined-model preparation (28 November 2026, Proposed)

Integrated UI main def54951c4c9b0389f7edb84586162103b577d70 (#64) into the
existing upper-body draft. Existing viewer and platform fallback are retained.
Installed description resources use the existing asset route for
openamrobot_description, openamrobot_upperbody_description and
openarm_description; missing packages/assets and unsafe paths fail explicitly.
The parsed URDF supplies prismatic limits and local reset poses. Linear units
are m/mm; angular units remain rad/deg. Live sliders remain disabled; missing,
invalid, expired and reconnected measurements are unknown rather than zero.
The robot_description caller is subscription-only in the bridge allowlist.

Local Node 20 verification: 26 frontend suites / 200 tests passed, zero skips.
Pure Python resource/allowlist verification: 20 passed. Added browser controls
use synthetic geometry and the existing URDFLoader; they are not physical or
accepted-model evidence. Exact final-head hosted results belong in the PR.

Pending owner inputs: configuration ID producer, running source revision,
calibration references and selected installed-model environment. The historical
4629075 source reference is a prototype check, not the deployed revision.
Actual model mesh/material/texture closure, ROS transient-local delivery,
simulator and connected-robot checks remain unverified. PR #55 stays Proposed
and draft pending UI/model-owner adoption. No new command endpoints or runtime
metadata contract are introduced. Camera implementation remains in #72;
telemetry/readiness and manipulation contracts stay separate.

Hosted run 46196012790 on b70d9e1 passed Web (200 tests/build), ROS and
links; repository quality passed separately. Browser controls passed 42/44:
the two failures were an ambiguous current-value selector when local home
matched the lower limit. The follow-up scopes that assertion to the current
value row without changing model code or removing the limit/value checks.
Final browser results are required before claiming the suite green.

Run 46196288957 on 85e3ba0 passed all four CI jobs, with 200 frontend tests
and 44 browser tests. Downloaded browser artifact 15283203235 matched SHA-256
385f497ed41db28240aba5381c42ce1cce67516b593655268839fc7e69c3f8a7;
its JUnit has 44 cases and no failures/errors/skips. Screenshot inspection
found fixed-height panel compression at 1280x800. The follow-up removes those
page/child height constraints, retains the existing viewer and permits page
scrolling; browser controls also require a usable canvas height. Regression
controls reverting units, old joint-state handling and degraded-state handling
fail five of six focused cases; restoring the source passes all six.


## #55 symlink-install review correction (29 November 2026)

Added a real filesystem regression for installed mesh-file and directory
symlinks into source checkouts, plus broken-link and traversal controls.
This first regression commit retains the reviewed resolver so hosted Linux
CI can demonstrate the failure before applying the correction. Windows host
cannot create file symlinks (WinError 1314); no skip is added to the test.
Camera overlap removal and the resolver fix follow in the same draft.

The resolver correction keeps URL traversal/absolute/backslash/NUL checks,
checks the joined path lexically and follows trusted installed resource links
when serving. Added Flask coverage for three symlink-installed package shares.
Removed Camera.jsx/Camera.test.jsx changes and HEAD_CAMERA_TOPIC from #55;
#72 owns the camera. Configuration ID, running revision and calibration
references remain explicitly Not reported; no producer is invented.
Actual rc.1 installed-model closure and a complete colcon symlink-install
workspace remain separate validation, not established by filesystem fixtures.


## #55 front-end review corrections (30 November 2026)

Review 6110307486 accepted the actual installed rc.1 resource checks recorded
in comment 7269200150: normal and symlink builds, 30 meshes served in each,
plus loader checks. This does not establish live ROS delivery or physical
acceptance. The checked-against source now names tag v2.0.0-rc.1, upperbody
6687f65b8bd03f83ef6c38a7ddaf47eb3bfd18ac, and the hp30 default. Runtime
revision/configuration/calibration remain Not reported; hp25 is still flagged.

Added regressions for continuous wheels reporting beyond the +/-pi display
window and a bounded-joint warning control. This first commit retains the old
warning logic so the hosted Web tests can demonstrate the failure. A focused
follow-up removes only that false continuous-joint warning. Other non-blocking
review suggestions and camera scope remain separate; #55 stays Proposed/draft.

Negative control 4f2876f ran all 203 frontend cases in hosted run 46455421883:
the two continuous-wheel cases failed and 201 passed, including the bounded
warning control and rc.1 source label. The local focused suite also failed
exactly those two cases. The follow-up excludes continuous joints from the
physical-limit warning; the +/-pi display window and raw position readout stay
unchanged. Revolute/prismatic out-of-limit warnings remain covered.


## #55 effort-only JointState correction (30 November 2026)

Completed the non-blocking review suggestion: an explicit empty position
array reports no position update, preserving existing position samples and
their original age. Effort/velocity-only messages cannot refresh stale data.
Non-array positions, nonempty length mismatches and non-finite values retain
the invalid-data behavior. The ROS Jazzy JointState definition permits empty
arrays; no topic, interface, clock or readiness contract is introduced.

Four new regression cases fail against b49d9e7 with 15 existing focused cases
passing: effort-only, velocity-only, tracker history/expiry and displayed
position retention/expiry. The fixed helper is exercised through the real
read-only hook with fake time. Runtime metadata producers remain unapproved
and Not reported; owner review/adoption is still required before merge.

## #55 integration after camera #72 (30 November 2026)

Integrated main edaee3b4a1a0c24fe8c3c0df77b4805c71ef2e59 after the approved
camera-only slice merged. Both STATE histories are preserved; #72 remains
the sole camera implementation. The existing browser artifact/JUnit setup
is retained. No metadata producer or new ROS caller is introduced. Fresh
checks and UI-owner review are required on the resulting head.


## #55 rebase after #74 (1 December 2026)

Rebased the ten feature commits from a12337c onto main 632d272, preserving
main's frontend bundle guard, startup rejection, camera code and both STATE
histories. No dependencies or runtime contracts change. Camera/metadata work
stays separate. Live Mode against the running rc.1 twin is NOT RUN and is now
tracked by non-blocking issue #79; no container rebuild or simulation pass is
claimed. Fresh head checks and owner review remain required; #55 stays draft.

## #55 joint telemetry integration (10 December 2026)

Integrated main at 8b50f1a after the UNKNOWN joint telemetry update. The
combined-model sliders retain URDF bounds and prismatic units. Live Mode
shows UNKNOWN for missing, invalid or expired positions and keeps fresh
samples for joints that remain in the model after a refresh. Description Mode
retains local edits and resets to model home positions. Robot runtime and
installed-model validation remain separate.

## #55 merge of main e3fe82f (12 December 2026)

Merged main at `e3fe82f` (#86 Upper Body page, #87, #83). `useJointStates.js`
is main's hook (per-joint timestamps, values only from received messages,
UNKNOWN when nothing arrived, mode-change reset, no zero seeding) with what
#55 needs for the combined model: `homeValues` for Description Mode (start and
reset at the model's home pose; a new model starts at its own home pose), local
edits only as finite positions of joints in the current list, late callbacks
ignored, values dropped on rosbridge close and the topic subscribed again on
reconnect, and no position taken from a message whose position array is
non-empty but not as long as its names. The PR's separate per-joint freshness
tracker in this hook is removed; the Robot Description page shows a live value
only while main's per-joint timestamp is within `JOINT_STALE_AFTER_MS`
(`currentJointValues` in `jointPoseFreshness.js`). The Upper Body panels keep
`jointGroupFreshness.js`. The slider reading has a test id, so the UNKNOWN
tests read the value element and not the URDF limit labels. Evidence: Jest
and the Playwright route smoke test (Demo Mode); no robot or simulation run.

## #68 UI integration inventory (4 December 2026)

Refreshed the post-rc.1 inventory against main 632d2725. The proposal records merged bridge policy, the replacement twin drafts, the Upper Body page, and the shared Reporting adapter requirement.

## #93 ComponentInspector joint position (15 December 2026)

`ComponentInspector` no longer shows `joint.angle ?? 0` (the URDF loader's
default) as a joint position. `RobotDescriptionPage` now passes the same
`jointValues` and `mode` it gives `JointSliderPanel`. Live Mode labels the row
"Reported position" and reads `jointValues[name]`, which `currentJointValues`
fills only for fresh joints, so a missing or stale joint shows Unknown.
Description Mode keeps the "Model position" label (from #55) and shows the
local value, or Unknown when there is none; no zero default in either mode.
A mimic joint that `/joint_states` does not report under its own name shows
Unknown in Live Mode; its value is not computed from the source joint (review
on #97), and the "Mimic relationship" row still names the source.
Evidence: Jest (4 new tests in `ComponentInspector.test.jsx`, including one
that pins the mimic behaviour; all four fail when the `?? 0` default is
restored; full suite passes); no robot or simulation run.

## 16 December bench follow-up

Separate bridge connection from fresh robot status. On link loss, clear live
navigation and reconcile status when telemetry returns. Clear goal markers on
terminal outcomes and show when a backend abort followed Stop (software).
Docking availability follows the existing status heartbeat. The Laser layer
reports when it has no drawable scan. Route editing keeps waypoint previews,
accepts underscore names, and republishes saved waypoints after a save.

Layer controls pair each opacity slider with its visibility toggle. Manual
drive surfaces the platform reverse restriction when reverse is requested.

## Upper Body panel component tests (16 December 2026)

First component tests for `CandidateModelBanner`, `LiftPanel` and
`UpperBodyPanel`; no production code changed. Freshness is built with the real
`createFreshnessTracker(JOINT_GROUPS)` and fake timestamps, as the page's hook
does, so renaming a tracker state breaks a test. Pinned: not reported,
measuring, updating, partial (missing, invalid, stale joints) and stale with
age; no number for a missing or non-finite value; the lift readout, nearest
stop and outside-limits alert; the expected tone for each freshness state
(blue updating, yellow partial or stale, gray measuring or not reported, never
green); configuration identity unknown unless every field is reported, and the
hp25 flag; the banner lists placeholder links only when there are some and says
the model is not accepted.
Evidence: Jest (30 new tests in 3 files; each of 8 deliberate breakages of the
components or the tracker, and each of 5 freshness tone changes, fails at least
one; full suite passes); no robot or simulation run.

## Upper Body label hardening (17 December 2026)

Follow-up to the #114 review. `freshnessLabel` reads "Updating" only for the
`updating` state, and shows the measured period only when it is a number; any
state it does not know reads "Unknown" in neutral gray, with no period, so a
renamed tracker state can never render as the healthy case. "Not reported"
stays for no status and `not_reported`. `LiftPanel` checks its limits with
`hasValidLiftLimits`, the rule `liftReadout` already used (finite, upper above
lower), and reads "Lift model limits unavailable" otherwise, never "NaN to NaN
mm". `RobotDescriptionPage` already passed `null` for such limits, so this is
hardening, not a fix of a reachable defect.
Evidence: Jest (5 new tests; restoring the old `freshnessLabel` fails 2, the old
limits check fails 3; full suite passes); no robot or simulation run.

## #109 Map position without an AMCL pose (19 December 2026)

`RobotState` shows the Map position only from `/amcl_pose`. Before the first
AMCL pose it reads "—" with a neutral "No pose" badge and heading "—": the
page only knows it has received no pose (`/ui/amcl_pose` is relayed as a
volatile topic), not that the robot is unlocalized. It no longer falls back
to the position in `/odom`: odometry starts at 0, 0 wherever the robot was
switched on, so the bench session on 15 December saw "-0.00, -0.00 m"
labelled "Estimated" with no localization. Velocity
still comes from `/odom`. The lesson in `docs/lessons/07-ui-components.md`
and a comment in `useRobotPose.js` that pointed at the old split are updated.
Not changed here: velocity reads "0.00" before any odometry arrives; the
position is not marked stale if AMCL stops or the link is lost (tracked with
#106); the Robot page's 3D pose still falls back to odometry with a "Pose:
Estimated" badge (separate follow-up).
Evidence: Jest (3 new tests, checking the badge text and tone; restoring the
old `RobotState.jsx` fails the 2 no-pose tests, the AMCL test passes on both; a
green no-pose badge fails 2, a blue Map-corrected badge fails 1; full suite
passes); no robot or simulation run.

## Map goal selection and reconnect state (19 December 2026)

Map page (#117): goal mode is one-shot. It is left after one goal, on Cancel,
on Stop (software) and on link loss. The map gesture ignores multi-touch, a
touch cancel and drags shorter than 8 px. A pose outside the occupancy grid of
the latest `/ui/map` message is refused before publishing; the bounds come from
`OccupancyGrid.info` (origin position only: both maps on the rc.2 platform pin
have yaw 0), and there is no check before the first map message. Gate and bounds
are checked before any question. A manual goal that would replace an active goal
asks first: map click, context menu, saved waypoint and Home; the waypoint
queue and missions never ask. See #127 below for the replacement question.
Navigation card (#107): reads `/navigation/status` (allow-listed for subscribe)
as display only. It shows the state of the goal this client was tracking when
`task.goal_stamp` equals that goal's acceptance stamp, the message arrived within
1.5 s and its header stamp is fresh on robot time; otherwise Unknown, no
distance. The action status topic wins once it has a state. Nothing terminal goes
into the history, and a static test keeps the queue, missions, Blockly and dock
standby off the topic. Matched by stamp, not goal UUID (interfaces #53).
Same commits as the rc.2 pin candidate on `r4/rc2-pin-backport` (#119).
Evidence: Jest (42 new tests; with the old `MapPage.jsx` the confirmation tests
fail, and removing each lock-read guard fails at least one test); a phone run in
Demo Mode on #119 (one goal per arming, short tap, pinch, outside-map refusal);
the two-client Stop-during-question case is in the rc.2 check C run; no robot run.
Open separately: rotated map origins, pan drift (#123) and `navigator` (#122).

## #127 Non-blocking replacement question (21 December 2026)

On `5d4838e7` the long two-client C5 iii simulation sent a replacement in
8 of 8 trials; the platform refused all eight. The Map page now uses an
in-page dialog instead of blocking the browser event loop. It includes Stop
(software). A Stop, unknown lock, lost connection, change of active goal,
hidden page or expiry discards the request. The UI question lasts at most
90 seconds, checked again at acceptance. Neither Resume nor reconnect accepts
it. The additional 500 ms observation after acceptance uses local receipt time;
it cannot establish generation time for an unstamped Boolean.
Evidence: Jest with mock ROS and fake timers, including the 10 s and 60 s cases.
The release owner must repeat C4/C5 in simulation before a repin. No hardware
run or safety claim.

## #128 Saved waypoint pins are display-only (21 December 2026)

Removed the pin click listener and the Map page's saved-pin dispatch callback.
Use the named list button to navigate to a saved waypoint. Pin size after
reload (#129) is unchanged. Chromium with an intercepted WebSocket, Goal off:
clicking a pin and another map point before and after reload published no
`/goal_pose` on the fixed build. The list button published one matching goal;
Cancel on an active-goal replacement published no additional goal. The same
browser test failed on `193c6d58`. Software test only, not Gazebo, hardware
acceptance or safety evidence. Release selection still requires qualification.

## #131 Goal ids as rosbridge sends them (22 December 2026)

rosbridge sends `goal_id.uuid` (`uint8[16]`) as base64 text. The Map page
status handler and the Navigation card (status and feedback handlers) called
`uuid?.join("-")` on it and threw. All three now read the id through
`goalIdKey` (`web/src/shared/navigation/goalIdKey.js`): text is kept as the
key, a list or a typed array is joined as before. No topic, message or
contract change. `EventRecorder`, `NotificationsWatcher` and `useRobotMetrics`
already guard the call and are unchanged; with a text id they key by status
only.

Seen on the live stack (simulation, check runs of 21 December, #131): on
`193c6d58` the Navigation card showed Unknown with no Cancel button and the
replacement question stayed open when the goal ended; on `5d4838e7` a waypoint
queue stopped after its first waypoint.

Evidence: Jest with the id as text (question, goal marker, queue, card,
distance, history) and a Chromium test with an intercepted WebSocket and the
real roslib (`web/e2e/goal-id-text.spec.js`). Both fail on `422b4813`.
Software tests only, not Gazebo, hardware acceptance or safety evidence. With
this change the terminal branch of the Map page handler and most of the
card's status handler run on the live stack for the first time since the pin
branch began, so the release owner must repeat the two-client check with a
queue run on this commit before a repin. `main` has the same calls and is not
changed here.

## Navigation card stale state across a link loss (1 January 2027)

Tests only; no production code changed. Six guards in the Navigation card's
link-loss handling had no test, and removing any of them left every test
passing. Now pinned: a read shown before a link loss is not shown while the
link is down or right after it returns; a `/navigation/status` message that
arrived before the loss is not used again after the reconnect; the card does
not subscribe while the stop lock state is unknown and drops its
subscriptions when it becomes unknown; an empty goal list stops tracking the
goal, so a later read for it stays Unknown; a negative `distance_remaining`
is not shown; a zero or missing header stamp reads Unknown without a synced
robot clock. Written on #121's head (`ec82b0a4`), to be rebased onto `main`
once #121 merges.
Evidence: Jest (6 new tests in `NavStatusRead.test.jsx` and
`navStatusRead.test.js`; each of 7 deliberate breakages of those guards fails
exactly one new test; full suite passes); no robot or simulation run.
