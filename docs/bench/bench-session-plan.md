# Bench session plan: operator UI and navigation

Twenty-six tests in four groups plus a six-test navigation block, about two hours if nothing fails. Each test produces a
**pass or fail from something you can see or read off a topic** — not from an impression.

The order is the amount of risk the test carries:

- **A — Read-only.** No motion of any kind: the robot is still, or there is no robot at all.
- **S — Digital Twin.** Everything runs in simulation; no hardware is touched.
- **B — Wheels off the ground.** Hardware, base commanded, nothing can travel.
- **C — On the floor.** Hardware moving, inside the bench owner's approved scope.
- **N — Navigation and system.** Measurements that need the floor and a tape measure; mostly hardware.

Every test states what to do, what makes it pass, and where the result goes. If a test fails, it fails; file it
with the evidence and move on. Do not re-run a failing test until it looks better.

**Roles, not names, throughout** — the plan outlives staffing: the *platform lead* sets direction and approves scope
changes; the *release and QA owner* owns CI, releases and the 8-row evidence rows; the *upperbody software owner*
owns the upper body and supplied the navigation block; the *firmware and electrical owner* owns the firmware and is
the **bench owner** whose pack governs the session; the *UI review* is the reviewer who raised the six points below.

Tests A2, A3 and C1 are written against `main` as of 12 Dec, which contains the freshness work of #86
(per-joint timestamps, `partial` as its own state, dimming on a non-current pose) and #87. They exercise shipped
behaviour rather than a branch: a failure there is a defect, not a stale build.

## The first session — 15 December 2026

This plan was the base document for the first rc.1 + operator UI session on the Release 1 robot (rc.1 `2ac40702`,
UI `main` at `8b50f1a6`). The rc.1 bench report of 15 December 2026 holds the test verdicts and evidence; it is
with the session lead and not linked here.

What the session said about the plan:

- The wheels-up and floor runs confirmed the order: manual drive, Stop (software), Resume, cancel and
  click-to-goal behaved as written. The **first Resume is refused** after a stack start — platform-sw #236 —
  and pressing it a second time releases the lock (B1).
- **The robot has no battery switch.** Floor tests ran with the software Stop only, which this plan says is not
  an E-stop. Floor navigation is on hold until an independent hardware cut-off is installed, verified and
  staffed (platform lead, 16 Dec). Until then, stationary and wheels-up work only.
- **A failed goal does not stop the controller.** After "no valid path found" the robot kept the old path and
  touched the whiteboard (C4, contact). Open as openamr-platform-sw #251.
- **Link loss during a goal** (C7): the robot finished the goal; nothing cancels it on disconnect. Decided on
  16 Dec: a goal must not outlive the operator link. When the controlling UI client's heartbeat is missing, the
  base stops and all goals are cancelled, and a reconnect never restarts motion. 2 s is approved for the first
  wheels-up test only. Register entry `UI-LINK-LOSS`; the wire side is proposed in
  openAMRobot/openamrobot-interfaces#51; the stop-gate change is written by a person.
- The RPLIDAR S3 brought its own power and scan-mode requirements (N1); they are in the report and not repeated
  here. The S3 body mask is openamr-platform-sw #252.

UI findings from the session are filed as openamrobot-ui #100–#110, and the Health Centre status-profile cause as
openamr-platform-sw #250.

## Bench rules are not in this document

**The controlling procedure is the bench pack: "Teensy L3 powered bench plan" (confirmed by bench owner on 12 Dec 2026).** It
is held in Slack, as a PDF and as an editable Markdown, and is **not** linked from
this public repository, because the links are workspace-locked and 403 for anyone outside the organisation. Ask
the bench owner for a copy if you are running the session from outside it.

Where this plan and the bench pack differ, **the bench pack wins and this plan is wrong.** Sign-in, the L3
preflight checks, named operator and observer, independent battery-power removal, written session approval and
exclusion zones all come from the pack, not from here.

### What a hardware session can contain today

| Runs on hardware now | Twin only until an L5 approval exists |
|---|---|
| A1–A4 (nothing moves), S1 is the twin equivalent | S2–S6 — click-to-goal, cancel, blocked goal, stop/Resume rehearsal, link loss |
| B1–B3 — stop lock and Resume, manual drive, reverse clamp with the wheels up | C2–C5 — the same navigation tests on the floor |
| C1 — killing the stream while the robot stands still | C6, C7 — start pose from the UI, link loss while moving |
| N1, N2, N5, N6 — lidar start count, `set_initial_pose`, the bag, CPU room | N3, N4 — in-place rotation and odometry against a tape |

That is roughly half the plan on hardware and the other half in simulation. Scheduling a full hardware session
against all twenty-six tests would produce a page of `NOT RUN` rows, which is why the split is stated here rather
than discovered on the day.

### Approved scope, as confirmed by bench owner on 12 Dec

| Activity | Scope | Conditions |
|---|---|---|
| Wheels off the ground, base commanded forward/left/right/stop (B1–B3) | **Approved** | L3 preflight checks, named operator **and** observer, independent battery-power removal, written session approval |
| Reverse clamp **on the floor** | **L5 only** | Only inside a separately approved limited unloaded L5 data run, after L3 passes, within the pack's limits, with reverse/clamp behaviour recorded |
| Click-to-goal ~1 m, cancel halfway, blocked goal, object in the path (C2–C5) | **NOT RUN on hardware** | Navigation and obstacle-response tests, outside the approved base-only Teensy L3/L5 motor validation. Run them in the Digital Twin (Part S) and record them as twin results |
| Anything else that moves the base on the floor | **Not covered** | Needs the platform lead's separate approval, and a revised scope confirmed by the firmware and electrical owner, before it is scheduled |

**No person stands in the path under any proposal**, approved scope or not.

The T2 and T3 scenarios are the sim-to-real protocol's (`openamr-upperbody-sw` #103, `docs/sim_to_real_protocol.md`),
and their mapping to this plan was confirmed on 13 Dec:

| Protocol case | This plan | Note |
|---|---|---|
| T2 straight drive | B2 | **Forward only.** Reverse is its own row, B3, and is clamped on the floor (D-19) |
| T3 | B2, N3, N4 | The floor runs (N3, N4) are **L5 only** and have **not been run yet** — NOT RUN here until an L5 approval exists |

## Recording, once at the top of the session

| Field | Value |
|---|---|
| Date, session owner, operator, observer | |
| Robot or twin, and which unit | |
| `openamr-platform-sw` SHA · `openamr-upperbody-sw` SHA · `openamrobot-ui` SHA | |
| Firmware version on the base, and on the arms | |
| Profile (`fast` / `fine` / real), and any parameter overrides | |
| OS, browser, display, and the operating position | |

Per test: verdict (`PASS` / `FAIL` / `BLOCKED` / `NOT RUN`), **where it ran (Twin or Hardware)**, wall-clock
start, what was observed, screenshot name, log or bag path. A `FAIL` with no evidence is not a result.

DDS, in **every** shell including the UI's own environment:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
```

The full stack uses all 32 default participant slots; without this, `ros2 topic echo` prints nothing and reads as
a dead topic (A4 — a finding, not a setup mistake).

## How this maps to the reviews

| Source | Tests here |
|---|---|
| Release and QA owner's 8-row plan: launch, display, Upper Body, localization, navigation, disconnect, stop, evidence (see PR review comments) | S1 (launch), A3 (display), A2 (Upper Body), C6/N2 (localization), C2–C4 (navigation), C1/C7 (disconnect), B1–B3/C5 (stop), results table (evidence) |
| Upperbody software owner's navigation block, 13–18 | N1–N6, worded as written |
| Six review points from the UI review | object instead of a person (C5), bench pack reference (above), four groups (A/S/B/C), navigation block (N), the 8-row table (mapping column), versions and where-it-ran (Recording) |
| T2/T3 scenarios | mapped 13 Dec to the sim-to-real protocol (`openamr-upperbody-sw` #103): T2 → B2 forward only (reverse is B3); T3 → B2, N3, N4. The floor runs (N3, N4) are L5 only and **not yet run** |

---

# Part A — Read-only, no motion

## A1. Unknown is not zero, with no robot at all

**Do:** open the UI with **nothing else running** — no stack, no bridge.

**Pass if:** every numeric cell reads as unknown or absent. No `0.000`, no `0 %`, no plausible-looking zero
anywhere a measurement belongs. Operator-set values (slider positions) may show their own value; that is the one
legitimate zero.

**Record:** screenshot. Do it before anything is plugged in.

## A2. A partial sample is not a live pose

**Do:** bring up the mock profile with two publishers on `/joint_states` (arms/lift broadcaster plus the wheel
stub). Read the badge. Then publish one message with a single joint moved and watch whether the other joints
still read as current.

**Pass if:** the badge is **partial** (or live, if both publishers really cover every joint) — never "partial
forever" while telemetry is healthy, and never "live" while a joint in the model has no value.

## A3. Both themes, at the operating position, in bench lighting

**Do:** screenshot the same panel in light and dark from where the operator actually stands, then convert both to
greyscale.

**Pass if:** map, connection, stop state and readiness labels are readable at that distance in both themes; the
four states (live, stale, unknown, clamped) stay distinguishable in greyscale, not only by hue.

**Why this is a measurement, not a preference:** the light-theme green and amber tokens are **3.30:1** and
**3.19:1** against the white card (`#16A34A`, `#D97706`), below the 4.5:1 target for normal text. Red (4.83:1)
and blue (5.17:1) pass; the dark theme is 9.16:1 and 8.90:1 on `#0d0d11`.

## A4. The DDS participant limit, documented

**Do:** with the full stack running, open a shell **without** the `CYCLONEDDS_URI` line and run `ros2 topic list`.

**Pass if:** you can state the exact failure text, and the same command works with the line. The DDS participant limit is tracked in openAMRobot/openamr-platform-sw#230 — the stack should carry this configuration itself instead of requiring it in every shell.

---

# Part S — Digital Twin

No hardware. This is where the motion tests run when the bench scope is not available, and the first place any of
them should run at all.

## S1. Launch and connection

**Do:** start the twin on the documented profile, connect the UI.

**Pass if:** the profile is visible in the UI, the map loads, and data timestamps advance. Record which profile and
which twin SHA.

## S2. Click-to-goal, happy path

**Do:** set the start pose, send a goal ~1 m ahead.

**Pass if:** accepted, distance decreases, arrival within tolerance, motion stops, the UI invites the next goal.

## S3. Cancel in the middle

**Do:** as S2, cancel about halfway.

**Pass if:** motion stops, the UI says cancelled rather than failed, and a new goal is accepted immediately.

## S4. Goal behind an obstacle

**Do:** pick a goal inside a wall or behind a fixed obstacle in the world.

**Pass if:** the robot stops before contact and the UI says why (blocked / no path / timeout) instead of spinning
"planning" forever.

## S5. Stop lock and Resume in the twin

**Do:** launch, read the base state, press Resume twice.

**Pass if:** the UI shows locked until a successful Resume; the second press releases; nothing moves before a
command. This is the rehearsal for B1 — the 0.5 s discovery grace behaves the same in the twin.

## S6. Link loss in the twin

**Do:** start a goal, stop the bridge, wait, restart it.

**Pass if:** the UI shows stale/disconnected, controls that cannot act become unavailable, and the old goal is not
re-sent on reconnect.

---

# Part B — Wheels off the ground

**Approved for hardware**, subject to the bench pack: L3 preflight checks, named operator and observer,
independent battery-power removal, written session approval. Follow the pack for lifting the robot and for who
holds the E-stop; nothing in this section overrides it.

## B1. Stop lock at start, and the first Resume

**Do:** launch the stack and the UI. Read the base state before touching anything. Press Resume once, note the
message and the time. Press it again.

**Pass if:** the UI shows the base **locked** until the first successful Resume; the first press either releases it
or says why not in words an operator can act on; the second press releases it; nothing moves until a drive command
follows.

**Record:** seconds from "UI ready" to the first press, and the exact message. The known 0.5 s discovery grace makes
a first press fail — that number is the measurement, not the failure itself.

## B2. Manual drive, four directions and stop

**Do:** forward 2 s, left 2 s, right 2 s, stop. Then repeat with short taps.

**Pass if:** each press produces motion in the named direction only; stop gives zero within 1 s; the UI shows the
direction it is commanding; nothing keeps running after release.

**Record:** `/cmd_vel` and `/cmd_vel_smoothed` after stop — both zero.

## B3. Reverse is clamped (D-19)

**Do:** command reverse for 3 s.

**Pass if:** nothing moves; the UI does not show a reverse indicator implying it did; `/cmd_vel` may carry negative
x, `/cmd_vel_smoothed` must not (`min_velocity: [0.0, 0.0, -0.5]`).

**Record:** both topics and what the UI said. "Nothing happened and the UI said nothing" fails the second half — an
operator cannot tell clamp from broken.

---

# Part C — On the floor

**C2–C5 are NOT RUN on hardware under the approved scope** (QA lead, 12 Dec): they are navigation and
obstacle-response tests, not base-only Teensy L3/L5 motor validation. Run them in the Digital Twin as S2–S6 and
record them as twin results; a hardware row for these stays `NOT RUN` with that reason, not blank.

Reverse clamp on the floor is **L5 only** — inside a separately approved limited unloaded data run, after L3
passes. Until that approval exists, B3 (wheels off the ground) is the reverse check that can run.

If the platform lead separately approves an L5 navigation test, the firmware and electrical owner confirms the revised scope before it is scheduled. No person stands in the path in any case.

## C1. Live → stale → live, by killing the stream

**Do:** with the robot publishing, stop the joint-state publisher while the UI stays open. Wait 5 s. Restart.

**Pass if:** within ~1 s of the last message the panel says **stale** and the model dims, with no new message
arriving — that proves the clock ticks rather than a message waking it; when the publisher returns, **live** returns
without a reload.

## C2. Click-to-goal on the floor

**Do:** set the start pose, click a goal ~1 m ahead.

**Pass if:** accepted, arrives within tolerance, stops, invites the next goal. Accepted with no motion, or motion
with no status, is a fail.

## C3. Cancel in the middle

**Do:** as C2, cancel halfway.

**Pass if:** the base stops within 0.5 m of the cancel point and stays stopped for 10 s; the UI says cancelled, not
failed; a new goal is accepted immediately.

## C4. Goal behind an obstacle

**Do:** a goal inside a wall, or behind a fixed obstacle.

**Pass if:** the robot stops before contact, the UI says why, and recovery needs no restart.

## C5. An object in the path

**Do:** drive a goal, then move a box into the path about 1 m ahead — **pushed with a stick or pulled on a string**,
from outside the motion area. Nobody stands in the path: a stop that does not work is the case under test.

**Pass if:** velocity goes to zero before contact, the UI names the stop reason, and the robot does not resume on its
own. After the object is removed, a new goal can be sent without restarting the stack.

**Record:** the object, how it was moved, whether the robot touched it, the stop reason on screen. First run in the
twin (S4 with a moving obstacle), hardware only with an independently reviewed obstacle procedure.

## C6. Start pose, set from the UI

**Do:** after a fresh launch, use the Map page's Set pose, then send a goal.

**Pass if:** AMCL converges and the goal is accepted. If the stack needs a pose before Nav2 will come up, the UI must
say so on screen.

## C7. Link loss during motion

**Do:** start a goal, then cut the link while the base is still moving — stop the telemetry, or pull the network to
the UI.

**Pass if:** the base stops (or the stop gate engages) instead of continuing on its last command; the UI shows
stale/disconnected within ~1 s; controls that cannot act are visibly unavailable; on reconnect the UI does **not**
resume or repeat the previous goal.

---

# Part N — Navigation and system (from the upperbody software owner's block)

Numbers in brackets are from the original; the wording is as originally written and the pass conditions are as set.

Scope: **N1, N2, N5 and N6 move nothing** and can run whenever the stack is up. **N3 and N4 command the base on the
floor** and are therefore **L5 only** — same condition as reverse clamp: a separately approved limited unloaded
data run after L3 passes. Until then they are `NOT RUN` with that reason, not skipped silently.

## N1. Lidar start count (13)

**Do:** 10 cold starts of the stack with `rplidar_ros` as the **primary driver**. `sllidar_ros2` is optional reference only — run it only if time permits.

**Pass if:** `/scan` arrives within 10 s on 10 of 10 for `rplidar_ros`. **Record:** the count per driver and the error text. This
decides the driver question from the bring-up report (2 of 9 starts scanned).

## N2. Start pose from the file (14)

**Do:** fresh launch, send no start pose, run `ros2 param get /amcl set_initial_pose`, then send one goal.

**Pass if:** nothing here needs to pass — **the start-pose wait is intended on the real robot**, because
`bringup.launch.py` turns `set_initial_pose` off when `sim:=false` (platform-sw #76). This is a check that the
behaviour we ship is the behaviour that was designed, not a hunt for a defect.

**Record:** the parameter value (`false` is expected on the robot with `sim:=false`), the UI state sequence while
goals are sent before AMCL has a pose — whether the prompt is shown, whether goals are deferred, whether a pose
arrives without the operator setting one — and the AMCL log lines showing when a pose becomes available.

## N3. In-place rotation, two values (15)

**Do:** on the ground, a 90° spin with `acc_lim_theta` 3.0 (rc.1), then with 0.5 (the value this unit had), in the
controller and in the velocity smoother.

**Pass if:** for the value we keep, the turn starts within 1 s and ends at the goal. **Record:**
`/cmd_vel_smoothed` and `/odom` for both. Notes from prior testing (6 Jul) with `acc_lim_theta` 0.5 showed no rotation started; this unit's measurement will confirm whether that remains true.

## N4. Odometry against a tape (16)

**Do:** drive 2.0 m along a tape, then one full turn on the spot over a floor mark.

**Record:** what `/odom` says against the tape and the mark. **No pass mark yet — it is a measurement**, and it gives
the real distance and turn scale of this unit.

## N5. One bag for the whole session (17)

**Do:** record on the laptop, not the Pi: `/scan`, `/tf`, `/tf_static`, the odometry topics, the three `cmd_vel`
stages, `/amcl_pose` and the stop gate state.

**Pass if:** the bag plays back with all of them. This lets the session be replayed against the twin.

## N6. CPU room on the Pi (18)

**Do:** with the full stack and the UI, 60 s of `ros2 topic hz` on the EKF output, plus `uptime`.

**Record:** the rate against the configured rate, the load, and the count of "Failed to meet update rate" — the
bring-up saw load 13 to 27 on 4 cores and 138 misses.

---

## Results table to fill in

| # | Test | Where | Scope | Verdict | Wall time | Evidence | Notes |
|---|---|---|---|---|---|---|---|
| A1 | Unknown, not zero | either | none | | | | |
| A2 | Partial sample | either | none | | | | |
| A3 | Both themes, greyscale | either | none | | | | |
| A4 | DDS limit | either | none | | | | |
| S1 | Twin launch and connection | twin | none | | | | |
| S2 | Click-to-goal | twin | none | | | | |
| S3 | Cancel | twin | none | | | | |
| S4 | Blocked goal | twin | none | | | | |
| S5 | Stop lock and Resume | twin | none | | | | |
| S6 | Link loss | twin | none | | | | |
| B1 | Stop lock + first Resume | hardware | L3 | | | | |
| B2 | Manual drive + stop | hardware | L3 | | | | |
| B3 | Reverse clamped | hardware | L3 | | | | |
| C1 | Live → stale → live | hardware | none | | | | |
| C2 | Click-to-goal | hardware | NOT RUN | | | | |
| C3 | Cancel | hardware | NOT RUN | | | | |
| C4 | Blocked goal | hardware | NOT RUN | | | | |
| C5 | Object in the path | hardware | NOT RUN | | | | |
| C6 | Start pose from the UI | hardware | NOT RUN | | | | |
| C7 | Link loss during motion | hardware | NOT RUN | | | | |
| N1 | Lidar start count | hardware | none | | | | |
| N2 | Start pose from the file | hardware | none | | | | |
| N3 | In-place rotation, two values | hardware | L5 | | | | |
| N4 | Odometry against a tape | hardware | L5 | | | | |
| N5 | One bag for the session | hardware | none | | | | |
| N6 | CPU room on the Pi | hardware | none | | | | |

**Scope column:** `none` — runs anywhere, moves nothing. `L3` — approved with the bench pack's L3 preflight, named
operator and observer, battery removal and written approval. `L5` — only inside a separately approved limited
unloaded data run after L3 passes. `NOT RUN` — outside the approved scope; run the twin equivalent and record it
there, with the hardware row left as `NOT RUN` and the reason.

## Known defects — do not file again, note them if they appear

| Symptom | Where it is tracked |
|---|---|
| First Resume rejected: "action-status discovery grace period not yet elapsed" | 0.5 s grace timer starting on the first attempt; B1 measures it |
| `ros2` commands print nothing with the full stack up | DDS participant ceiling, A4; the fix is proposed in platform-sw#230 |
| Maps page "Start mapping"/"Save" use the legacy gmapping path | not this robot's stack (slam_toolbox) |

## Not in this session

Mapping and map saving from the Maps page (legacy path, different stack), camera (`use_camera:=false`), and docking
— off by default on both profiles.
