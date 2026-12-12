# Bench session plan: operator UI and navigation

Fourteen tests in three groups, about 75 minutes if nothing fails. Each one produces a **pass or fail from
something you can see or read off a topic** — not from an impression.

The groups are the three states the robot is in during a session, in that order because a test that cannot
move the robot cannot hurt anyone:

- **A — Read-only.** No motion of any kind: the robot is still, or there is no robot at all.
- **B — Wheels off the ground.** The base may be commanded, and nothing can travel.
- **C — On the floor.** The robot moves, so this is the only group that needs the bench owner's test scope.

Every test has: what to do, what makes it pass, and where to write the result. If a test fails, it fails; file
it with the evidence and move on. Do not re-run a failing test until it looks better.

Tests A2, A3 and C1 are written against `main` as of 12 Dec, which contains the freshness work of #86
(per-joint timestamps, `partial` as its own state, dimming on a non-current pose) and #87. They exercise
shipped behaviour rather than a branch: a failure there is a defect, not a stale build.

## How this maps to the 8-row bench plan

Karthikeyan's shorter 8-row plan is the one Alex recognises, so the tests are grouped under his rows. Nothing is
dropped; where a row needs a check he does not list, it is named.

| His row | Tests here | What this plan adds |
|---|---|---|
| 1 Launch and connection | A1 precondition | — |
| 2 Operator display, both themes, bench lighting | A3 | measured contrast and greyscale, not only "readable" |
| 3 Upper Body and cameras | A2 | `partial` must be its own state, not a footnote |
| 4 Localization and map | C6 | pose set from the UI, not only "agrees with the location" |
| 5 Navigation lifecycle | C2, C3, C4 | cancel as a distinct outcome; a **blocked** goal as its own case |
| 6 Disconnect and reconnect | C1, C7 | the motion case is separate: stationarity hides it |
| 7 Stop and recovery | B1, B2, B3, C5 | reverse clamp (D-19) and an **object** in the path |
| 8 Preserved evidence | results table | — |
| not in his rows | A4 | the DDS participant ceiling, which otherwise reads as dead topics |

Row 3 also asks for the read-only RC.2 build with Operate disabled. Check that it is **visibly** disabled with
the reason on screen, not merely unresponsive — an operator cannot tell a disabled control from a broken one.

## Recording

Once, at the top: build or manifest SHA, profile, robot or simulator, display and browser, operators, date. Per
test: wall-clock start, who operated, who observed, result (`PASS` / `FAIL` / `BLOCKED` / `NOT RUN`), screenshot
name, log path.

DDS, in **every** shell including the UI's own environment:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
```

The full stack uses all 32 default participant slots. Without this, `ros2 topic echo` prints nothing and reads as
a dead topic (A4 — that is a finding, not a setup mistake).

---

# Part A — Read-only, no motion

Nothing here commands the base. Safe with the robot on the floor, powered, with the bench owner watching.

## A1. Unknown is not zero, with no robot at all

**Do:** open the UI with **nothing else running** — no stack, no bridge.

**Pass if:** every numeric cell reads as unknown or absent. No `0.000`, no `0 %`, no plausible-looking zero
anywhere a measurement belongs. Operator-set values (slider positions) may show their own value; that is the one
legitimate zero.

**Record:** screenshot. This is the test that fails loudest on the old behaviour, so do it before anything is
plugged in.

## A2. A partial sample is not a live pose

**Do:** bring up the mock profile that runs two publishers on `/joint_states` (arms/lift broadcaster plus the
wheel stub). Read the badge. Then publish one message with a single joint moved and watch whether the other
joints still read as current.

**Pass if:** the badge is **partial** (or live, if both publishers really cover every joint) — never "partial
forever" while telemetry is healthy, and never "live" while a joint in the model has no value.

**Record:** badge text, plus which joints the message actually carried.

## A3. Both themes, at the operating position, in bench lighting

**Do:** screenshot the same panel in light and dark from where the operator actually stands, then convert both to
greyscale.

**Pass if:** map, connection, stop state and readiness labels are readable at that distance in both themes; the
four states (live, stale, unknown, clamped) stay distinguishable in greyscale, not only by hue.

**Why this is a measurement, not a preference:** in the light theme the green and amber tokens are **3.30:1** and
**3.19:1** against the white card (`#16A34A`, `#D97706`) — below the 4.5:1 target for normal text. Red (4.83:1)
and blue (5.17:1) pass; the dark theme is 9.16:1 and 8.90:1 on `#0d0d11`. The fix is to darken only where those
two are small labels — about `#12883E` and `#B16104` reach 4.55:1 and 4.58:1 — leaving the fills alone.

## A4. The DDS participant limit, documented

**Do:** with the full stack running, open a shell **without** the `CYCLONEDDS_URI` line and run `ros2 topic list`.

**Pass if:** you can state the exact failure text, and the same command works with the line. This decides
whether the stack should raise the limit itself instead of asking every operator to export a variable.

---

# Part B — Wheels off the ground

The base is commanded but cannot travel. Confirm the wheels are clear before starting, and name out loud the
person holding the E-stop.

## B1. Stop lock at start, and the first Resume

**Do:** launch the stack and the UI. Read the base state on screen before touching anything. Press Resume once,
note the message and the time. Press it again.

**Pass if:** the UI shows the base **locked** until the first successful Resume; the first press either releases
it or says why not in words an operator can act on; the second press releases it; nothing moves until a drive
command follows.

**Record:** seconds from "UI ready" to the first press, and the exact message. The known 0.5 s discovery grace
makes a first press fail — that number is the measurement, not the failure itself.

## B2. Manual drive, four directions and stop

**Do:** forward 2 s, left 2 s, right 2 s, stop. Then repeat with short taps.

**Pass if:** each press produces motion in the named direction only; stop gives zero within 1 s; the UI shows
the direction it is commanding; nothing keeps running after release.

**Record:** `/cmd_vel` and `/cmd_vel_smoothed` after stop — both zero.

## B3. Reverse is clamped (D-19)

**Do:** command reverse for 3 s.

**Pass if:** nothing moves; the UI does not show a reverse indicator implying it did; `/cmd_vel` may carry
negative x, `/cmd_vel_smoothed` must not (`min_velocity: [0.0, 0.0, -0.5]`).

**Record:** both topics and what the UI said. "Nothing happened and the UI said nothing" fails the second half —
an operator cannot tell clamp from broken.

---

# Part C — On the floor

The robot moves. Motion, link loss during motion and stop recovery run here only within the bench owner's
approved test scope; where that scope is unavailable, run them on the Digital Twin and record which was used.
Start from a stationary robot, a known start pose, and the lab's existing bench procedure.

## C1. Live → stale → live, by killing the stream

**Do:** with the robot publishing, stop the joint-state publisher while the UI stays open. Wait 5 s. Restart.

**Pass if:** within ~1 s of the last message the panel says **stale** and the model dims, with no new message
arriving — that proves the clock ticks rather than a message waking it; when the publisher returns, **live**
returns without a reload.

**Record:** wall time from killing the publisher to the badge changing. Screenshots of both states.

## C2. Click-to-goal, happy path

**Do:** set the start pose, then click a goal ~1 m straight ahead.

**Pass if:** the goal is accepted, the distance readout decreases (jitter is fine), the robot arrives within the
stated tolerance, motion stops, and the UI invites the next goal. Accepted with no motion, or motion with no
status, is a fail.

**Record:** time to arrival, final distance, screenshot of the status.

## C3. Cancel in the middle

**Do:** as C2, cancel about halfway.

**Pass if:** the base stops within 0.5 m of the cancel point and stays stopped for 10 s; the UI says cancelled,
not failed; a new goal can be sent immediately and is accepted.

## C4. Goal behind an obstacle

**Do:** pick a goal inside a wall, or behind a fixed obstacle.

**Pass if:** the robot stops before contact, the UI says why (blocked / no path / timeout) rather than spinning
"planning" forever, and the operator can cancel and recover without restarting the stack.

## C5. An object in the path

**Do:** drive a goal, and place a box — tote, bin, chair, anything solid and obvious — on the path about 1 m
ahead, so the robot meets it while moving. Leave it there until the run ends. Do not use a person: a person is
not a repeatable obstacle, and the collision monitor's behaviour should not depend on someone's nerve holding.

**Pass if:** velocity goes to zero before contact, the UI names the stop reason, and the robot does not resume on
its own until the operator acts. After the object is removed, a new goal can be sent without restarting the
stack.

**Record:** the object used and where it stood, whether the robot touched it, the stop reason on screen.

## C6. Start pose, set from the UI

**Do:** after a fresh launch, use the Map page's Set pose, then send a goal.

**Pass if:** AMCL converges and the goal is accepted. If the stack needs a pose before Nav2 will come up, the UI
must say that on screen before the operator wonders why goals do nothing.

## C7. Link loss during motion

**Do:** start a goal, then cut the link the way an operator would meet it — stop the stack's telemetry, or pull
the network to the UI — while the base is still moving.

**Pass if:** the base stops (or the stop gate engages) instead of continuing on its last command; the UI shows
stale/disconnected within ~1 s; every control that can no longer act is visibly unavailable; on reconnect the UI
does **not** resume or repeat the previous goal.

**Record:** what the base did, the time to the UI changing state, and whether anything moved on reconnect. A
reconnect that silently re-sends the old goal fails even if the robot stayed still.

---

## Results table to fill in

| # | Test | Group | Result | Wall time | Evidence | Notes |
|---|---|---|---|---|---|---|
| A1 | Unknown, not zero | read-only | | | | |
| A2 | Partial sample | read-only | | | | |
| A3 | Both themes, greyscale | read-only | | | | |
| A4 | DDS limit | read-only | | | | |
| B1 | Stop lock + first Resume | off ground | | | | |
| B2 | Manual drive + stop | off ground | | | | |
| B3 | Reverse clamped | off ground | | | | |
| C1 | Live → stale → live | floor | | | | |
| C2 | Click-to-goal | floor | | | | |
| C3 | Cancel | floor | | | | |
| C4 | Blocked goal | floor | | | | |
| C5 | Object in the path | floor | | | | |
| C6 | Start pose | floor | | | | |
| C7 | Link loss during motion | floor | | | | |

## Known defects — do not file again, note them if they appear

| Symptom | Where it is tracked |
|---|---|
| First Resume rejected: "action-status discovery grace period not yet elapsed" | 0.5 s grace timer starting on the first attempt; B1 measures it |
| `ros2` commands print nothing with the full stack up | DDS participant ceiling, A4 |
| Maps page "Start mapping"/"Save" use the legacy gmapping path | not this robot's stack (slam_toolbox) |

## Not in this session

Mapping and map saving from the Maps page (legacy path, different stack), camera (`use_camera:=false`), and
docking — off by default on both profiles.
