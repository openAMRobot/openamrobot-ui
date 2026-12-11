# Bench session plan: operator UI and navigation

For the next bench session on a real robot. Fourteen tests, about 75 minutes if nothing fails, written so
that each one produces a **pass or fail from something you can see or read off a topic** — not from an
impression. Ordered by what would hurt most if it were wrong.

Every test has: what to do, what makes it pass, and where to write the result. If a test fails, it fails;
file it with the evidence and move on. Do not re-run a failing test until it looks better.

Tests 4, 5 and 6 are written against `main` as of 11 Dec, which contains the freshness work of #86
(per-joint timestamps, `partial` as its own state, dimming on a non-current pose) and #87. They therefore
exercise shipped behaviour rather than a branch: a failure in one of them is a defect, not a stale build.

## How this maps to the 8-row bench plan

Karthikeyan posted a shorter 8-row plan in the channel; it is the one Alex will recognise, so the twelve tests
below are grouped under his rows. Nothing is dropped; where a row needs a check he does not list, it is named —
that is where tests 13 and 14 come from.

| His row | Tests here | What this plan adds |
|---|---|---|
| 1 Launch and connection | — | covered by his row as written |
| 2 Operator display, both themes, bench lighting | 14, and 6 (unknown-not-zero) | measured contrast, not only "readable" |
| 3 Upper Body and cameras | 5 (partial sample) | `partial` must be its own state, not a footnote |
| 4 Localization and map | 11 (start pose) | pose set from the UI, not only "agrees with the location" |
| 5 Navigation lifecycle | 7, 8, 9 | cancel as a distinct outcome; a **blocked** goal as its own case |
| 6 Disconnect and reconnect | 4 (killed stream), 13 (loss during motion) | the motion case is separate: stationarity hides it |
| 7 Stop and recovery | 1, 2, 3, 10 | reverse clamp (D-19) and an intrusion into the path |
| 8 Preserved evidence | results table | — |
| not in his rows | 12 | the DDS participant ceiling, which otherwise reads as dead topics |

His row 3 also asks for the read-only RC.2 build with Operate disabled. Check that it is **visibly** disabled
with the reason on screen, not merely unresponsive — an operator cannot tell a disabled control from a broken one.

## 0. Before the robot moves

- Wheels **off the ground** for tests 1–3 and 6. On the ground from test 4.
- E-stop within reach, and say out loud which hand is on it.
- One operator at the UI, one person reading topics. The reader is the evidence; the operator is the claim.
- DDS, in **every** shell including the UI's own environment:

  ```bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export ROS_DOMAIN_ID=0
  export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
  ```

  The full stack uses all 32 default participant slots. Without this, `ros2 topic echo` prints nothing and
  reads as a dead topic (item 12 — that is a finding, not a setup mistake).
- Record for every test: wall-clock start, who operated, result, screenshot name, and the log path.

**Known defects — do not file these again, note them if they appear:**

| Symptom | Where it is tracked |
|---|---|
| First Resume press rejected: "action-status discovery grace period not yet elapsed" | 0.5 s grace timer starting on the first attempt; second press passes. Record the wall time from "UI ready" to the first press — that number is the bug report. |
| `ros2` commands print nothing with the full stack up | DDS participant limit, item 12 |
| Maps page "Start mapping"/"Save" use the legacy gmapping path | not this robot's stack (slam_toolbox) |

## 1. Stop lock at start, and the first Resume

**Do:** launch the stack and the UI. Before touching anything, read the base state on screen. Press Resume
once, note the on-screen message and the time. Press it again.

**Pass if:** the UI shows the base **locked** for the whole time before the first successful Resume; the
first press either releases the base or says why not, in words an operator can act on; the second press
releases it; the robot does not move until a drive command follows.

**Record:** seconds from "UI ready" to first Resume, and the exact message. A first press that fails
silently, or a UI that shows "running" while the base is locked, is a fail.

## 2. Manual drive, four directions and stop, wheels off the ground

**Do:** forward 2 s, left 2 s, right 2 s, stop. Then repeat with short taps.

**Pass if:** each press produces motion in the named direction only; stop produces zero within 1 s; the UI
shows the same direction it is commanding; no direction keeps running after the button is released.

**Record:** `/cmd_vel` and `/cmd_vel_smoothed` after stop — both must be zero.

## 3. Reverse is clamped (D-19)

**Do:** command reverse for 3 s.

**Pass if:** the base does not move; the UI does not show a reverse indicator that implies it did;
`/cmd_vel` may carry a negative x, `/cmd_vel_smoothed` must not (`velocity_smoother` `min_velocity: [0.0, 0.0, -0.5]`).

**Record:** both topics, plus what the UI said. "Nothing happened and the UI said nothing" is a fail on the
second half — the operator cannot tell clamp from broken.

## 4. Freshness: live → stale → live, by killing the stream

**Do:** with the robot publishing, stop the joint-state publisher (kill the broadcaster, or block the
topic) while leaving the UI open. Wait 5 s. Restart it.

**Pass if:** within ~1 s of the last message the panel says **stale** and the model dims — with no new
message arriving, which proves the clock is ticking rather than a message waking it up; when the publisher
returns, the panel returns to **live** without a page reload.

**Record:** wall time between killing the publisher and the badge changing. Screenshot both states.

## 5. Partial sample is not live

**Do:** bring up the mock profile that runs two publishers on `/joint_states` (arms/lift broadcaster plus
the wheel stub) and read the badge.

**Pass if:** the badge is **partial** (or live, if both publishers really cover every joint), never
"partial forever" while telemetry is healthy, and never "live" while a joint in the model has no value.
Move one joint only, publish once, and watch whether the pose shows the other joints as current.

**Record:** badge text, plus which joints the message actually carried.

## 6. Unknown is not zero

**Do:** open the UI with **no robot running** at all.

**Pass if:** every numeric cell reads as unknown/absent. There must be **no** `0.000`, no `0 %`, no
plausible-looking zero anywhere a measurement belongs. Operator-set values (slider positions) may show
their own value — that is the one legitimate zero.

**Record:** screenshot of the page. This is the test that fails loudest on the old behaviour, so do it
before anything is plugged in.

## 7. Click-to-goal, happy path

**Do:** on the ground, set the start pose, then click a goal ~1 m straight ahead.

**Pass if:** the goal is accepted, the distance readout decreases (small jitter is fine), the robot arrives
within the stated tolerance, motion stops, and the UI returns to a state that invites the next goal. A
goal accepted with no motion, or motion with no status, is a fail.

**Record:** time to arrival, final distance, screenshot of the status.

## 8. Cancel in the middle

**Do:** as 7, cancel about halfway.

**Pass if:** the base stops within 0.5 m of the cancel point and stays stopped for 10 s; the UI says
cancelled, not failed; a new goal can be sent immediately and is accepted.

## 9. Goal behind an obstacle

**Do:** place a box between the robot and the goal, or pick a goal inside a wall.

**Pass if:** the robot stops before contact, the UI says why (blocked / no path / timeout) rather than
spinning "planning" forever, and the operator can cancel and recover without restarting the stack.

## 10. Something enters the path

**Do:** drive a goal, step into the path at ~1 m.

**Pass if:** velocity goes to zero, the UI names the stop reason, and the robot does not resume on its own
until the operator acts.

## 11. Start pose, set from the UI

**Do:** after a fresh launch, use the Map page's Set pose, then send a goal.

**Pass if:** AMCL converges and the goal is accepted. If the stack needs a pose before Nav2 will come up,
the UI must say that on screen before the operator wonders why goals do nothing.

## 12. DDS at full stack (documenting a real limit)

**Do:** with everything running, open a fourth shell **without** the `CYCLONEDDS_URI` line and run
`ros2 topic list`.

**Pass if:** you can state the exact failure text, and the same command works with the line. This test
exists to decide whether the stack should raise the participant limit itself rather than asking every
operator to export an environment variable.

## 13. Link loss during motion (from the 8-row plan, row 6)

**Do:** start a goal, then cut the link the way an operator would meet it — stop the stack's telemetry or pull the
network to the UI — while the base is still moving.

**Pass if:** the base stops (or the stop gate engages) rather than continuing on its last command; the UI shows
stale/disconnected within ~1 s; every control that can no longer act is visibly unavailable; on reconnect the UI
does **not** resume or repeat the previous goal.

**Record:** what the base did, the time to the UI changing state, and whether anything moved on reconnect. A
reconnect that silently re-sends the old goal is a fail even if the robot stayed still.

## 14. Both themes, at the operating position, in bench lighting (row 2)

**Do:** screenshot the same panel in light and dark from where the operator actually stands, then convert both to
greyscale.

**Pass if:** map, connection, stop state and readiness labels are readable at that distance in both themes; the
four states (live, stale, unknown, clamped) remain distinguishable in greyscale, not only by hue.

**Why this is a test and not a preference:** in the light theme the green and amber tokens measure **3.30:1** and
**3.19:1** against the white card (`#16A34A`, `#D97706`), below the 4.5:1 target for normal text; red (4.83:1)
and blue (5.17:1) pass, and the dark theme is far above target (9.16:1 and 8.90:1 on `#0d0d11`). Darkening only
where those two are used for small labels — about `#12883E` and `#B16104` — reaches 4.55:1 and 4.58:1 without
touching fills.

## Results table to fill in

| # | Test | Result | Wall time | Evidence | Notes |
|---|---|---|---|---|---|
| 1 | Stop lock + first Resume | | | | |
| 2 | Manual drive + stop | | | | |
| 3 | Reverse clamped | | | | |
| 4 | Live → stale → live | | | | |
| 5 | Partial sample | | | | |
| 6 | Unknown, not zero | | | | |
| 7 | Click-to-goal | | | | |
| 8 | Cancel | | | | |
| 9 | Blocked goal | | | | |
| 10 | Intrusion | | | | |
| 11 | Start pose | | | | |
| 12 | DDS limit | | | | |
| 13 | Link loss during motion | | | | |
| 14 | Both themes, greyscale, at distance | | | | |

## Not in this session

Mapping and map saving from the Maps page (legacy path, different stack), camera (`use_camera:=false`), and
docking — off by default on both profiles.
