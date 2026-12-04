# Operator UI: consolidation and integration sequence

**Status:** Proposal for review · **Prepared for:** Alex · **Code owner:** Mohamed (operator UI, #27)
**Scope:** the work *after* RC.1. Nothing here is rc.1 content — the released candidate stays `334e0ad`
and no one should read this as a change to it.

---

## 1. UI inventory as of 4 December 2026

Snapshot against UI main `632d2725`. The date applies to every row below.

| Stack or area | PRs | State on 4 December |
|---|---|---|
| Command path and CI | #50, #48 | Merged into main |
| No UI-launched navigation | #40, #52 | Open drafts, foundation before cleanup |
| Maps and data directory | #47, #53 | Open drafts, base before shared volume |
| Reporting Mode | #54, #61 | Open drafts, align the base before updating the fork follow-up |
| Restricted bridge | #64, issue #63 | #63 accepted by the software lead, #64 merged with the allowlist and completeness guard |
| Twin and runtime follow-ups | #80, #81, #82 | Open drafts for twin launch, runtime bundle verification, and shared status preview |
| Original twin stack and integration candidate | #62, #56 | Closed. #80/#81/#82 supersede #62. #56 was a test artifact |
| Upper Body models and camera | #55, #72 | #55 is an open draft for model resources and visualization. #72's camera-only work is merged |
| Upper Body page | #86 (RC2-U05a) | Open, non-draft, CI green. The Monitor and Operate tabs show UNKNOWN until inputs are approved |
| Upper Body fixtures and gripper | #76, #77, #83 | Open drafts. #77 stacks on #76. #83 proposes the gripper convention |
| Production bridge binding | #84 (issue #71) | Open draft. Default decision remains with the software lead |
| CI maintenance | #78, #85, #87 | #78 and #85 are drafts. #87 is open with passing CI |
| Independent proposals | #41 #42 #43 #44 #45 #46 #49 #51 #58 | Open drafts |

Interfaces #38 (I8), #31 (status and stop scope), #42 (C9 units), and #36 (A3/I1 manipulation)
remain open drafts. Interfaces #28 (SiteConfigStatus) is open. Docs #102 and manifest #23 are the
published rc.1 Digital Twin installation references.

The original eighteen drafts were written before the bridge and canonical interface decisions were
settled. Bridge policy is now on main. Interface acceptance and versioning still precede consumers.

**Main link check.** The checked main run reported GitHub HTTP 503 responses. #87 proposes passing
the workflow token to lychee and has green CI. Its change has yet to land on main. Keep the existing
link acceptance policy and confirm a passing main run after merge.
[Main run](https://github.com/openAMRobot/openamrobot-ui/actions/runs/46647806215) ?
[#87 run](https://github.com/openAMRobot/openamrobot-ui/actions/runs/47396412126)

## 2. Alex's constraints, restated as tests

| Requirement | How it is checked, not asserted |
|---|---|
| One integrated operator interface | One launch profile; one web app; no second UI process in the release manifest (#23) |
| Canonical message interfaces | UI imports only `openamr_base_msgs` / published interfaces; **no `.msg`/`.srv`/`.action` file under `openamrobot-ui`** — CI grep, hard fail |
| Restricted ROS bridge | rosbridge runs with an allowlist; `/cmd_vel` is *not* publishable; a websocket client cannot reach twist_mux's inputs (issue #63) |
| No second Nav2 stack | No UI code launches Nav2 or SLAM — #40/#52 delete the legacy launches; CI check that `ros2 launch` targets in UI contain no nav2/slam packages |
| No duplicate message packages | Same as row 2, plus: UI constants that mirror message fields are generated or tested against the interface version |
| Approved command paths only | `/ui/cmd_vel` is the UI's only motion output; exactly one publisher per topic in the UI (the pre-#50 state had four: joystick, status bar, map page, Blockly actions) |
| Stop behaviour | Stop (software) binds `/safety/stop_lock` (#50, merged); the twin's stop path (platform-sw #90) must be merged before twin evidence counts |

---

## 3. Dependencies

- Merged #50 and accepted #63/#64 provide the command path and bridge policy.
- Merged platform-sw #90 provides the platform basis for #80. #81 and #82 cover separate follow-ups.
- #40 precedes #52, #47 precedes #53, and the Reporting base precedes its consumers.
- #55 supplies model resources for the #86 page. #76 and #77 establish fixture behavior while their
  production inputs await approval.
- Canonical interfaces and accepted scope precede a published version, which precedes consumer
  bindings. Keep the fallback display while a producer or contract is unavailable.

## 4. The six areas, in the order they must settle

### 4.1 Canonical message interfaces
**Decision:** accept I8 (#38) and the status/stop scope (#31); accept C9 units (#42).
**Then:** publish a version. The UI codes against a version, not against a branch.
**Gate:** `openamrobot-ui` contains zero message definitions and its CI proves it.

Upperbody #66 corrected the gripper named states. UI #83 proposes a shared mapping and tests it
against the upstream SRDF. Future consumers use semantic names and keep raw positions as telemetry.

### 4.2 Restricted ROS bridge

**Decision recorded:** #63 was accepted and #64 merged the allowlist and completeness guard.
**Gate:** classify every new browser endpoint and keep the guard and tests current. #80 extends
the guard to the narrower twin policy. Production network exposure is tracked separately in #71.

### 4.3 Robot status
**Decision:** status panel scope — base only, or base + arm + lift (#31 covers the whole robot).
**Then:** the panel reads approved topics only; it publishes nothing.
**Gate:** panel shows disconnected / stale / live distinctly; no status value is invented when a topic is
missing.

**RC2-U04:** Reuse `web/src/shared/reporting/reportingAdapter.js` from #54, including
`STALE_AFTER_MS`, `reduceReporting` and `deriveReport`. Whichever Reporting base lands carries
the adapter forward. Earlier consumers such as #86 should consume it, with UNKNOWN while an
input is unavailable.

**SIL caveat that affects what the panel may claim:** the DART finding in `software-ai` — odometry
reporting 0.98 m while the true position moved 0.006 m, lift joint staying at 0.0 — means odom-only
simulation results are unverified until ros2_control/gz_ros2_control is fixed. A status panel that shows
odometry as fact in the twin is showing a number that does not describe the robot.

### 4.4 Navigation commands
**Already true on `main`:** the UI no longer publishes `/cmd_vel`; #40/#52 remove the legacy launches.
**Then:** nothing in the UI starts a navigation stack; route outcomes come from real feedback (#46).
**Gate:** CI check (no nav2/slam launch targets in UI) + one manual run where the platform stack is
started independently and the UI only commands it.

### 4.5 Stop behaviour
**Already on `main`:** Stop (software) → `/safety/stop_lock` (#50).
**Twin evidence:** platform-sw #90 is merged. #80 passed the headless simulation on its pinned
merged platform revision. Candidate checks still need candidate-specific evidence.
**Gate:** Stop remains reachable from every screen, and the twin reproduces the workflow.

### 4.6 Digital Twin profile
**Exists as:** `twin.launch.py` with `stack:=platform|build1|none` (#80), docs #102, manifest pin (#23).
**Decision:** confirm the twin profile is the demo vehicle for the operator UI.
**Gate:** from a clean checkout, `twin.launch.py` reaches a working room in the documented number of
steps, and the manifest pins exactly that profile.

---

## 5. Sequence

**S0: decisions.** #63 is accepted. Settle the remaining interface scope and publish versions before
production bindings.

**S1: foundation.** #64 is merged. Review the #87 link-check fix and confirm a green run on main.
Continue with #40 to #52, #47 to #53, and the independent changes in dependency order. #56 is closed.

**S2: twin.** Platform-sw #90 is merged. Review #80 on the evidence from the merged pin.

**S3: operator view.** Review #82 against the shared Reporting adapter. Review #81 separately for
installed bundle status.

**S4: reporting and Upper Body.** Select the Reporting base and reuse its freshness adapter in
consumers. #55 supplies read-only model resources. #86 supplies the page. Bind #76 and #77 only
after the relevant contracts are accepted. Keep read-only cards and Operate unavailable if the
RC.2 contract cutoff is missed.

**S5: consolidation.** Confirm one web app, the selected launch profile and the pinned manifest.
Refresh this inventory when the merge queue changes.

## 6. Decisions needed

| Decision | Owner | Blocks |
|---|---|---|
| Accept I8 (#38), C9 (#42), status/stop scope (#31) | interfaces + software lead | UI status panel, any UI consuming base messages |
| Adopt/adapt/reject on the draft batch | Mohamed (code owner, #27) | S1 |
| Confirm UI is RC.2 and the twin profile is the demo vehicle | Alex | S2–S4 framing |

## 7. Risks

- **The four-publisher problem returns.** It was fixed in #50; any new screen that publishes motion
  re-opens finding 6 on #90. One publisher per topic, tested, not reviewed by eye.
- **Integration batch mistaken for a merge plan.** #56 is closed. Review and land changes individually.
- **Twin evidence carried between revisions.** Use #80's pinned run within its recorded scope.
- **A stale browser tab.** Allowlisting helps only if `/cmd_vel` is not publishable at all; a tab that
  survived a reload must not be able to drive.
- **Interface drift.** Eighteen drafts written before I8 landed will contain hand-rolled status fields —
  and the gripper semantics change (4.1) has already invalidated any open/closed mapping in the UI.
- **A status panel that believes odometry in SIL.** See 4.3: the twin's odom is not yet truthful.

## 8. Agreed

**Mohamed (code owner), 26 Nov 09:43:** the plan in #68 is accepted. **No #56 — one decision per PR.**
Order as above: #64/#63 first, then the four stacks, #62 last (after platform-sw #90). Work starts
**Monday 30 November**, after the rc.1 tag.

That settles the three things that were open: the batch does not merge as one; the bridge contract is
decided before any consumer moves; the twin view stays off the critical path.

## 9. Merge queue preparation

Use the dated inventory in section 1. Verify each draft's actual base and current-head CI before
adoption. The maps and navigation stacks retain their dependency order. #61 is on a fork and its
author needs to update it after the Reporting base is selected. Review the twin work in #80.

## 9a. Rebasing rule: `STATE.md` is append-only

`STATE.md` is not a shared document that can be resolved by picking a side — it is a ledger in which
each item owns one section (B1–B10, A1, A2, …). A rebase that keeps the target's copy and drops the
branch's hunk silently deletes that item's section, and the loss is invisible in the diff of the code
being reviewed.

This happened during the rebase queue on #54: its A2 Reporting Mode section was resolved to `main`'s
copy and removed, and the author had to restore it in `316a8415`. The other twelve branches were
checked — #41, #42, #49, #51 have no section of their own (main already carries B2, B3, B10, B9) and
#55 never touched the file, so #54 was the only loss, but the rule exists because the failure mode is
silent.

**Rule for every rebase in this queue:**

1. On a `STATE.md` conflict, keep the target's *existing* sections verbatim.
2. Re-append the branch's own section under the target's last section — do not replace the file.
3. If the section already exists on the target, merge the two by item id, never by line position.
4. Refresh the `Last updated:` line and the base SHA only if they are wrong; a stale date is not a
   conflict.

A branch whose `STATE.md` is byte-identical to the target's after a rebase should be treated as
suspicious: either it never added a section, or the rebase dropped one.

## 10. Next steps

1. Confirm the refreshed sequencing proposal with the release and UI owners.
2. Resolve the main link check through #87 and verify it after merge.
3. Review the queued changes in dependency order and carry the shared adapter into Upper Body.
