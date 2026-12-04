<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# Camera-only operator view: integration proposal

Status: Proposed; work-package owner adoption required. Prepared 28 November 2026.
This draft now includes a narrow executable camera-view update in the existing
Camera.jsx, alongside the remaining integration proposal. It does not change
the rc.1 candidate.

Implemented: source/quality/robot changes clear the previous image and require
a fresh Start; late callbacks are ignored; retry uses a new image element;
paused/connecting/unavailable/image-received states are explicit. Capture
freshness remains unknown. Existing topic choices and HTTP transport are reused.
No ROS caller, motion command or new camera identity is added.

Component and production-browser fixture checks accompany this change. Their
executed results are recorded in the PR body; synthetic fixtures are not real
camera, ROS or MJPEG frame-freshness acceptance.

## Placement and reuse

Keep one operator application. Reuse [Camera.jsx](../web/src/components/Camera.jsx)
and its existing topic choices, runtime host/port configuration, stream profiles,
Start/Stop and fullscreen behavior. Follow the existing
[panel extension guide](extending/add-a-ui-panel.md).
Decide with the UI owner whether the existing camera panel is sufficient or
should be placed in an existing operator/Digital Twin tab. Do not create
another ROS connection, backend, navigation stack or competing camera viewer.

Overlap inventory reviewed: [UI #68](https://github.com/openAMRobot/openamrobot-ui/pull/68)
at 3a13598, [#55](https://github.com/openAMRobot/openamrobot-ui/pull/55)
at 0d4caf5 and [#62](https://github.com/openAMRobot/openamrobot-ui/pull/62)
at 796acfe. Model work belongs with #55; twin launch/status integration belongs
with #62. [Upperbody #148](https://github.com/openAMRobot/openamr-upperbody-sw/pull/148)
already records the model-side handoff. This proposal adds only the camera
decision and verification checklist. Recheck moving heads before implementation.

## Current source observation

At UI main 2cf917950adef411bbdc54381865ea137c7b2e26, Camera.jsx constructs
an HTTP MJPEG stream URL using the configured host and camera port. Its image
load/error handlers set display status; these are transport/display events,
not proof of frame freshness, robot readiness or perception correctness.
The effect clears the stream on quality/topic changes, but not explicitly on
a robot configuration change. Review connection-change handling before adding
more entry points. Do not present this observation as a runtime test.

The existing topic choices do not establish which physical camera is head,
left wrist or right wrist. No new topic name, port, schema or hardware identity
is selected by this proposal.

## Decisions needed before implementation

| Decision | Proposed owner role | Required record |
|---|---|---|
| Page/tab placement and reuse | UI work-package owner | Adopt/adapt/reject; chosen existing route |
| Actual available stream per deployment | Camera producer and upperbody owners | Topic/type/transport, source identity, profile, endpoint |
| Freshness and disconnect meanings | UI and producer owners | Timestamp/clock source, threshold and unavailable/unknown semantics |
| Network access | UI/backend owner | MJPEG endpoint exposure and access policy, separately from rosbridge |
| Future overlays | Perception owner | Accepted timestamp, frame, calibration and output contract |

Owner roles above are proposals, not assignments or accepted contracts.
A plain HTTP image load cannot establish capture time; if the stream does not
supply trustworthy timing, show freshness as unknown rather than live telemetry.

## First implementation slice

1. Reuse the current camera panel with existing configured sources only.
   Label a source by its agreed identity; unavailable identities stay unknown.
2. On robot/configuration switch, close the old image source, reset status and
   require an explicit new Start. Ignore late load/error events from the old
   source. Stop/unmount must release the stream.
3. Distinguish paused, connecting, unavailable and displayed image. Avoid
   promising that displayed means fresh. Retry must not accumulate streams.
4. Keep camera viewing read-only. Include no arm/lift/base commands, recording,
   object detections, pose estimates, overlays or readiness inference.
5. Keep existing motion/Stop UI behavior untouched; camera Start/Stop labels
   refer only to the stream.
6. Every new ROS caller updates [#64](https://github.com/openAMRobot/openamrobot-ui/pull/64)'s
   exact allowlist and classification tests in the same consuming change.
   No wildcard. A reused HTTP MJPEG viewer adds no ROSLIB caller by itself;
   review its separate HTTP boundary and do not claim the rosbridge allowlist
   protects that endpoint. Authentication remains tracked in
   [#71](https://github.com/openAMRobot/openamrobot-ui/issues/71).

## Acceptance and negative controls for the implementation PR

| Check | Expected result |
|---|---|
| Start configured test stream, then Stop | Image opens and is released; no motion publication |
| Switch topic or quality | Previous stream is cleared; selection is explicit |
| Switch robot while an old load callback is pending | Old image/status cannot appear as the new robot |
| Missing stream, image error, retry, unmount | Explicit unavailable/paused states; no leaked active stream |
| No capture timestamps | Freshness remains unknown |
| New ROS caller omitted from classification | Guard fails; exact permitted endpoint succeeds when added |
| Plain rosbridge client attempts direct final velocity publication | Existing #64 rejection remains intact |
| HTTP stream endpoint | Access behavior documented/tested separately; no claim of authentication from allowlisting |

Use mocked image callbacks for lifecycle controls and a recorded/synthetic
development stream for browser checks, with no hardware or release credentials.
Capture source revisions, exact commands, executed/skipped counts, screenshots,
JUnit and probe summary in the implementation PR. A mock proves control flow,
not a live camera or physical acceptance.

## Sequence and scope gates

Camera-only work may be prepared early under the owner's instruction. Runtime
integration follows the owner's sequence and #64's merge boundary; no changes
to the rc.1 pins or release artifacts. Combined-model PR 1 starts only after
the rc.1 tag, reusing #55 and URDF-derived lift limits. Telemetry/readiness work
waits for agreed endpoints. Manipulation controls wait for accepted I1
interfaces #36 and defined runtime controller ownership. Perception overlays
wait for an accepted perception contract.

Only the lifecycle/display slice above is implemented. Actual MJPEG camera
connection, stream freshness, ROS integration and hardware acceptance remain
unverified. See the PR for exact test commands and executed results.
The user's supplied owner instructions and public repository sources bound this
proposal; the separate UI work-package Drive document was not independently read.


## Metadata availability implementation

The camera viewer now offers a source/metadata disclosure showing the selected
configured stream and image topic. Physical camera identity, capture timestamp,
coordinate frame and calibration ID display Not reported. These are unknowns,
not fabricated or approved metadata bindings. No generic stream is silently
assigned to a head, wrist or base role. Camera display remains independent of
a detector; images alone do not establish perception targets.

Source check on 28 November 2026: interfaces main a029d2c still marks the C9
dataset contract Proposed; upperbody #90 at 6d42390 is a Proposed perception
interface needing a contract change request. Recording-role names do not
authorize runtime topics. Actual role bindings and metadata display values
remain blocked on the corresponding owner-approved producer/profile. No
overlay or motion integration is implemented or claimed.
