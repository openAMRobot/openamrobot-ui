# Lesson 02 — ROS 2 Core Concepts

| Audience | Time | Prerequisites |
| --- | --- | --- |
| ROS 2 newcomers | 15 minutes | [Lesson 01](01-what-is-this-ui.md) |

## What you'll learn

You will learn the six ROS 2 concepts used throughout this UI: nodes, topics,
messages, services, actions, and launch files.

This lesson defines the vocabulary used everywhere else in these lessons and
in the codebase. Each concept links to a real example already in this
repository so the idea has a concrete anchor.

## Node

A node is one running process that does one job inside the ROS 2 graph.
Nodes don't call each other directly — they publish and subscribe to topics,
or offer/call services and actions, and the ROS 2 middleware handles
discovery and delivery between them.

This workspace's own nodes are plain Python classes that subclass
`rclpy.node.Node`. Example: the Flask web server itself is a ROS 2 node, not
just a web server that happens to sit near ROS — see the `ParamFlask(Node)`
class in
[`ros2/src/openamr_ui_package/openamr_ui_package/flask_app.py`](../../ros2/src/openamr_ui_package/openamr_ui_package/flask_app.py).
The map relay and navigation relay are separate, smaller nodes: see
[`map_relay.py`](../../ros2/src/openamr_ui_package/openamr_ui_package/map_relay.py)
and
[`nav_relays.py`](../../ros2/src/openamr_ui_package/openamr_ui_package/nav_relays.py).

## Topic

A topic is a named, typed stream of messages. Any node can publish to a
topic; any node can subscribe to it. Publishers and subscribers don't know
about each other — they only agree on a topic **name** and a message
**type**. That agreement is the whole contract (this idea is developed
further in [Lesson 10](10-topics-as-the-contract.md)).

Example: `/ui/cmd_vel` carries the manual velocity commands the UI publishes;
a platform relay checks them and passes them on, and the robot's final
`/cmd_vel` comes from the platform, never from the UI. `/odom` carries robot pose/velocity the UI subscribes to and
the robot stack publishes. Every topic name this frontend depends on is
collected in one place:
[`web/src/shared/constants/index.js`](../../web/src/shared/constants/index.js).

## Message

A message is the data structure carried on a topic — a typed record, similar
to a struct. Most messages used here come from standard ROS 2 packages
(`geometry_msgs/Twist`, `nav_msgs/OccupancyGrid`, `std_msgs/String`, and so
on). When the standard types aren't enough, this workspace defines its own in
a dedicated message package:
[`openamr_ui_msgs/msg/`](https://github.com/openAMRobot/openamrobot-interfaces/tree/50ed777be7990edbd3465f33fd97a158e7e3b88b/ros2/openamr_ui_msgs/msg).

Example: a `geometry_msgs/TwistStamped` message (the type carried on
`/ui/cmd_vel`) has a `header` with a time stamp and a `twist` with two
fields, `linear` and `angular`, each an `{x, y, z}` triple. The UI only ever
sets `linear.x` (forward/backward speed) and `angular.z` (turn rate); the
other four numbers stay zero. The stamp lets the platform drop commands that
arrive too late.

## Service

A service is a request/response call — send one request, get back exactly one
reply, synchronously from the caller's point of view. Use a service when you
need an answer, not a stream. Two examples used in this UI:

- Nav2 lifecycle nodes expose `get_state`/`change_state` services that the
  Health, Fleet, and Config pages poll and call — see
  [`web/src/components/LifecycleStatus.jsx`](../../web/src/components/LifecycleStatus.jsx).
  Example: `get_state` takes an empty request and replies with a single
  `current_state` field whose `label` is a string like `"active"`,
  `"inactive"`, or `"unconfigured"` — that string is exactly what the
  Lifecycle panel's colored dot reflects.

## Action

An action is for long-running work that a service is a poor fit for: you send
a goal, get periodic feedback while it runs, and eventually get a result — and
you can cancel it mid-flight. Nav2's `navigate_to_pose` is an action: the UI
sends a goal pose, watches feedback (distance remaining) and status
(navigating/succeeded/failed), and can cancel it. See
[`web/src/components/NavStatus.jsx`](../../web/src/components/NavStatus.jsx)
for the feedback/status side, and the cancel-goal service call in
[`web/src/pages/MapPage.jsx`](../../web/src/pages/MapPage.jsx) (also called
directly by the **Stop (software)** button in
[`web/src/components/StatusBar.jsx`](../../web/src/components/StatusBar.jsx),
visible on every page). That button also engages the platform's software stop
lock, a service call, which stays engaged until **Resume**. It is a latched
functional stop, not a physical or safety-rated emergency stop.

Concretely, that one navigation looks like three separate messages over
time: a goal pose sent once ("go to x=2, y=1"), a stream of feedback
messages while it drives (each carrying a `distance_remaining` number that
counts down), and one final status update when it's done (a numeric status
code — the UI treats `4` as succeeded, `5`/`6` as canceled/failed). A service
could not represent the "stream of feedback while it's still running" part;
that's precisely what makes this an action instead of a service.

Nav2's `compute_path_to_pose` (used by the Route page's "Plan" button, in
[`web/src/pages/RoutePage.jsx`](../../web/src/pages/RoutePage.jsx)) is also
an action, not a service, even though it behaves like a one-shot
request/response from the UI's point of view — there's no meaningful partial
result to stream while the planner runs. Every ROS2 action, including this
one, implicitly exposes a `_action/send_goal` service (submit the goal,
learn whether it was accepted) and a `_action/get_result` service (fetch the
outcome once it's done); calling those two in sequence is how the Route page
gets a planned path without needing a plain `/compute_path_to_pose` service
that doesn't actually exist on the ROS graph.

## Launch file

A launch file is a Python script that starts a group of nodes together with
their configuration, instead of starting each node by hand in its own
terminal. This workspace has a small, deliberate layering:

- [`ros2/src/openamr_ui_bringup/launch/ui.launch.py`](../../ros2/src/openamr_ui_bringup/launch/ui.launch.py) —
  the one command most people run; it just includes the package launch below.
- [`ros2/src/openamr_ui_package/launch/new_ui_launch.py`](../../ros2/src/openamr_ui_package/launch/new_ui_launch.py) —
  starts Flask, rosbridge, rosapi, the camera server, and the two relay
  nodes.
- [`ros2/src/openamr_ui_package/launch/physnode_launch.py`](../../ros2/src/openamr_ui_package/launch/physnode_launch.py) —
  optional helper nodes for map/route file management, started separately.

## Try it

For `/ui/cmd_vel`, identify the node that publishes, the topic name, and the
message type. Then explain why cancelling navigation is better represented by
a service or action operation than a continuous topic stream.

**You're ready to continue when:** you can classify a UI interaction as a
topic, service, or action and explain what a launch file starts.

## Next

[Lesson 03 — How the Browser Talks to ROS](03-how-the-browser-talks-to-ros.md)
walks through the actual chain that connects a browser tab to this graph.

---

[← Lesson 01](01-what-is-this-ui.md) · [Lesson index](README.md) ·
[Next: Lesson 03 →](03-how-the-browser-talks-to-ros.md)
