import { useCallback, useEffect, useRef, useState } from "react";

import { AppConfig } from "../../../shared/constants";

/**
 * Owns joint position values for the Robot Description page.
 *
 * Description Mode: values are local UI state driven by the sliders — never
 * published anywhere.
 *
 * Live Mode: values come from AppConfig.JOINT_STATES_TOPIC
 * (sensor_msgs/JointState) and are read-only. This robot has no per-joint
 * position command interface (manual drive is one base velocity on
 * /ui/cmd_vel), so there is no real command a slider could send in Live Mode:
 * setJointValue/resetJoints are no-ops while live, by design, not an
 * oversight. A future robot with real per-joint actuation topics could wire
 * a publisher in here without changing any component that consumes this
 * hook.
 */
export default function useJointStates({ mode, ros, jointNames }) {
  const [values, setValues] = useState({});
  const [liveConnected, setLiveConnected] = useState(false);
  // Wall-clock of the last message actually received in live mode. Null means
  // nothing has arrived yet - which is different from "arrived and is zero".
  const [lastUpdateAt, setLastUpdateAt] = useState(null);
  // When each joint was last reported, separately: one timestamp for the whole map
  // lets a message about one publisher refresh another's joints (review, 8 Dec).
  const [timestamps, setTimestamps] = useState({});
  const topicRef = useRef(null);
  // The subscription outlives the joint list: a page that restores live mode from
  // localStorage subscribes before the model manifest arrives, so the callback must
  // read the current names rather than the ones captured when it was created.
  const jointNamesRef = useRef(jointNames);
  jointNamesRef.current = jointNames;
  // Distinguishes "the mode changed" (drop operator values) from "the joint list
  // refreshed" (keep what the robot reported).
  const lastModeRef = useRef(mode);

  useEffect(() => {
    const modeChanged = lastModeRef.current !== mode;
    lastModeRef.current = mode;
    if (modeChanged) {
      // Operator slider positions must not survive into live mode as telemetry,
      // and live values must not survive into description mode as operator values.
      setTimestamps({});
      setLastUpdateAt(null);
    }
    setValues((prev) => {
      // Live mode: keep only values the robot actually reported. Seeding zeros
      // here makes every joint look reported-as-zero, which is how a slider came
      // to print "0.000 rad" for a joint that never sent a message (ui#88).
      // Returning a fresh object every time makes the effect self-retrigger when
      // a caller passes an inline array - "Maximum update depth exceeded". So
      // each branch returns `prev` unchanged when the shape already matches.
      if (mode === "live") {
        // Switching into live mode must drop the operator's description-mode
        // values, or a slider position would be presented as telemetry.
        if (modeChanged) return Object.keys(prev).length === 0 ? prev : {};
        // A manifest refresh is not a reason to forget what the robot reported:
        // drop only joints that left the model.
        const allowed = new Set(jointNames);
        const keys = Object.keys(prev);
        if (keys.every((name) => allowed.has(name))) return prev;
        const kept = {};
        keys.forEach((name) => {
          if (allowed.has(name)) kept[name] = prev[name];
        });
        return kept;
      }
      // Description mode: the slider position is operator-owned, so a joint with
      // no value yet starts at zero, and a re-render must not reset one the
      // operator already moved.
      const prevKeys = Object.keys(prev);
      const next = {};
      jointNames.forEach((name) => {
        next[name] = name in prev ? prev[name] : 0;
      });
      const unchanged =
        prevKeys.length === jointNames.length && jointNames.every((name) => name in prev);
      return unchanged ? prev : next;
    });
  }, [jointNames, mode]);

  useEffect(() => {
    if (mode !== "live" || !ros || !window.ROSLIB) {
      setLiveConnected(false);
      return undefined;
    }

    const topic = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.JOINT_STATES_TOPIC,
      messageType: "sensor_msgs/JointState",
    });
    topicRef.current = topic;

    topic.subscribe((msg) => {
      const receivedAt = Date.now();
      setLiveConnected(true);
      setLastUpdateAt(receivedAt);
      const names = msg.name || [];
      const positions = msg.position || [];
      // Membership is decided against the model's joint list, not against the
      // previous value map: in live mode the map starts empty, so "already in
      // next" would discard every first sample. Read through a ref because this
      // callback is created once per (mode, ros) and the list arrives later.
      const allowed = new Set(jointNamesRef.current);
      // A joint is part of this sample only if the model has it and it carried a
      // usable position. A null or NaN entry is a joint the robot did NOT report:
      // ROS often sends NaN as null over JSON.
      const usable = (name, index) =>
        allowed.has(name) && typeof positions[index] === "number" && Number.isFinite(positions[index]);

      setValues((prev) => {
        const next = { ...prev };
        names.forEach((name, index) => {
          if (usable(name, index)) next[name] = positions[index];
        });
        return next;
      });
      // Stamp only the joints this message carried, so a joint that stops being
      // reported goes stale on its own age instead of borrowing another
      // publisher's message.
      setTimestamps((prev) => {
        const next = { ...prev };
        names.forEach((name, index) => {
          if (usable(name, index)) next[name] = receivedAt;
        });
        return next;
      });
    });

    return () => {
      topic.unsubscribe();
      topicRef.current = null;
      setLiveConnected(false);
      // Drop the values on teardown: keeping them across a reconnect is how a
      // panel shows a pose from before the outage as if it were current.
      setValues({});
      setTimestamps({});
      setLastUpdateAt(null);
    };
  }, [mode, ros]);

  const setJointValue = useCallback(
    (name, value) => {
      if (mode === "live") return;
      setValues((prev) => ({ ...prev, [name]: value }));
    },
    [mode],
  );

  const resetJoints = useCallback(() => {
    if (mode === "live") return;
    setValues((prev) => {
      const next = {};
      Object.keys(prev).forEach((name) => {
        next[name] = 0;
      });
      return next;
    });
  }, [mode]);

  return { values, timestamps, setJointValue, resetJoints, liveConnected, lastUpdateAt };
}
