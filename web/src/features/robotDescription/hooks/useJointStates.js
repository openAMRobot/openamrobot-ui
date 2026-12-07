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
      setLiveConnected(true);
      const names = msg.name || [];
      const positions = msg.position || [];
      // Membership is decided against the model's joint list, not against the
      // previous value map: in live mode the map starts empty, so "already in
      // next" would discard every first sample. Read through a ref because this
      // callback is created once per (mode, ros) and the list arrives later.
      const allowed = new Set(jointNamesRef.current);
      setValues((prev) => {
        const next = { ...prev };
        names.forEach((name, index) => {
          const position = positions[index];
          if (allowed.has(name) && typeof position === "number" && Number.isFinite(position)) {
            next[name] = position;
          }
        });
        return next;
      });
    });

    return () => {
      topic.unsubscribe();
      topicRef.current = null;
      setLiveConnected(false);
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

  return { values, setJointValue, resetJoints, liveConnected };
}
