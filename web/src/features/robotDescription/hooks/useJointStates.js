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
 *
 * homeValues (joint name -> position) is the combined model's home pose: in
 * Description Mode a joint the operator has not moved starts there, and "Reset
 * local pose" returns to it. It never reaches Live Mode, where a value exists only
 * if the robot reported it.
 */
const EMPTY_HOMES = {};

export default function useJointStates({ mode, ros, jointNames, homeValues = EMPTY_HOMES }) {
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
  // Callers build homeValues with useMemo or inline; key on the content so an inline
  // object does not re-run the effect on every render.
  const homeKey = JSON.stringify(homeValues || EMPTY_HOMES);
  const lastHomeKeyRef = useRef(homeKey);

  useEffect(() => {
    const modeChanged = lastModeRef.current !== mode;
    lastModeRef.current = mode;
    // A different home pose means a different model (the combined model replaced the
    // base-only one): operator positions of the old model are not carried over.
    const homesChanged = lastHomeKeyRef.current !== homeKey;
    lastHomeKeyRef.current = homeKey;
    const homes = JSON.parse(homeKey);
    const homeOf = (name) => (Number.isFinite(homes[name]) ? homes[name] : 0);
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
      // no value yet starts at its home position (0 when the model gives none),
      // and a re-render must not reset one the operator already moved.
      const prevKeys = Object.keys(prev);
      const next = {};
      jointNames.forEach((name) => {
        next[name] = name in prev && !homesChanged ? prev[name] : homeOf(name);
      });
      const unchanged =
        !homesChanged && prevKeys.length === jointNames.length && jointNames.every((name) => name in prev);
      return unchanged ? prev : next;
    });
  }, [jointNames, mode, homeKey]);

  useEffect(() => {
    if (mode !== "live" || !ros || !window.ROSLIB) {
      setLiveConnected(false);
      return undefined;
    }

    // Drop what the robot reported: keeping it across a reconnect is how a panel
    // shows a pose from before the outage as if it were current.
    // Set false on teardown: a callback roslib delivers after unsubscribe (a message
    // already in flight) must not write values into the next mode or connection.
    let active = true;
    const forget = () => {
      setLiveConnected(false);
      setValues({});
      setTimestamps({});
      setLastUpdateAt(null);
    };

    const onMessage = (msg) => {
      if (!active) return;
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
      // sensor_msgs/JointState allows an empty position array (effort-only message:
      // no position in it); a non-empty one must be as long as name, or no index can
      // be trusted to belong to its name, and the message carries no position at all.
      const matched = positions.length === names.length;
      const usable = (name, index) =>
        matched && allowed.has(name) && typeof positions[index] === "number" && Number.isFinite(positions[index]);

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
    };

    const subscribe = () => {
      if (topicRef.current) topicRef.current.unsubscribe();
      const topic = new window.ROSLIB.Topic({
        ros,
        name: AppConfig.JOINT_STATES_TOPIC,
        messageType: "sensor_msgs/JointState",
      });
      topicRef.current = topic;
      topic.subscribe(onMessage);
    };
    // rosbridge forgets subscriptions when the socket closes: on close the values
    // go (nothing current is known), and on the next connection the topic is
    // subscribed again so telemetry resumes without a page reload.
    const onClose = () => {
      if (topicRef.current) topicRef.current.unsubscribe();
      topicRef.current = null;
      forget();
    };

    subscribe();
    if (typeof ros.on === "function") {
      ros.on("close", onClose);
      ros.on("connection", subscribe);
    }

    return () => {
      active = false;
      if (typeof ros.off === "function") {
        ros.off("close", onClose);
        ros.off("connection", subscribe);
      } else if (typeof ros.removeListener === "function") {
        ros.removeListener("close", onClose);
        ros.removeListener("connection", subscribe);
      }
      if (topicRef.current) topicRef.current.unsubscribe();
      topicRef.current = null;
      // Drop the values on teardown, for the same reason as on close.
      forget();
    };
  }, [mode, ros]);

  const setJointValue = useCallback(
    (name, value) => {
      // Only a finite position for a joint of the current model: a slider of a
      // model that was just replaced must not add a joint the scene does not have.
      if (mode === "live" || !Number.isFinite(value) || !jointNamesRef.current.includes(name)) return;
      setValues((prev) => ({ ...prev, [name]: value }));
    },
    [mode],
  );

  const resetJoints = useCallback(() => {
    if (mode === "live") return;
    const homes = JSON.parse(homeKey);
    setValues((prev) => {
      const next = {};
      Object.keys(prev).forEach((name) => {
        next[name] = Number.isFinite(homes[name]) ? homes[name] : 0;
      });
      return next;
    });
  }, [mode, homeKey]);

  return { values, timestamps, setJointValue, resetJoints, liveConnected, lastUpdateAt };
}
