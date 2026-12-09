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
  // When each joint was last reported, separately. A single timestamp for the map
  // lets a partial message refresh joints it did not contain (review, 8 Dec).
  const [timestamps, setTimestamps] = useState({});
  // The joints the most recent message actually carried. A merged value map alone
  // cannot answer "is this joint in the current sample?", and answering that from
  // the map is what let a partial message read as a complete pose.
  const [sampleJoints, setSampleJoints] = useState([]);
  const topicRef = useRef(null);
  // Expected joint names for the subscription callback. A ref so that a new
  // jointNames array does not tear down and reopen the subscription.
  const jointNamesRef = useRef(jointNames);

  useEffect(() => {
    setValues((prev) => {
      // Description mode drives the sliders, so a joint with no value needs a
      // starting position and zero is the honest one there.
      //
      // Live mode does NOT seed: a joint nobody has reported must stay absent so
      // a consumer can tell "0.000 rad" from "no data". Seeding zeros here is what
      // made a 3D pose look real while the status cards said UNKNOWN (RC2-U05a
      // review). Any previous values are also dropped when the joint set changes,
      // because they belong to the old robot description.
      if (mode === "live") return {};
      // Keep a value the operator already set for a joint that still exists; only
      // genuinely new joints start at zero, so a re-render cannot reset sliders.
      const next = {};
      jointNames.forEach((name) => {
        next[name] = name in prev ? prev[name] : 0;
      });
      return next;
    });
  }, [jointNames, mode]);

  useEffect(() => {
    jointNamesRef.current = jointNames;
  }, [jointNames]);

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
      // Only joints the model actually has are kept, but "the model has it" is
      // asked of jointNames, not of the values already collected: in live mode the
      // values start empty, so an "already present" test would reject every first
      // sample. Anything else the message carries is ignored rather than shown.
      const known = new Set(jointNamesRef.current);
      // A joint counts as present only when it carried a usable position. A null
      // or NaN entry is a joint the robot did NOT report: ROS often sends NaN as
      // null over JSON, and counting it as present made the pose read "live" with
      // a joint that has no value at all (review, 9 Dec).
      const usable = (name, index) =>
        known.has(name) && typeof positions[index] === "number" && Number.isFinite(positions[index]);

      setValues((prev) => {
        const next = { ...prev };
        names.forEach((name, index) => {
          if (usable(name, index)) next[name] = positions[index];
        });
        return next;
      });
      setSampleJoints(names.filter(usable));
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
      setSampleJoints([]);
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

  return { values, timestamps, sampleJoints, setJointValue, resetJoints, liveConnected, lastUpdateAt };
}
