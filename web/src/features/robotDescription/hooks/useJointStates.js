import { useCallback, useEffect, useRef, useState } from "react";
import { AppConfig } from "../../../shared/constants";
import { createFreshnessTracker, readJointState, STALE_FLOOR_MS } from "../../upperBody/jointGroupFreshness";

// Description Mode edits local visualization only; Live Mode only subscribes.
export default function useJointStates({ mode, ros, jointNames, homeValues = {} }) {
  const [values, setValues] = useState({});
  const [liveConnected, setLiveConnected] = useState(false);
  const jointKey = JSON.stringify(jointNames);
  const homeKey = JSON.stringify(homeValues);
  const liveModel = useRef({ names: [], refresh: null });
  const previousLocalModel = useRef(null);

  useEffect(() => {
    const names = JSON.parse(jointKey);
    liveModel.current.names = names;
    if (mode === "live") {
      previousLocalModel.current = null;
      liveModel.current.refresh?.();
      return;
    }
    const homes = JSON.parse(homeKey);
    const keepEdits = previousLocalModel.current === homeKey;
    previousLocalModel.current = homeKey;
    setValues((previous) => Object.fromEntries(names.map((name) => [
      name,
      keepEdits && Number.isFinite(previous[name]) ? previous[name] : (Number.isFinite(homes[name]) ? homes[name] : 0),
    ])));
    setLiveConnected(false);
  }, [mode, jointKey, homeKey]);

  useEffect(() => {
    if (mode !== "live") return undefined;
    setValues({});
    setLiveConnected(false);
    if (!ros || !window.ROSLIB) return undefined;

    let active = true;
    let generation = 0;
    let topic;
    const samples = new Map();
    const refresh = () => {
      if (!active) return;
      const allowed = new Set(liveModel.current.names);
      const next = {};
      const now = Date.now();
      samples.forEach(({ tracker, value }, name) => {
        if (!allowed.has(name)) {
          samples.delete(name);
          return;
        }
        const status = tracker.jointStatus(name, now);
        if (status.state === "updating" || (status.state === "measuring" && status.ageMs <= STALE_FLOOR_MS)) {
          next[name] = value;
        }
      });
      setValues(next);
      setLiveConnected(Object.keys(next).length > 0);
    };
    liveModel.current.refresh = refresh;

    const clear = () => {
      generation += 1;
      topic?.unsubscribe();
      topic = undefined;
      samples.clear();
      refresh();
    };
    const subscribe = () => {
      clear();
      const token = generation;
      topic = new window.ROSLIB.Topic({
        ros,
        name: AppConfig.JOINT_STATES_TOPIC,
        messageType: "sensor_msgs/JointState",
      });
      topic.subscribe((message) => {
        if (!active || token !== generation) return;
        const packet = readJointState(message);
        const allowed = new Set(liveModel.current.names);
        const now = Date.now();
        Object.entries(packet.valid).forEach(([name, value]) => {
          if (!allowed.has(name)) return;
          const tracker = samples.get(name)?.tracker ?? createFreshnessTracker([{ id: name, joints: [name] }]);
          tracker.record({ valid: { [name]: value } }, now);
          samples.set(name, { tracker, value });
        });
        packet.invalid.forEach((name) => samples.get(name)?.tracker.record({ invalid: [name] }, now));
        refresh();
      });
    };
    if (ros.isConnected !== false) subscribe();
    ros.on?.("close", clear);
    ros.on?.("connection", subscribe);
    const timer = setInterval(refresh, STALE_FLOOR_MS);
    return () => {
      active = false;
      liveModel.current.refresh = null;
      clearInterval(timer);
      topic?.unsubscribe();
      ros.removeListener?.("close", clear);
      ros.removeListener?.("connection", subscribe);
    };
  }, [mode, ros]);

  const setJointValue = useCallback((name, value) => {
    if (mode === "live" || !Number.isFinite(value) || !JSON.parse(jointKey).includes(name)) return;
    setValues((previous) => ({ ...previous, [name]: value }));
  }, [mode, jointKey]);

  const resetJoints = useCallback(() => {
    if (mode === "live") return;
    const homes = JSON.parse(homeKey);
    setValues(Object.fromEntries(JSON.parse(jointKey).map((name) => [
      name,
      Number.isFinite(homes[name]) ? homes[name] : 0,
    ])));
  }, [mode, jointKey, homeKey]);

  return { values, setJointValue, resetJoints, liveConnected };
}
