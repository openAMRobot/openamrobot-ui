import { useCallback, useEffect, useState } from "react";
import { AppConfig } from "../../../shared/constants";
import { createFreshnessTracker, readJointState, STALE_FLOOR_MS } from "../../upperBody/jointGroupFreshness";

// Description Mode edits local visualization only; Live Mode only subscribes.
export default function useJointStates({ mode, ros, jointNames, homeValues = {} }) {
  const [values, setValues] = useState({});
  const [liveConnected, setLiveConnected] = useState(false);
  const jointKey = JSON.stringify(jointNames);
  const homeKey = JSON.stringify(homeValues);
  useEffect(() => {
    const names = JSON.parse(jointKey);
    setLiveConnected(false);
    if (mode !== "live") {
      const homes = JSON.parse(homeKey);
      setValues(Object.fromEntries(names.map((n) => [n, Number.isFinite(homes[n]) ? homes[n] : 0])));
      return undefined;
    }
    setValues({});
    if (!ros || !window.ROSLIB) return undefined;
    let active = true, generation = 0, topic, raw = {};
    let tracker = createFreshnessTracker([{id:"model",joints:names}]);
    const refresh = () => {
      if (!active) return;
      const next = {};
      names.forEach((name) => {
        const s = tracker.jointStatus(name, Date.now());
        if (s.state === "updating" || (s.state === "measuring" && s.ageMs <= STALE_FLOOR_MS)) next[name] = raw[name];
      });
      setValues(next);
      setLiveConnected(Object.keys(next).length > 0);
    };
    const clear = () => {
      generation += 1; topic?.unsubscribe(); raw = {};
      tracker = createFreshnessTracker([{id:"model",joints:names}]);
      refresh();
    };
    const subscribe = () => {
      clear();
      const token = generation;
      topic = new window.ROSLIB.Topic({ros,name:AppConfig.JOINT_STATES_TOPIC,messageType:"sensor_msgs/JointState"});
      topic.subscribe((msg) => {
        if (!active || token !== generation) return;
        const packet = readJointState(msg);
        tracker.record(packet, Date.now());
        raw = {...raw,...packet.valid};
        packet.invalid.forEach((name) => delete raw[name]);
        refresh();
      });
    };
    if (ros.isConnected !== false) subscribe();
    ros.on?.("close",clear); ros.on?.("connection",subscribe);
    const timer = setInterval(refresh, STALE_FLOOR_MS);
    return () => {
      active=false; generation+=1; clearInterval(timer); topic?.unsubscribe();
      ros.removeListener?.("close",clear); ros.removeListener?.("connection",subscribe);
    };
  }, [mode, ros, jointKey, homeKey]);
  const setJointValue = useCallback((name,value) => {
    if (mode === "live" || !Number.isFinite(value) || !JSON.parse(jointKey).includes(name)) return;
    setValues((prev) => ({...prev,[name]:value}));
  }, [mode,jointKey]);
  const resetJoints = useCallback(() => {
    if (mode === "live") return;
    const homes=JSON.parse(homeKey);
    setValues(Object.fromEntries(JSON.parse(jointKey).map((n) => [n,Number.isFinite(homes[n]) ? homes[n] : 0])));
  }, [mode,jointKey,homeKey]);
  return {values,setJointValue,resetJoints,liveConnected};
}
