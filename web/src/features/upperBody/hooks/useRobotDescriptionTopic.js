import { useEffect, useState } from "react";

import { AppConfig } from "../../../shared/constants";

/**
 * Subscribes (read-only) to the robot_description that robot_state_publisher
 * publishes. Returns the latest URDF text or null. Nothing is advertised,
 * published or called.
 */
export default function useRobotDescriptionTopic({ ros }) {
  const [urdfText, setUrdfText] = useState(null);

  useEffect(() => {
    setUrdfText(null);
    if (!ros || !window.ROSLIB) {
      setUrdfText(null);
      return undefined;
    }
    let active = true, generation = 0, topic = null;
    const clear = () => {
      generation += 1;
      topic?.unsubscribe();
      topic = null;
      setUrdfText(null);
    };
    const subscribe = () => {
      clear();
      const token = generation;
      topic = new window.ROSLIB.Topic({ ros, name: AppConfig.ROBOT_DESCRIPTION_TOPIC, messageType: "std_msgs/String" });
      topic.subscribe((msg) => {
        if (active && token === generation && typeof msg?.data === "string") setUrdfText(msg.data);
      });
    };
    if (ros.isConnected !== false) subscribe();
    ros.on?.("close", clear);
    ros.on?.("connection", subscribe);
    return () => {
      active = false;
      generation += 1;
      topic?.unsubscribe();
      ros.removeListener?.("close", clear);
      ros.removeListener?.("connection", subscribe);
    };
  }, [ros]);

  return urdfText;
}
