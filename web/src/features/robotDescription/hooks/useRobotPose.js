import { useEffect, useState } from "react";

import { AppConfig } from "../../../shared/constants";

const quatToYaw = (q) =>
  Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));

/**
 * Robot's real-world pose in the map frame, Live Mode only.
 *
 * From AMCL only (#109 follow-up, same rule as RobotState.jsx). Wheel odometry is
 * not used, not even until the first AMCL pose: it is in the odom frame and starts
 * at 0, 0 wherever the robot was switched on, so placing the model at it next to
 * Nav2's path (map frame) would draw the robot in the wrong place. Until the first
 * AMCL pose, pose and source are null and the model stays at the origin.
 * /ui/amcl_pose is relayed as a volatile topic, so a page opened after AMCL's last
 * publish has no pose until AMCL publishes again: null means "no pose received
 * here", not "the robot is not localized".
 */
export default function useRobotPose({ mode, ros }) {
  const [pose, setPose] = useState(null);
  const [source, setSource] = useState(null);

  useEffect(() => {
    if (mode !== "live" || !ros || !window.ROSLIB) {
      setPose(null);
      setSource(null);
      return undefined;
    }

    const amclTopic = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.AMCL_POSE_TOPIC,
      messageType: "geometry_msgs/PoseWithCovarianceStamped",
    });
    amclTopic.subscribe((msg) => {
      const pos = msg?.pose?.pose?.position;
      const ori = msg?.pose?.pose?.orientation;
      if (!pos || !ori) return;
      setSource("amcl");
      setPose({ x: pos.x, y: pos.y, yaw: quatToYaw(ori) });
    });

    return () => {
      amclTopic.unsubscribe();
      setPose(null);
      setSource(null);
    };
  }, [mode, ros]);

  return { pose, source };
}
