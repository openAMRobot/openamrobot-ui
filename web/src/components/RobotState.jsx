import React, { useState, useEffect } from "react";

import { useRos } from "../app/App";
import { AppConfig } from "../shared/constants/index";
import { MetricCard, StatusBadge } from "../shared/ui/Dashboard";

const quatToYaw = (q) =>
  Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));

const State = ({ compact = false }) => {
  const ros = useRos();

  const [linear, setLinear] = useState("0.00");
  const [angular, setAngular] = useState("0.00");
  // Map pose from AMCL only. Until the first AMCL message there is no map
  // position: wheel odometry starts at 0, 0 wherever the robot was switched
  // on, so showing it under "Map position" would read as a place on the map.
  const [mapPose, setMapPose] = useState(null);

  useEffect(() => {
    if (!ros || !window.ROSLIB) return;

    // Position from AMCL (accurate, map-corrected)
    const amclTopic = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.AMCL_POSE_TOPIC,
      messageType: "geometry_msgs/PoseWithCovarianceStamped",
    });

    amclTopic.subscribe((msg) => {
      const pos = msg?.pose?.pose?.position;
      const ori = msg?.pose?.pose?.orientation;
      if (!pos || !ori) return;
      setMapPose({
        x: pos.x.toFixed(2),
        y: pos.y.toFixed(2),
        heading: (quatToYaw(ori) * (180 / Math.PI)).toFixed(1),
      });
    });

    // Velocity from odom (continuous, real-time)
    const odomTopic = new window.ROSLIB.Topic({
      ros,
      name: AppConfig.ROBOT_POSE_TOPIC,
      messageType: "nav_msgs/Odometry",
    });

    odomTopic.subscribe((msg) => {
      const vel = msg?.twist?.twist;
      if (!vel) return;
      setLinear(vel.linear.x.toFixed(2));
      setAngular(vel.angular.z.toFixed(2));
    });

    return () => {
      amclTopic.unsubscribe();
      odomTopic.unsubscribe();
    };
  }, [ros]);

  return (
    <div
      className={`grid w-full min-w-0 grid-cols-1 sm:grid-cols-2 ${compact ? "gap-2" : "gap-3"}`}
    >
      <MetricCard
        compact={compact}
        label="Linear velocity"
        value={linear}
        unit="m/s"
        meta={
          <span
            className="font-[RobotoMono]"
            title="Radians per second — how fast the robot is turning in place"
          >
            Angular{" "}
            <strong className="font-semibold text-textWhiteHover">
              {angular}
            </strong>{" "}
            rad/s
          </span>
        }
      />
      <MetricCard
        compact={compact}
        label="Map position"
        value={mapPose ? `${mapPose.x}, ${mapPose.y}` : "No pose"}
        unit={mapPose ? "m" : undefined}
        meta={
          <div className="flex flex-col gap-1">
            <span className="text-[10px] text-themeTextGray/70">
              X / Y coordinates
            </span>
            <div className="flex flex-wrap items-center justify-between gap-2">
              <span className="font-[RobotoMono]">
                Heading{" "}
                <strong className="font-semibold text-textWhiteHover">
                  {mapPose ? `${mapPose.heading}°` : "—"}
                </strong>
              </span>
              <span
                title={
                  mapPose
                    ? "AMCL — position corrected against the map"
                    : "No AMCL pose yet, so the position on the map is unknown. Wheel odometry is not shown here: it is not a map position."
                }
              >
                <StatusBadge
                  status={mapPose ? "online" : "unknown"}
                  label={mapPose ? "Map-corrected" : "Not localized"}
                />
              </span>
            </div>
          </div>
        }
      />
    </div>
  );
};

export default State;
