import { act, renderHook } from "@testing-library/react";

import useRobotPose from "./useRobotPose";
import { AppConfig } from "../../../shared/constants";
import {
  installMockRoslib,
  uninstallMockRoslib,
} from "../../../shared/motion/testing/mockRoslib";

// Wheel odometry near its start point (the bench case of #109): it must never become the map pose.
const odom = {
  pose: {
    pose: {
      position: { x: 0.4, y: -0.2, z: 0 },
      orientation: { x: 0, y: 0, z: 0, w: 1 },
    },
  },
  twist: { twist: { linear: { x: 0.1 }, angular: { z: 0 } } },
};
// AMCL at (1.5, 2.5), yaw 90 degrees.
const amcl = {
  pose: {
    pose: {
      position: { x: 1.5, y: 2.5, z: 0 },
      orientation: { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 },
    },
  },
};

let mock;
const ros = {};
beforeEach(() => {
  mock = installMockRoslib();
});
afterEach(() => uninstallMockRoslib());

const emit = (name, msg) =>
  act(() => mock.topicsNamed(name).forEach((t) => t.emit(msg)));

describe("useRobotPose (map pose for the 3D model)", () => {
  it("has no pose before any message", () => {
    const { result } = renderHook(() => useRobotPose({ mode: "live", ros }));
    expect(result.current).toEqual({ pose: null, source: null });
  });

  it("does not use wheel odometry as a map pose when there is no AMCL pose", () => {
    const { result } = renderHook(() => useRobotPose({ mode: "live", ros }));
    emit(AppConfig.ROBOT_POSE_TOPIC, odom);
    expect(result.current).toEqual({ pose: null, source: null });
    expect(mock.topicsNamed(AppConfig.ROBOT_POSE_TOPIC)).toHaveLength(0);
  });

  it("uses the AMCL pose once it arrives, and odometry after it changes nothing", () => {
    const { result } = renderHook(() => useRobotPose({ mode: "live", ros }));
    emit(AppConfig.ROBOT_POSE_TOPIC, odom);
    emit(AppConfig.AMCL_POSE_TOPIC, amcl);
    emit(AppConfig.ROBOT_POSE_TOPIC, odom);
    expect(result.current.source).toBe("amcl");
    expect(result.current.pose.x).toBe(1.5);
    expect(result.current.pose.y).toBe(2.5);
    expect(result.current.pose.yaw).toBeCloseTo(Math.PI / 2);
  });

  it("subscribes to nothing outside Live Mode", () => {
    const { result } = renderHook(() =>
      useRobotPose({ mode: "description", ros }),
    );
    expect(mock.topicsNamed(AppConfig.AMCL_POSE_TOPIC)).toHaveLength(0);
    expect(result.current).toEqual({ pose: null, source: null });
  });
});
