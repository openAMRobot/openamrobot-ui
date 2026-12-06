import React from "react";
import { act, render, screen } from "@testing-library/react";
import "@testing-library/jest-dom";

import {
  JOINT_STALE_AFTER_MS,
  POSE_LIVE,
  POSE_PARTIAL,
  POSE_STALE,
  POSE_UNKNOWN,
  jointPoseState,
  poseLabel,
  useFreshnessNow,
} from "./jointPoseFreshness";

const NOW = 1_700_000_000_000;

describe("jointPoseState", () => {
  it("reports unknown when nothing has arrived, and applies nothing", () => {
    // The seeded-zero case the RC2-U05a review found: a joint nobody reported must
    // not be drawn at 0.000 rad.
    const state = jointPoseState({
      values: {},
      liveConnected: true,
      lastUpdateAt: null,
      expected: ["left_arm_joint_1", "right_arm_joint_1"],
      now: NOW,
    });

    expect(state.status).toBe(POSE_UNKNOWN);
    expect(state.applicable).toEqual({});
    expect(state.missing).toEqual(["left_arm_joint_1", "right_arm_joint_1"]);
    expect(poseLabel(state)).toBe("Pose unavailable");
  });

  it("reports unknown when the subscription is closed even if old values remain", () => {
    const state = jointPoseState({
      values: { left_arm_joint_1: 0.4 },
      liveConnected: false,
      lastUpdateAt: NOW - 50,
      expected: ["left_arm_joint_1"],
      now: NOW,
    });

    expect(state.status).toBe(POSE_UNKNOWN);
    expect(state.applicable).toEqual({});
  });

  it("reports a partial sample as partial, not live", () => {
    const state = jointPoseState({
      values: { left_arm_joint_1: 0.4 },
      liveConnected: true,
      lastUpdateAt: NOW - 100,
      expected: ["left_arm_joint_1", "right_arm_joint_1"],
      now: NOW,
    });

    // Not "live": part of the model has no current value, and calling that live
    // is the same lie in a smaller font.
    expect(state.status).toBe(POSE_PARTIAL);
    expect(state.applicable).toEqual({ left_arm_joint_1: 0.4 });
    expect(state.missing).toEqual(["right_arm_joint_1"]);
    expect(poseLabel(state)).toContain("1 joint unreported");
    // The missing joint is absent, not zero.
    expect(state.applicable).not.toHaveProperty("right_arm_joint_1");
  });

  it("goes stale past the threshold and stops applying the pose", () => {
    const state = jointPoseState({
      values: { left_arm_joint_1: 0.4 },
      liveConnected: true,
      lastUpdateAt: NOW - JOINT_STALE_AFTER_MS - 1,
      expected: ["left_arm_joint_1"],
      now: NOW,
    });

    expect(state.status).toBe(POSE_STALE);
    expect(state.applicable).toEqual({});
    expect(poseLabel(state)).toMatch(/^Pose stale \(/);
  });

  it("is live exactly at the threshold", () => {
    const state = jointPoseState({
      values: { left_arm_joint_1: 0.4 },
      liveConnected: true,
      lastUpdateAt: NOW - JOINT_STALE_AFTER_MS,
      expected: ["left_arm_joint_1"],
      now: NOW,
    });

    expect(state.status).toBe(POSE_LIVE);
  });

  it("goes stale on its own after the last message, with no new message to trigger it", () => {
    // The blocker from the RC2-U05a review: freshness was only evaluated when a
    // message arrived, so a stream that stopped left "Pose live" on screen forever.
    jest.useFakeTimers();
    const T0 = 1_800_000_000_000;
    jest.setSystemTime(T0);

    const lastUpdateAt = T0;
    const values = { left_arm_joint_1: 0.4 };

    const Probe = () => {
      const now = useFreshnessNow(400);
      const state = jointPoseState({
        values,
        liveConnected: true,
        lastUpdateAt,
        expected: ["left_arm_joint_1"],
        now,
      });
      return <span data-testid="badge">{poseLabel(state)}</span>;
    };

    render(<Probe />);
    expect(screen.getByTestId("badge")).toHaveTextContent("Pose live");

    // Advance past the threshold with no message; only the ticker can notice.
    act(() => {
      jest.advanceTimersByTime(JOINT_STALE_AFTER_MS + 500);
    });

    expect(screen.getByTestId("badge")).toHaveTextContent("Pose stale");
    jest.useRealTimers();
  });
});
