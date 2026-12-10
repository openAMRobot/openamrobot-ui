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
    expect(state.missing).toEqual(["right_arm_joint_1"]);
    expect(poseLabel(state)).toContain("1 joint unreported");
    // The missing joint is absent, not zero.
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

  it("does not let a partial sample refresh a joint it did not contain", () => {
    // The 8 Dec review's sequence: A and B arrive, then A alone, then B alone.
    // With one timestamp for the whole map, B's freshness would be borrowed from
    // a message that said nothing about B.
    const expected = ["joint_a", "joint_b"];
    const values = { joint_a: 0.1, joint_b: 0.2 };
    const T0 = 1_800_000_000_000;

    const state = jointPoseState({
      values,
      timestamps: { joint_a: T0 + 100, joint_b: T0 + 1300 },
      liveConnected: true,
      lastUpdateAt: T0 + 1300,
      expected,
      now: T0 + 1300,
    });

    // A was last reported 1.2 s ago; B arrived just now. The pose is only as
    // current as its oldest joint.
    expect(state.status).toBe(POSE_STALE);
    expect(state.ageMs).toBe(1200);
  });

  it("is live only when every joint has its own fresh timestamp", () => {
    const expected = ["joint_a", "joint_b"];
    const T0 = 1_800_000_000_000;
    const state = jointPoseState({
      values: { joint_a: 0.1, joint_b: 0.2 },
      timestamps: { joint_a: T0 - 100, joint_b: T0 - 200 },
      liveConnected: true,
      lastUpdateAt: T0 - 100,
      expected,
      now: T0,
    });
    expect(state.status).toBe(POSE_LIVE);
    expect(state.ageMs).toBe(200);
  });

  it("reports a joint missing from the latest sample as partial, not live", () => {
    const T0 = 1_800_000_000_000;
    const state = jointPoseState({
      values: { joint_a: 0.1 },
      timestamps: { joint_a: T0 },
      liveConnected: true,
      lastUpdateAt: T0,
      expected: ["joint_a", "joint_b"],
      now: T0,
    });
    expect(state.status).toBe(POSE_PARTIAL);
    expect(state.missing).toEqual(["joint_b"]);
  });


  it('is live when two publishers alternate partial messages that together cover all joints', () => {
    const T0 = 1_800_000_000_000;
    const expected = ['joint_a', 'joint_b', 'joint_c'];

    const state = jointPoseState({
      values: { joint_a: 0.1, joint_b: 0.2, joint_c: 0.3 },
      timestamps: {
        joint_a: T0 + 300,
        joint_b: T0 + 300,
        joint_c: T0 + 200,
      },
      liveConnected: true,
      lastUpdateAt: T0 + 300,
      expected,
      now: T0 + 300,
    });

    expect(state.status).toBe(POSE_LIVE);
    expect(state.missing).toEqual([]);
    expect(state.ageMs).toBe(100);
  });

});
