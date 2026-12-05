import { JOINT_STALE_AFTER_MS, POSE_LIVE, POSE_STALE, POSE_UNKNOWN, jointPoseState, poseLabel } from "./jointPoseFreshness";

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

  it("applies a partial sample but names what is missing", () => {
    const state = jointPoseState({
      values: { left_arm_joint_1: 0.4 },
      liveConnected: true,
      lastUpdateAt: NOW - 100,
      expected: ["left_arm_joint_1", "right_arm_joint_1"],
      now: NOW,
    });

    expect(state.status).toBe(POSE_LIVE);
    expect(state.applicable).toEqual({ left_arm_joint_1: 0.4 });
    expect(state.missing).toEqual(["right_arm_joint_1"]);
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
});
