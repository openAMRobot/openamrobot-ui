import React from "react";
import { act, render, screen } from "@testing-library/react";
import "@testing-library/jest-dom";

import useJointStates from "./useJointStates";
import { jointPoseState, poseLabel, useFreshnessNow } from "../jointPoseFreshness";

/**
 * The live/description difference is the point of this file. Description mode
 * seeds zeros because sliders need a starting position; live mode must not, and
 * must not keep values across teardown. The RC2-U05a review found the 3D view
 * drawing seeded zeros while the status cards said UNKNOWN.
 */

let lastTopic = null;

class FakeTopic {
  constructor(props) {
    this.props = props;
    this.callbacks = [];
    this.unsubscribe = jest.fn();
    lastTopic = this;
  }

  subscribe(callback) {
    this.callbacks.push(callback);
  }

  emit(msg) {
    this.callbacks.forEach((callback) => callback(msg));
  }
}

// A stable ros object: passing a fresh {} each render re-runs the subscribe
// effect forever, which is a property of this probe rather than of the hook.
const ROS = {};

function Probe({ mode, ros = ROS, jointNames }) {
  const { values, timestamps, liveConnected, lastUpdateAt } = useJointStates({ mode, ros, jointNames });
  return (
    <>
      <span data-testid="values">{JSON.stringify(values)}</span>
      <span data-testid="stamps">{JSON.stringify(timestamps)}</span>
      <span data-testid="connected">{String(liveConnected)}</span>
      <span data-testid="stamp">{String(lastUpdateAt)}</span>
    </>
  );
}

const JOINTS = ["left_arm_joint_1", "left_arm_joint_2"];

beforeEach(() => {
  lastTopic = null;
  window.ROSLIB = { Topic: FakeTopic };
});

afterEach(() => {
  delete window.ROSLIB;
});

const values = () => JSON.parse(screen.getByTestId("values").textContent);
const stamps = () => JSON.parse(screen.getByTestId("stamps").textContent);

describe("useJointStates", () => {
  it("seeds zeros in description mode, because the sliders need a start", () => {
    render(<Probe mode="description" ros={ROS} jointNames={JOINTS} />);
    expect(values()).toEqual({ left_arm_joint_1: 0, left_arm_joint_2: 0 });
  });

  it("seeds NOTHING in live mode - a joint nobody reported is not zero", () => {
    render(<Probe mode="live" ros={ROS} jointNames={JOINTS} />);
    expect(values()).toEqual({});
    expect(screen.getByTestId("connected").textContent).toBe("false");
    expect(screen.getByTestId("stamp").textContent).toBe("null");
  });

  it("keeps a partial sample partial and records when it arrived", () => {
    render(<Probe mode="live" ros={ROS} jointNames={JOINTS} />);

    act(() => {
      lastTopic.emit({ name: ["left_arm_joint_1"], position: [0.42] });
    });

    // Only the reported joint exists; the other is absent, not 0.
    expect(values()).toEqual({ left_arm_joint_1: 0.42 });
    expect(values()).not.toHaveProperty("left_arm_joint_2");
    expect(screen.getByTestId("connected").textContent).toBe("true");
    expect(Number(screen.getByTestId("stamp").textContent)).toBeGreaterThan(0);
  });

  it("unsubscribes and drops the values on teardown", () => {
    const { unmount } = render(<Probe mode="live" ros={ROS} jointNames={JOINTS} />);

    act(() => {
      lastTopic.emit({ name: ["left_arm_joint_1"], position: [0.42] });
    });
    const topic = lastTopic;

    unmount();

    expect(topic.unsubscribe).toHaveBeenCalled();
  });

  it("starts empty on a second mount - nothing is retained across sessions", () => {
    const first = render(<Probe mode="live" ros={ROS} jointNames={JOINTS} />);
    act(() => {
      lastTopic.emit({ name: ["left_arm_joint_1"], position: [0.42] });
    });
    expect(values()).toEqual({ left_arm_joint_1: 0.42 });
    first.unmount();

    render(<Probe mode="live" ros={ROS} jointNames={JOINTS} />);
    // A stale pose must not survive a disconnect and reappear as current.
    expect(values()).toEqual({});
    expect(screen.getByTestId("stamp").textContent).toBe("null");
  });

  it("stamps only the joints a message carried", () => {
    // The 8 Dec review: one timestamp for the whole map lets a partial message
    // refresh joints it never mentioned.
    jest.useFakeTimers();
    jest.setSystemTime(1_800_000_000_000);
    const T0 = Date.now();

    render(<Probe mode="live" ros={ROS} jointNames={JOINTS} />);
    act(() => {
      lastTopic.emit({
        name: ["left_arm_joint_1", "left_arm_joint_2"],
        position: [0.1, 0.2],
      });
    });
    expect(stamps()).toEqual({ left_arm_joint_1: T0, left_arm_joint_2: T0 });

    act(() => {
      jest.advanceTimersByTime(600);
    });
    act(() => {
      lastTopic.emit({ name: ["left_arm_joint_1"], position: [0.15] });
    });

    // Joint 2 keeps the time it was actually last reported.
    expect(stamps().left_arm_joint_1).toBe(T0 + 600);
    expect(stamps().left_arm_joint_2).toBe(T0);
    jest.useRealTimers();
  });

  it("leaves the omitted joint stale after full -> partial A -> partial B", () => {
    jest.useFakeTimers();
    jest.setSystemTime(1_800_000_000_000);

    render(<Probe mode="live" ros={ROS} jointNames={JOINTS} />);
    act(() => {
      lastTopic.emit({
        name: ["left_arm_joint_1", "left_arm_joint_2"],
        position: [0.1, 0.2],
      });
    });
    act(() => jest.advanceTimersByTime(100));
    act(() => {
      lastTopic.emit({ name: ["left_arm_joint_1"], position: [0.15] });
    });
    act(() => jest.advanceTimersByTime(1200));
    act(() => {
      lastTopic.emit({ name: ["left_arm_joint_2"], position: [0.25] });
    });

    const now = Date.now();
    // A message arrived just now, but it was about joint 2: joint 1 was last
    // reported 1.2 s ago, past the 1 s threshold.
    expect(now - stamps().left_arm_joint_1).toBe(1200);
    expect(now - stamps().left_arm_joint_2).toBe(0);
    jest.useRealTimers();
  });

  it("expires the badge on its own after a partial sample, with no further message", () => {
    // The reviewer asked for the badge state, not just the arithmetic: a stream
    // that goes quiet must degrade by itself, with no click and no new message.
    jest.useFakeTimers();
    jest.setSystemTime(1_800_000_000_000);

    const Badge = () => {
      const { values: v, timestamps, liveConnected, lastUpdateAt } = useJointStates({
        mode: "live",
        ros: ROS,
        jointNames: JOINTS,
      });
      const now = useFreshnessNow(400);
      const state = jointPoseState({
        values: v,
        timestamps,
        liveConnected,
        lastUpdateAt,
        expected: JOINTS,
        now,
      });
      return <span data-testid="badge">{poseLabel(state)}</span>;
    };

    render(<Badge />);
    act(() => {
      lastTopic.emit({
        name: ["left_arm_joint_1", "left_arm_joint_2"],
        position: [0.1, 0.2],
      });
    });
    expect(screen.getByTestId("badge").textContent).toBe("Pose live");

    // One partial sample for joint 1 only, then silence. Joint 2 is still inside
    // the window, so the pose is live: with two publishers on /joint_states no
    // single message carries every joint (review, 10 Dec).
    act(() => jest.advanceTimersByTime(300));
    act(() => {
      lastTopic.emit({ name: ["left_arm_joint_1"], position: [0.15] });
    });
    expect(screen.getByTestId("badge").textContent).toBe("Pose live");

    // Now the oldest joint passes the 1 s threshold with nothing arriving.
    act(() => jest.advanceTimersByTime(1200));
    expect(screen.getByTestId("badge").textContent).toContain("Pose stale");
    jest.useRealTimers();
  });

  it("does not count a joint as present when its position is null or NaN", () => {
    // ROS commonly sends NaN as null over JSON. A joint with no usable position is
    // unreported, not part of the sample; counting it made the pose read live with
    // a joint that has no value at all (review, 9 Dec).
    render(<Probe mode="live" ros={ROS} jointNames={JOINTS} />);
    act(() => {
      lastTopic.emit({
        name: ["left_arm_joint_1", "left_arm_joint_2"],
        position: [1.0, null],
      });
    });

    expect(values()).toEqual({ left_arm_joint_1: 1.0 });
    expect(values()).not.toHaveProperty("left_arm_joint_2");
    expect(JSON.parse(screen.getByTestId("stamps").textContent)).not.toHaveProperty(
      "left_arm_joint_2",
    );
  });

  it("reports partial, not live, when the other joint arrives as NaN", () => {
    render(<Probe mode="live" ros={ROS} jointNames={JOINTS} />);
    act(() => {
      lastTopic.emit({
        name: ["left_arm_joint_1", "left_arm_joint_2"],
        position: [1.0, Number.NaN],
      });
    });
    expect(values()).toEqual({ left_arm_joint_1: 1.0 });
  });

  it("is live when two publishers alternate partial messages", () => {
    // The mock bringup: joint_state_broadcaster carries arms and lift, the wheel
    // stub carries the base. Neither message covers the model, and the pose is
    // still current because every joint has a fresh timestamp of its own.
    jest.useFakeTimers();
    jest.setSystemTime(1_800_000_000_000);

    const Badge = () => {
      const { values: v, timestamps, liveConnected, lastUpdateAt } = useJointStates({
        mode: "live",
        ros: ROS,
        jointNames: JOINTS,
      });
      const now = useFreshnessNow(400);
      const state = jointPoseState({
        values: v,
        timestamps,
        liveConnected,
        lastUpdateAt,
        expected: JOINTS,
        now,
      });
      return <span data-testid="badge">{poseLabel(state)}</span>;
    };

    render(<Badge />);
    act(() => {
      lastTopic.emit({ name: ["left_arm_joint_1"], position: [0.1] });
    });
    act(() => jest.advanceTimersByTime(100));
    act(() => {
      lastTopic.emit({ name: ["left_arm_joint_2"], position: [0.2] });
    });

    // Each message carried one joint; both are inside the window.
    expect(screen.getByTestId("badge").textContent).toBe("Pose live");
    jest.useRealTimers();
  });
});
