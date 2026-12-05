import React from "react";
import { act, render, screen } from "@testing-library/react";
import "@testing-library/jest-dom";

import useJointStates from "./useJointStates";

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
  const { values, liveConnected, lastUpdateAt } = useJointStates({ mode, ros, jointNames });
  return (
    <>
      <span data-testid="values">{JSON.stringify(values)}</span>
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
});
