import React from "react";
import { act, render, renderHook, screen } from "@testing-library/react";
import "@testing-library/jest-dom";

import useJointStates from "./useJointStates";
import { jointPoseState, poseLabel, useFreshnessNow } from "../jointPoseFreshness";
import JointSliderPanel from "../components/JointSliderPanel";

// The hook is where the defect actually lived: it seeded 0 for every joint in
// every mode, so no consumer could tell "the robot reported zero" from "no
// message has arrived". The component tests could not see it because they hand
// the panel a values object directly (review on ui#89).

const JOINTS = ["joint_a", "joint_b"];
const ROS = {};

const makeRoslib = () => {
  const topics = [];
  return {
    topics,
    ROSLIB: {
      Topic: class {
        constructor({ name, messageType }) {
          this.name = name;
          this.messageType = messageType;
          topics.push(this);
        }
        subscribe(callback) {
          this.callback = callback;
        }
        unsubscribe() {
          this.callback = undefined;
        }
      },
    },
  };
};

describe("useJointStates", () => {
  it("keeps live-mode values empty until the robot reports something", () => {
    const { result } = renderHook(() => useJointStates({ mode: "live", ros: null, jointNames: JOINTS }));
    // No fabricated zeros: a joint that never sent a message is absent, which is
    // what lets the panel say UNKNOWN instead of 0.000 rad.
    expect(result.current.values).toEqual({});
  });

  it("stores only the joints a message carries, ignoring unknown names and NaN", () => {
    const roslib = makeRoslib();
    window.ROSLIB = roslib.ROSLIB;
    const { result } = renderHook(() => useJointStates({ mode: "live", ros: ROS, jointNames: JOINTS }));

    act(() => {
      roslib.topics[0].callback({
        name: ["joint_a", "not_in_model", "joint_b"],
        position: [0.5, 1.2, Number.NaN],
      });
    });

    expect(result.current.values).toEqual({ joint_a: 0.5 });
    expect(result.current.liveConnected).toBe(true);
    delete window.ROSLIB;
  });

  it("seeds operator-owned zeros in description mode and preserves them", () => {
    const { result, rerender } = renderHook(
      ({ names }) => useJointStates({ mode: "description", ros: null, jointNames: names }),
      { initialProps: { names: JOINTS } },
    );

    expect(result.current.values).toEqual({ joint_a: 0, joint_b: 0 });

    act(() => result.current.setJointValue("joint_a", 1.1));
    expect(result.current.values.joint_a).toBe(1.1);

    // A joint list refresh must not reset what the operator set.
    rerender({ names: [...JOINTS] });
    expect(result.current.values.joint_a).toBe(1.1);
  });

  it("drops the seeded values when the mode switches to live", () => {
    const { result, rerender } = renderHook(
      ({ mode }) => useJointStates({ mode, ros: null, jointNames: JOINTS }),
      { initialProps: { mode: "description" } },
    );
    expect(result.current.values).toEqual({ joint_a: 0, joint_b: 0 });

    rerender({ mode: "live" });
    // Otherwise the operator's slider positions would be presented as telemetry.
    expect(result.current.values).toEqual({});
  });
});

describe("JointSliderPanel through the hook", () => {
  const robot = {
    joints: {
      j1: { name: "joint_a", urdfName: "joint_a", jointType: "revolute", limit: { lower: -1, upper: 1 } },
    },
  };

  it("prints no numeric reading at all when the hook has no sample", () => {
    const Probe = () => {
      const { values } = useJointStates({ mode: "live", ros: null, jointNames: ["joint_a"] });
      return (
        <JointSliderPanel
          robot={robot}
          jointValues={values}
          mode="live"
          onSetJointValue={() => {}}
          onReset={() => {}}
        />
      );
    };

    render(<Probe />);
    expect(screen.getByText("UNKNOWN")).toBeInTheDocument();
    // The negative assertion, scoped to the measured-value element: no reading at
    // all. The limit labels below the slider are printed in the same "rad (deg)"
    // format, so a page-wide query would read a model limit as a value.
    const reading = screen.getByTestId("joint-value-joint_a");
    expect(reading).toHaveAttribute("data-value-source", "measured");
    expect(reading).toHaveTextContent(/^UNKNOWN$/);
    expect(reading.textContent).not.toMatch(/rad/);
    expect(screen.queryByText(/0\.000 rad/)).toBeNull();
  });

  it("stores samples that arrive after the joint list resolves", () => {
    // Live mode is restored from localStorage before the model manifest arrives,
    // so the subscription is created with an empty list. Reading jointNames from
    // the closure dropped every sample until the user toggled modes.
    const roslib = makeRoslib();
    window.ROSLIB = roslib.ROSLIB;
    const { result, rerender } = renderHook(
      ({ names }) => useJointStates({ mode: "live", ros: ROS, jointNames: names }),
      { initialProps: { names: [] } },
    );

    rerender({ names: JOINTS });

    act(() => {
      roslib.topics[0].callback({ name: ["joint_a"], position: [0.5] });
    });

    expect(result.current.values).toEqual({ joint_a: 0.5 });
    expect(result.current.liveConnected).toBe(true);
    delete window.ROSLIB;
  });

  it("keeps reported telemetry when the joint list refreshes", () => {
    const roslib = makeRoslib();
    window.ROSLIB = roslib.ROSLIB;
    const { result, rerender } = renderHook(
      ({ names }) => useJointStates({ mode: "live", ros: ROS, jointNames: names }),
      { initialProps: { names: JOINTS } },
    );

    act(() => {
      roslib.topics[0].callback({ name: ["joint_a"], position: [0.5] });
    });

    // A manifest refresh must not blank the panel back to UNKNOWN.
    rerender({ names: [...JOINTS] });
    expect(result.current.values).toEqual({ joint_a: 0.5 });

    // A joint that left the model is dropped.
    rerender({ names: ["joint_b"] });
    expect(result.current.values).toEqual({});

    delete window.ROSLIB;
  });
});

describe("useJointStates freshness", () => {
  beforeEach(() => jest.useFakeTimers());
  afterEach(() => jest.useRealTimers());

  const mount = (names = JOINTS) => {
    const roslib = makeRoslib();
    window.ROSLIB = roslib.ROSLIB;
    const hook = renderHook(() => useJointStates({ mode: "live", ros: ROS, jointNames: names }));
    return { roslib, ...hook };
  };

  it("stamps only the joints a message carried", () => {
    jest.setSystemTime(1_800_000_000_000);
    const T0 = Date.now();
    const { roslib, result } = mount();

    act(() => roslib.topics[0].callback({ name: JOINTS, position: [0.1, 0.2] }));
    expect(result.current.timestamps).toEqual({ joint_a: T0, joint_b: T0 });

    act(() => jest.advanceTimersByTime(600));
    act(() => roslib.topics[0].callback({ name: ["joint_a"], position: [0.15] }));
    expect(result.current.timestamps.joint_a).toBe(T0 + 600);
    expect(result.current.timestamps.joint_b).toBe(T0);
  });

  it("does not count a joint as reported when its position is null or NaN", () => {
    const { roslib, result } = mount();
    act(() => roslib.topics[0].callback({ name: JOINTS, position: [1.0, null] }));
    expect(result.current.values).toEqual({ joint_a: 1.0 });
    expect(result.current.timestamps).not.toHaveProperty("joint_b");
  });

  it("leaves the omitted joint stale after full -> partial A -> partial B", () => {
    jest.setSystemTime(1_800_000_000_000);
    const { roslib, result } = mount();

    act(() => roslib.topics[0].callback({ name: JOINTS, position: [0.1, 0.2] }));
    act(() => jest.advanceTimersByTime(100));
    act(() => roslib.topics[0].callback({ name: ["joint_a"], position: [0.15] }));
    act(() => jest.advanceTimersByTime(1200));
    act(() => roslib.topics[0].callback({ name: ["joint_b"], position: [0.25] }));

    const state = jointPoseState({
      values: result.current.values,
      timestamps: result.current.timestamps,
      liveConnected: result.current.liveConnected,
      lastUpdateAt: result.current.lastUpdateAt,
      expected: JOINTS,
      now: Date.now(),
    });
    expect(state.status).toBe("stale");
    expect(state.ageMs).toBe(1200);
  });

  it("is live when two publishers alternate partial messages", () => {
    // The mock bringup: joint_state_broadcaster carries arms and lift, the wheel
    // stub carries the base. No single message covers the model.
    jest.setSystemTime(1_800_000_000_000);
    const { roslib, result } = mount();

    act(() => roslib.topics[0].callback({ name: ["joint_a"], position: [0.1] }));
    act(() => jest.advanceTimersByTime(100));
    act(() => roslib.topics[0].callback({ name: ["joint_b"], position: [0.2] }));

    const state = jointPoseState({
      values: result.current.values,
      timestamps: result.current.timestamps,
      liveConnected: result.current.liveConnected,
      lastUpdateAt: result.current.lastUpdateAt,
      expected: JOINTS,
      now: Date.now(),
    });
    expect(state.status).toBe("live");
    expect(state.missing).toEqual([]);
  });
});
