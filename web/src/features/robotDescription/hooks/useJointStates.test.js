import { act, renderHook } from "@testing-library/react";

import useJointStates from "./useJointStates";
import { currentJointValues, JOINT_STALE_AFTER_MS } from "../jointPoseFreshness";

// What #55 adds on top of main's hook (per-joint timestamps, values only from
// received messages, UNKNOWN when nothing arrived, mode-change reset): the combined
// model's home pose in Description Mode, a joint list guard for local edits, late
// callbacks ignored, and a resubscribe when rosbridge reconnects. Expiry is main's
// per-joint timestamp rule (jointPoseFreshness), not a second tracker.

let topics;

const makeRos = () => {
  const handlers = {};
  return {
    on: jest.fn((event, handler) => {
      handlers[event] = handler;
    }),
    off: jest.fn((event, handler) => {
      if (handlers[event] === handler) delete handlers[event];
    }),
    emit: (event) => handlers[event] && handlers[event](),
  };
};

beforeEach(() => {
  jest.useFakeTimers();
  topics = [];
  window.ROSLIB = {
    Topic: jest.fn().mockImplementation(() => {
      const t = {
        subscribe: jest.fn((cb) => {
          t.receive = cb;
        }),
        unsubscribe: jest.fn(),
      };
      topics.push(t);
      return t;
    }),
  };
});

afterEach(() => {
  jest.useRealTimers();
  delete window.ROSLIB;
});

const initial = {
  mode: "live",
  ros: {},
  jointNames: ["lift_joint", "arm"],
  homeValues: { lift_joint: 0.02, arm: 0 },
};

const current = (result) =>
  currentJointValues({
    values: result.current.values,
    timestamps: result.current.timestamps,
    liveConnected: result.current.liveConnected,
    now: Date.now(),
  });

it("keeps a reported position on effort-only input but still expires it", () => {
  const { result } = renderHook(useJointStates, { initialProps: initial });
  act(() => topics[0].receive({ name: ["lift_joint"], position: [0.2] }));
  const stamped = result.current.timestamps.lift_joint;
  act(() => jest.advanceTimersByTime(100));
  act(() => topics[0].receive({ name: ["lift_joint"], position: [], effort: [1] }));
  // An effort-only message is not a position report: the value and its own
  // timestamp stay as they were.
  expect(result.current.values).toEqual({ lift_joint: 0.2 });
  expect(result.current.timestamps.lift_joint).toBe(stamped);
  expect(current(result)).toEqual({ lift_joint: 0.2 });
  act(() => jest.advanceTimersByTime(JOINT_STALE_AFTER_MS));
  expect(current(result)).toEqual({});
});

it("leaves missing, expired and invalid measurements unknown", () => {
  const { result } = renderHook(useJointStates, { initialProps: initial });
  expect(result.current.values).toEqual({});
  expect(current(result)).toEqual({});
  act(() => topics[0].receive({ name: ["lift_joint"], position: [0.2] }));
  expect(current(result)).toEqual({ lift_joint: 0.2 });
  act(() => jest.advanceTimersByTime(JOINT_STALE_AFTER_MS + 1));
  expect(current(result)).toEqual({});
  act(() => topics[0].receive({ name: ["arm"], position: [Infinity] }));
  expect(result.current.values).not.toHaveProperty("arm");
  expect(current(result)).toEqual({});
});

it("takes no position from a message whose position array is not as long as its names", () => {
  const { result } = renderHook(useJointStates, { initialProps: initial });
  act(() => topics[0].receive({ name: ["lift_joint", "arm"], position: [0.1, 0.2] }));
  const stamps = { ...result.current.timestamps };
  act(() => jest.advanceTimersByTime(100));
  act(() => topics[0].receive({ name: ["lift_joint", "arm"], position: [0.3] }));
  expect(result.current.values).toEqual({ lift_joint: 0.1, arm: 0.2 });
  expect(result.current.timestamps).toEqual(stamps);
});

it("clears source state, ignores late callbacks and cannot command live", () => {
  const { result, rerender } = renderHook(useJointStates, { initialProps: initial });
  act(() => topics[0].receive({ name: ["arm"], position: [1] }));
  rerender({ ...initial, ros: {} });
  act(() => topics[0].receive({ name: ["arm"], position: [2] }));
  act(() => result.current.setJointValue("arm", 3));
  expect(result.current.values).toEqual({});
  expect(topics[0].unsubscribe).toHaveBeenCalled();
});

it("resets to a model-bounded local pose without ROS", () => {
  const { result } = renderHook(useJointStates, { initialProps: { ...initial, mode: "description" } });
  expect(result.current.values.lift_joint).toBe(0.02);
  act(() => result.current.setJointValue("lift_joint", 0.3));
  act(() => result.current.resetJoints());
  expect(result.current.values.lift_joint).toBe(0.02);
  expect(window.ROSLIB.Topic).not.toHaveBeenCalled();
});

it("keeps local edits across a joint-list refresh but starts a new model at its home pose", () => {
  const { result, rerender } = renderHook(useJointStates, { initialProps: { ...initial, mode: "description" } });
  act(() => result.current.setJointValue("lift_joint", 0.3));
  rerender({ ...initial, mode: "description", jointNames: [...initial.jointNames] });
  expect(result.current.values.lift_joint).toBe(0.3);
  rerender({
    ...initial,
    mode: "description",
    jointNames: ["lift_joint", "arm", "left_j1"],
    homeValues: { lift_joint: 0.05, arm: 0, left_j1: 0.1 },
  });
  expect(result.current.values).toEqual({ lift_joint: 0.05, arm: 0, left_j1: 0.1 });
});

it("accepts a local edit only as a finite position of a joint of the current model", () => {
  const { result } = renderHook(useJointStates, { initialProps: { ...initial, mode: "description" } });
  act(() => result.current.setJointValue("not_in_model", 0.1));
  act(() => result.current.setJointValue("arm", Number.NaN));
  act(() => result.current.setJointValue("arm", Infinity));
  expect(result.current.values).toEqual({ lift_joint: 0.02, arm: 0 });
});

it("forgets values when rosbridge closes and subscribes again when it reconnects", () => {
  const ros = makeRos();
  const { result, unmount } = renderHook(useJointStates, { initialProps: { ...initial, ros } });
  act(() => topics[0].receive({ name: ["arm"], position: [0.4] }));
  expect(result.current.values).toEqual({ arm: 0.4 });

  act(() => ros.emit("close"));
  expect(result.current.values).toEqual({});
  expect(result.current.liveConnected).toBe(false);
  expect(topics[0].unsubscribe).toHaveBeenCalled();

  act(() => ros.emit("connection"));
  expect(topics).toHaveLength(2);
  act(() => topics[1].receive({ name: ["arm"], position: [0.5] }));
  expect(result.current.values).toEqual({ arm: 0.5 });
  expect(current(result)).toEqual({ arm: 0.5 });

  unmount();
  expect(ros.off).toHaveBeenCalledWith("close", expect.any(Function));
  expect(ros.off).toHaveBeenCalledWith("connection", expect.any(Function));
});

it("treats a value without its own timestamp, or with no open subscription, as not current", () => {
  const now = 10_000;
  expect(currentJointValues({ values: { a: 1 }, timestamps: {}, liveConnected: true, now })).toEqual({});
  expect(currentJointValues({ values: { a: 1 }, timestamps: { a: now }, liveConnected: false, now })).toEqual({});
  expect(
    currentJointValues({
      values: { a: 1, b: 2 },
      timestamps: { a: now - JOINT_STALE_AFTER_MS, b: now - JOINT_STALE_AFTER_MS - 1 },
      liveConnected: true,
      now,
    }),
  ).toEqual({ a: 1 });
});
