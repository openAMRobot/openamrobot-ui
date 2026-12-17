import React from "react";
import { act, render } from "@testing-library/react";

import MotionBridge from "./MotionBridge";
import { AppConfig } from "../constants";
import { getMotionGate, resetMotionGate } from "./motionGate";
import { attachRos, holdVelocity, releaseAll } from "./uiCommand";
import { installMockRoslib, uninstallMockRoslib } from "./testing/mockRoslib";

// R4 (RC.2 plan r6): UI link-loss behaviour of the manual drive path, with the
// real MotionBridge and the real publisher. Three cases are covered here that
// the unit tests for the gate and the publisher do not combine:
//   1. rosbridge drops while a source is held: publishing stops at once.
//   2. rosbridge returns: the dropped hold is never replayed.
//   3. the stop lock goes silent for more than 1 s while a source is held:
//      publishing stops and the lock reads unknown, never released.

let mockRosStatus = "connected";
const mockRos = { id: "ros" };
jest.mock("../../app/App", () => ({
  useRos: () => mockRos,
  useRosStatus: () => mockRosStatus,
}));
jest.mock("../events/eventLog", () => ({ addEvent: jest.fn() }));

let mock;
beforeEach(() => {
  jest.useFakeTimers();
  mock = installMockRoslib();
  mockRosStatus = "connected";
  mock.onService(AppConfig.UI_CMD_VEL_RELAY_GET_PARAMETERS_SERVICE, (req, ok) =>
    ok({ values: [{ type: 1, bool_value: true }] }),
  );
});
afterEach(() => {
  releaseAll();
  attachRos(null);
  resetMotionGate();
  jest.useRealTimers();
  uninstallMockRoslib();
});

const latest = (name) => {
  const topics = mock.topicsNamed(name);
  return topics[topics.length - 1];
};

const cmdVelTopic = () => mock.topicsNamed(AppConfig.UI_CMD_VEL_TOPIC)[0];

const openAndHold = () => {
  const view = render(<MotionBridge />);
  act(() => latest(AppConfig.STOP_LOCK_TOPIC).emit({ data: false }));
  act(() => latest(AppConfig.CLOCK_TOPIC).emit({ clock: { sec: 12, nanosec: 0 } }));
  expect(getMotionGate().canDrive).toBe(true);
  expect(holdVelocity("joystick", { linear: 0.1, angular: 0 }).ok).toBe(true);
  act(() => jest.advanceTimersByTime(100));
  expect(cmdVelTopic().published.length).toBeGreaterThan(1);
  return view;
};

describe("manual drive under link loss", () => {
  it("rosbridge drops while held: no further message, and no zero", () => {
    const { rerender } = openAndHold();
    const before = cmdVelTopic().published.length;

    mockRosStatus = "disconnected";
    rerender(<MotionBridge />);
    expect(getMotionGate().canDrive).toBe(false);
    act(() => jest.advanceTimersByTime(2000));

    expect(cmdVelTopic().published).toHaveLength(before);
  });

  it("rosbridge returns: the dropped hold is not replayed", () => {
    const { rerender } = openAndHold();

    mockRosStatus = "disconnected";
    rerender(<MotionBridge />);
    const afterDrop = cmdVelTopic().published.length;

    mockRosStatus = "connected";
    rerender(<MotionBridge />);
    act(() => latest(AppConfig.STOP_LOCK_TOPIC).emit({ data: false }));
    act(() => latest(AppConfig.CLOCK_TOPIC).emit({ clock: { sec: 20, nanosec: 0 } }));
    expect(getMotionGate().canDrive).toBe(true);
    act(() => jest.advanceTimersByTime(2000));

    // The gate is open again, but nobody pressed the control again.
    expect(cmdVelTopic().published).toHaveLength(afterDrop);
  });

  it("stop lock silent for more than 1 s while held: publishing stops, lock is unknown", () => {
    openAndHold();

    // Keep /clock alive so only the lock goes quiet.
    for (let i = 0; i < 12; i += 1) {
      act(() => latest(AppConfig.CLOCK_TOPIC).emit({ clock: { sec: 13 + i, nanosec: 0 } }));
      act(() => jest.advanceTimersByTime(100));
    }
    expect(getMotionGate().lock).toBe("unknown");
    expect(getMotionGate().canDrive).toBe(false);

    const frozen = cmdVelTopic().published.length;
    act(() => jest.advanceTimersByTime(1000));
    expect(cmdVelTopic().published).toHaveLength(frozen);
  });
});
