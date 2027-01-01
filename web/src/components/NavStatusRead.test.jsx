/**
 * #107: the Navigation card reads the missed state of the goal the client was
 * tracking from /navigation/status after a reconnect. Display only.
 */
import React from "react";
import { act, render, screen } from "@testing-library/react";
import NavStatus from "./NavStatus";
import { useRos, useRosStatus } from "../app/App";
import { AppConfig } from "../shared/constants";
import { resetMotionGate, setClockSource, setConnection, setLockState } from "../shared/motion/motionGate";
import { installMockRoslib, uninstallMockRoslib } from "../shared/motion/testing/mockRoslib";

jest.mock("../app/App", () => ({
  useRos: jest.fn(),
  useRosStatus: jest.fn(),
  useRuntimeConfig: () => ({ config: { demoMode: false } }),
}));

let mock;
const STAMP = { sec: 100, nanosec: 5 };
const ROBOT_NOW = { sec: 1000, nanosec: 0 };

beforeEach(() => {
  jest.useFakeTimers();
  mock = installMockRoslib();
  useRos.mockReturnValue(new window.ROSLIB.Ros());
  useRosStatus.mockReturnValue("connected");
  resetMotionGate();
  setConnection("connected");
  setLockState("released");
  setClockSource({ getStamp: () => ROBOT_NOW });
});

afterEach(() => {
  setClockSource(null);
  resetMotionGate();
  jest.useRealTimers();
  uninstallMockRoslib();
  jest.restoreAllMocks();
});

const emitAction = (status, stamp = STAMP) => {
  const topics = mock.topicsNamed(AppConfig.NAV_STATUS_TOPIC);
  act(() =>
    topics[topics.length - 1].emit({
      status_list: [{ status, goal_info: { goal_id: { uuid: [1, 2, 3] }, stamp } }],
    }),
  );
};

const emitRead = ({ state, goal_stamp = STAMP, distance_remaining = 0, headerSec = 1000 } = {}) => {
  const topics = mock.topicsNamed(AppConfig.NAVIGATION_STATUS_TOPIC);
  act(() =>
    topics[topics.length - 1].emit({
      header: { stamp: { sec: headerSec, nanosec: 0 } },
      task: { state, goal_stamp, distance_remaining },
    }),
  );
};

const reconnect = (view) => {
  useRosStatus.mockReturnValue("disconnected");
  view.rerender(<NavStatus />);
  useRosStatus.mockReturnValue("connected");
  view.rerender(<NavStatus />);
};

const expectUnknown = () => expect(screen.getByText("Unknown")).toBeTruthy();

describe("Navigation card read-only state after a reconnect (#107)", () => {
  it("shows the outcome the client missed: the goal succeeded while the link was down", () => {
    const view = render(<NavStatus />);
    emitAction(2);
    expect(screen.getByText("Navigating")).toBeTruthy();

    reconnect(view);
    expectUnknown();

    emitRead({ state: 4 });
    expect(screen.getByText("Succeeded")).toBeTruthy();
    expect(screen.queryByRole("button", { name: "Cancel" })).toBeNull();
    // Nothing terminal goes into the history: only the label, no history chip.
    expect(screen.getAllByText("Succeeded")).toHaveLength(1);
  });

  it("shows a goal that aborted while the link was down as Failed", () => {
    const view = render(<NavStatus />);
    emitAction(2);
    reconnect(view);
    emitRead({ state: 5 });
    expect(screen.getByText("Failed")).toBeTruthy();
  });

  it("shows a goal that was canceled while the link was down as Canceled", () => {
    const view = render(<NavStatus />);
    emitAction(2);
    reconnect(view);
    emitRead({ state: 6 });
    expect(screen.getByText("Canceled")).toBeTruthy();
  });

  it("shows a goal still running after the reconnect as Navigating, with the distance from the read", () => {
    const view = render(<NavStatus />);
    emitAction(2);
    reconnect(view);
    emitRead({ state: 2, distance_remaining: 4.35 });
    expect(screen.getByText("Navigating")).toBeTruthy();
    expect(screen.getByText("4.35m remaining")).toBeTruthy();
  });

  it("a newer goal from another client leaves the client's goal at Unknown", () => {
    const view = render(<NavStatus />);
    emitAction(2);
    reconnect(view);
    emitRead({ state: 4, goal_stamp: { sec: 200, nanosec: 1 } });
    expectUnknown();
    expect(screen.queryByText("Succeeded")).toBeNull();
  });

  it("no message within the heartbeat window reads Unknown until a fresh message arrives", () => {
    let fakeMs = 5000;
    jest.spyOn(Date, "now").mockImplementation(() => fakeMs);
    const view = render(<NavStatus />);
    emitAction(2);
    reconnect(view);
    emitRead({ state: 4 });
    expect(screen.getByText("Succeeded")).toBeTruthy();
    fakeMs += 1600;
    act(() => jest.advanceTimersByTime(250));
    expectUnknown();
    // A fresh heartbeat brings the same state back without a reload.
    emitRead({ state: 4 });
    expect(screen.getByText("Succeeded")).toBeTruthy();
  });

  it("an old header stamp reads Unknown even when it arrives now", () => {
    const view = render(<NavStatus />);
    emitAction(2);
    reconnect(view);
    emitRead({ state: 4, headerSec: 990 });
    expectUnknown();
  });

  it("nothing is read before a goal has been tracked by this client", () => {
    render(<NavStatus />);
    emitRead({ state: 4 });
    expectUnknown();
    expect(screen.queryByText("Succeeded")).toBeNull();
  });

  it("the action status topic wins once it has a confirmed state", () => {
    const view = render(<NavStatus />);
    emitAction(2);
    reconnect(view);
    emitRead({ state: 4 });
    expect(screen.getByText("Succeeded")).toBeTruthy();
    // An active status right after a reconnect is held unconfirmed (#111) until
    // feedback confirms it; once confirmed, the card follows the action topic.
    emitAction(2);
    expect(screen.getByText("Succeeded")).toBeTruthy();
    const fb = mock.topicsNamed(AppConfig.NAV_FEEDBACK_TOPIC);
    act(() => fb[fb.length - 1].emit({ goal_id: { uuid: [1, 2, 3] }, feedback: { distance_remaining: 2.5 } }));
    expect(screen.getByText("Navigating")).toBeTruthy();
    expect(screen.getByText("2.50m remaining")).toBeTruthy();
  });

  it("subscribes to /navigation/status for display only", () => {
    render(<NavStatus />);
    expect(mock.topicsNamed(AppConfig.NAVIGATION_STATUS_TOPIC)).toHaveLength(1);
    expect(mock.topicsNamed(AppConfig.NAVIGATION_STATUS_TOPIC)[0].published).toHaveLength(0);
  });
});

describe("Navigation card drops stale state across a link loss (R4)", () => {
  it("a read shown before a link loss is not shown while the link is down or right after it returns", () => {
    const view = render(<NavStatus />);
    emitAction(2);
    reconnect(view);
    emitRead({ state: 4 });
    expect(screen.getByText("Succeeded")).toBeTruthy();

    useRosStatus.mockReturnValue("disconnected");
    view.rerender(<NavStatus />);
    expectUnknown();
    expect(screen.queryByText("Succeeded")).toBeNull();

    useRosStatus.mockReturnValue("connected");
    view.rerender(<NavStatus />);
    expectUnknown();
    expect(screen.queryByText("Succeeded")).toBeNull();
  });

  it("a read that arrived before a link loss is not used again after the link returns", () => {
    const view = render(<NavStatus />);
    emitAction(2);
    // Arrives while the action topic still says Navigating, so it is not shown;
    // it is still inside the heartbeat window when the link comes back.
    emitRead({ state: 4 });
    expect(screen.getByText("Navigating")).toBeTruthy();

    reconnect(view);
    act(() => jest.advanceTimersByTime(250));
    expectUnknown();
    expect(screen.queryByText("Succeeded")).toBeNull();

    // A fresh message after the reconnect is read as usual.
    emitRead({ state: 4 });
    expect(screen.getByText("Succeeded")).toBeTruthy();
  });

  it("does not subscribe while the stop lock state is unknown, and drops its subscriptions when it becomes unknown", () => {
    setLockState("unknown");
    const view = render(<NavStatus />);
    expect(mock.topicsNamed(AppConfig.NAV_STATUS_TOPIC)).toHaveLength(0);
    expect(mock.topicsNamed(AppConfig.NAVIGATION_STATUS_TOPIC)).toHaveLength(0);

    act(() => setLockState("released"));
    view.rerender(<NavStatus />);
    emitAction(2);
    expect(screen.getByText("Navigating")).toBeTruthy();

    act(() => setLockState("unknown"));
    view.rerender(<NavStatus />);
    expectUnknown();
    const names = [AppConfig.NAV_STATUS_TOPIC, AppConfig.NAV_FEEDBACK_TOPIC, AppConfig.NAVIGATION_STATUS_TOPIC];
    names.forEach((name) => {
      expect(mock.topicsNamed(name)).toHaveLength(1);
      expect(mock.topicsNamed(name)[0].callbacks).toHaveLength(0);
    });
  });

  it("an empty goal list stops tracking the goal, so a later read for it stays Unknown", () => {
    render(<NavStatus />);
    emitAction(2);
    expect(screen.getByText("Navigating")).toBeTruthy();

    const topics = mock.topicsNamed(AppConfig.NAV_STATUS_TOPIC);
    act(() => topics[topics.length - 1].emit({ status_list: [] }));
    expectUnknown();

    emitRead({ state: 4 });
    expectUnknown();
    expect(screen.queryByText("Succeeded")).toBeNull();
  });
});
