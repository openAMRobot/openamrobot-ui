/**
 * #117: map goal selection on the Map page.
 *   1. Goal mode is one-shot: leaves after one goal, on Cancel, on Stop
 *      (software) and on link loss.
 *   3. A pose outside the occupancy grid in the map message is refused before
 *      publishing; the bounds come from the message, not from constants.
 *   4. A manual goal that would replace an active goal asks first; the
 *      waypoint queue never asks.
 */
import React from "react";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { abortUiMotion } from "../shared/motion/abortBus";

import MapPage from "./MapPage";
import { RosContext, RosStatusContext, RuntimeConfigContext } from "../app/App";
import { AppConfig } from "../shared/constants";
import { loadRuntimeConfig } from "../shared/constants/runtimeConfig";
import { clearLocalStop, resetMotionGate, setConnection, setLockState } from "../shared/motion/motionGate";
import { attachRos, releaseAll } from "../shared/motion/uiCommand";
import { installMockRoslib, uninstallMockRoslib } from "../shared/motion/testing/mockRoslib";

jest.mock("three/examples/jsm/controls/OrbitControls.js", () => ({ OrbitControls: function OrbitControls() {} }));
jest.mock("urdf-loader", () => function URDFLoader() {});
jest.mock("../shared/missions/missions", () => ({ ...jest.requireActual("../shared/missions/missions"), getMission: jest.fn() }));

let mock;
let ros;

beforeEach(() => {
  jest.useFakeTimers();
  fakeNow = 1_000_000;
  jest.spyOn(Date, "now").mockImplementation(() => fakeNow);
  mock = installMockRoslib();
  ros = new window.ROSLIB.Ros();
  clearLocalStop();
  resetMotionGate();
  attachRos(ros);
  const nav2d = {};
  window.NAV2D = new Proxy(nav2d, {
    get: (target, key) => (key in target ? target[key] : () => {}),
    set: (target, key, value) => {
      target[key] = value;
      return true;
    },
  });
  window.HTMLCanvasElement.prototype.getContext = () => null;
  global.fetch = jest.fn(() => Promise.resolve({ ok: true, json: () => Promise.resolve({}) }));
  localStorage.clear();
});

afterEach(() => {
  releaseAll();
  attachRos(null);
  clearLocalStop();
  resetMotionGate();
  jest.useRealTimers();
  uninstallMockRoslib();
  delete window.NAV2D;
  jest.restoreAllMocks();
});

const goalsSent = () => mock.topicsNamed(AppConfig.GOAL_POSE_TOPIC).flatMap((t) => t.published);
const pose = (x, y) => ({ position: { x, y, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } });
// The map message in the tests spans x and y from -5 to 5 m (100 cells, 0.1 m).
const MAP_MESSAGE = {
  info: { width: 100, height: 100, resolution: 0.1, origin: { position: { x: -5, y: -5 } } },
};
const INSIDE = pose(1, 2);
const OUTSIDE = pose(12.5, 1);

const withRos = (children, status = "connected") => (
  <RuntimeConfigContext.Provider value={{ config: loadRuntimeConfig(), updateConfig: () => {} }}>
    <RosContext.Provider value={ros}>
      <RosStatusContext.Provider value={status}>{children}</RosStatusContext.Provider>
    </RosContext.Provider>
  </RuntimeConfigContext.Provider>
);

const renderMap = (status = "connected") => {
  setConnection("connected");
  setLockState("released");
  return render(withRos(<MapPage />, status));
};

const emitNavStatus = (status) =>
  act(() =>
    mock.topicsNamed(AppConfig.NAV_STATUS_TOPIC).forEach((topic) =>
      topic.emit({ status_list: [{ status, goal_info: { goal_id: { uuid: [7, 7, 7] } } }] }),
    ),
  );

const emitMap = () =>
  act(() =>
    mock.topicsNamed(AppConfig.MAP_TOPIC).forEach((topic) => topic.emit(MAP_MESSAGE)),
  );

const clickSendGoal = () =>
  fireEvent.click(screen.getByRole("button", { name: /send goal/i }));


// Controlled clock for the post-dialog stop-lock read (confirmedLockCheck.js).
let fakeNow = 0;
const advance = (ms) => {
  fakeNow += ms;
  act(() => jest.advanceTimersByTime(ms));
};
const emitLock = (data) =>
  act(() =>
    mock.topicsNamed(AppConfig.STOP_LOCK_TOPIC).forEach((topic) => topic.emit({ data })),
  );
// The stop gate's live 20 Hz republish across the whole settle window.
const liveLock = (data) => {
  for (let t = 0; t < 600; t += 50) {
    emitLock(data);
    advance(50);
  }
};

describe("#117 point 1: goal mode is one-shot", () => {
  it("leaves goal mode after one goal; a later callback sends nothing", () => {
    renderMap();
    clickSendGoal();
    expect(window.NAV2D.arePointsSettable).toBe(true);

    act(() => window.NAV2D._poseCallback(INSIDE));
    expect(goalsSent()).toHaveLength(1);
    expect(window.NAV2D.arePointsSettable).toBe(false);
    expect(window.NAV2D._poseCallback).toBeNull();
    expect(screen.getByRole("button", { name: /send goal/i }).className).not.toMatch(/bg-themeBlue/);

    act(() => window.NAV2D._poseCallback?.(INSIDE));
    expect(goalsSent()).toHaveLength(1);
  });

  it("leaves goal mode on Cancel", () => {
    renderMap();
    clickSendGoal();
    emitNavStatus(2);
    fireEvent.click(screen.getByRole("button", { name: /^cancel$/i }));
    expect(window.NAV2D.arePointsSettable).toBe(false);
  });

  it("leaves goal mode on Stop (software)", () => {
    renderMap();
    clickSendGoal();
    expect(window.NAV2D.arePointsSettable).toBe(true);
    fireEvent.click(screen.getByRole("button", { name: /stop \(software\)/i }));
    expect(window.NAV2D.arePointsSettable).toBe(false);
  });

  it("leaves goal mode on link loss", () => {
    const view = renderMap();
    clickSendGoal();
    expect(window.NAV2D.arePointsSettable).toBe(true);
    view.rerender(withRos(<MapPage />, "disconnected"));
    expect(window.NAV2D.arePointsSettable).toBe(false);
  });
});

describe("#117 point 3: a pose outside the map is refused", () => {
  it("reads the bounds from the map message and refuses nothing before one arrives", () => {
    renderMap();
    // No map message yet: there are no bounds to be outside of.
    clickSendGoal();
    act(() => window.NAV2D._poseCallback(OUTSIDE));
    expect(goalsSent()).toHaveLength(1);
  });

  it("refuses a goal outside the occupancy grid and sends nothing", () => {
    renderMap();
    emitMap();
    clickSendGoal();
    act(() => window.NAV2D._poseCallback(OUTSIDE));
    expect(goalsSent()).toHaveLength(0);
    // Still armed: the operator can pick a pose inside the map.
    expect(window.NAV2D.arePointsSettable).toBe(true);
    act(() => window.NAV2D._poseCallback(INSIDE));
    expect(goalsSent()).toHaveLength(1);
  });

  it("a later map message moves the edge", () => {
    renderMap();
    emitMap();
    // A smaller map: same origin, 10 cells each way = 1 m. (1, 2) is now outside.
    act(() =>
      mock.topicsNamed(AppConfig.MAP_TOPIC).forEach((topic) =>
        topic.emit({ info: { ...MAP_MESSAGE.info, width: 10, height: 10 } }),
      ),
    );
    clickSendGoal();
    act(() => window.NAV2D._poseCallback(INSIDE));
    expect(goalsSent()).toHaveLength(0);
  });
});

const prompt = () => screen.getByRole("dialog", { name: /replace the active goal/i });
const noPrompt = () => expect(screen.queryByRole("dialog")).toBeNull();
const answer = (name) => fireEvent.click(within(prompt()).getByRole("button", { name }));
const accept = () => answer("Replace goal");
const home = () => fireEvent.click(screen.getByRole("button", { name: /go home/i }));

describe("#117 point 4: replacing an active goal asks first", () => {
  it("Home asks while a goal is active; declining sends nothing", () => {
    renderMap();
    emitNavStatus(2);
    fireEvent.click(screen.getByRole("button", { name: /go home/i }));
    answer("Cancel");
    expect(goalsSent()).toHaveLength(0);

    home();
    accept();
    liveLock(false);
    expect(goalsSent()).toHaveLength(1);
  });

  it("does not ask when no goal is active", () => {
    renderMap();
    fireEvent.click(screen.getByRole("button", { name: /go home/i }));
    noPrompt();
    expect(goalsSent()).toHaveLength(1);
  });

  it("a map click in goal mode asks while a goal is active", () => {
    renderMap();
    emitNavStatus(2);
    clickSendGoal();
    act(() => window.NAV2D._poseCallback(INSIDE));
    answer("Cancel");
    expect(goalsSent()).toHaveLength(0);
  });

  it("#128 does not wire a saved-pin action after remount, but the list button still sends", () => {
    localStorage.setItem("openamrSavedWaypoints", JSON.stringify([
      { id: 42, name: "Bay128", x: 1, y: 2, z: 0, w: 1 },
    ]));
    renderMap().unmount();
    renderMap();
    expect(Object.hasOwn(window.NAV2D, "_savedWaypointClickCallback")).toBe(false);
    expect(goalsSent()).toHaveLength(0);
    fireEvent.click(screen.getByRole("button", { name: /▸ Bay128/ }));
    expect(goalsSent()).toHaveLength(1);
    expect(goalsSent()[0].pose.position).toMatchObject({ x: 1, y: 2 });
  });

  it("the explicit saved-waypoint button asks while a goal is active", () => {
    localStorage.setItem(
      "openamrSavedWaypoints",
      JSON.stringify([{ id: 42, name: "Dock", x: 0, y: 0, z: 0, w: 1 }]),
    );
    renderMap();
    emitNavStatus(2);
    fireEvent.click(screen.getByRole("button", { name: /▸ Dock/ }));
    answer("Cancel");
    expect(goalsSent()).toHaveLength(0);
  });

  it("does not ask once the active goal has ended", () => {
    renderMap();
    emitNavStatus(2);
    emitNavStatus(4);
    fireEvent.click(screen.getByRole("button", { name: /go home/i }));
    noPrompt();
    expect(goalsSent()).toHaveLength(1);
  });

  it("the waypoint queue runs without a prompt while a goal is active", () => {
    renderMap();

    fireEvent.click(screen.getByRole("button", { name: /add waypoint/i }));
    act(() => window.NAV2D._poseCallback(INSIDE));
    emitNavStatus(2);
    fireEvent.click(screen.getByRole("button", { name: /execute queue/i }));

    noPrompt();
    expect(goalsSent()).toHaveLength(1);
  });

  it("a goal outside the map is refused without asking", () => {
    renderMap();
    emitMap();
    emitNavStatus(2);
    clickSendGoal();
    act(() => window.NAV2D._poseCallback(OUTSIDE));
    noPrompt();
    expect(goalsSent()).toHaveLength(0);
    expect(window.NAV2D.arePointsSettable).toBe(true);
  });
});

describe("#117 review: a confirmed goal waits for a post-confirmation lock check", () => {
  const confirmHome = () => {
    renderMap();
    emitNavStatus(2);
    fireEvent.click(screen.getByRole("button", { name: /go home/i }));
    accept();
  };

  it("is not published synchronously after OK", () => {
    confirmHome();
    expect(goalsSent()).toHaveLength(0);
  });

  it("is published after the settle window with live released samples", () => {
    confirmHome();
    liveLock(false);
    expect(goalsSent()).toHaveLength(1);
  });

  it("is not published when the lock reports engaged then released during the wait", () => {
    confirmHome();
    // A later release must not erase an observed Stop.
    emitLock(true);
    emitLock(false);
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("is not published when the lock reads engaged after the question", () => {
    confirmHome();
    liveLock(true);
    expect(goalsSent()).toHaveLength(0);
  });

  it("is not published with no lock sample after the question", () => {
    confirmHome();
    advance(1000);
    expect(goalsSent()).toHaveLength(0);
  });

  it("is not published when only the buffered backlog arrives and no live sample follows", () => {
    confirmHome();
    emitLock(false);
    advance(1000);
    expect(goalsSent()).toHaveLength(0);
  });

  it("is dropped by Stop (software) during the wait", () => {
    confirmHome();
    emitLock(false);
    advance(100);
    act(() => abortUiMotion("Stop (software)"));
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("is dropped by a disconnect during the wait", () => {
    confirmHome();
    emitLock(false);
    act(() => abortUiMotion("rosbridge disconnected or reconnecting"));
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("goal mode: OK leaves the mode at once; the goal follows after the read", () => {
    renderMap();
    emitNavStatus(2);
    clickSendGoal();
    act(() => window.NAV2D._poseCallback(INSIDE));
    accept();
    expect(window.NAV2D.arePointsSettable).toBe(false);
    expect(goalsSent()).toHaveLength(0);
    liveLock(false);
    expect(goalsSent()).toHaveLength(1);
  });

  it("goal mode: a declined question keeps the mode armed", () => {
    renderMap();
    emitNavStatus(2);
    clickSendGoal();
    act(() => window.NAV2D._poseCallback(INSIDE));
    answer("Cancel");
    expect(window.NAV2D.arePointsSettable).toBe(true);
    expect(goalsSent()).toHaveLength(0);
  });
});

describe("#127 non-blocking replacement question", () => {
  const ask = () => {
    const view = renderMap();
    emitNavStatus(2);
    home();
    expect(prompt()).toBeTruthy();
    expect(goalsSent()).toHaveLength(0);
    return view;
  };

  it.each([10_000, 60_000])("C5: Stop two seconds before %i ms invalidates the question even after Resume", (duration) => {
    ask();
    const staleButton = within(prompt()).getByRole("button", { name: "Replace goal" });
    advance(duration - 2000);
    expect(prompt()).toBeTruthy();
    act(() => {
      setLockState("locked");
      setLockState("released");
    });
    noPrompt();
    advance(2000);
    fireEvent.click(staleButton);
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("C5 control: after 60 s without Stop only explicit confirmation sends one goal", () => {
    ask();
    advance(60_000);
    expect(goalsSent()).toHaveLength(0);
    accept();
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(1);
  });

  it("Stop on the question remains usable", () => {
    ask();
    answer("Stop (software)");
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
    expect(screen.getByRole("button", { name: /go home/i }).disabled).toBe(true);
  });

  it.each([false, true])("unknown lock drops the request (already accepted: %s)", (accepted) => {
    ask();
    if (accepted) accept();
    act(() => {
      setLockState("unknown");
      setLockState("released");
    });
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("an abort while the question is open cannot replay on a later release", () => {
    ask();
    act(() => abortUiMotion("Stop (software)"));
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("a reconnect does not restore the question or send a goal", () => {
    const view = ask();
    view.rerender(withRos(<MapPage />, "disconnected"));
    view.rerender(withRos(<MapPage />));
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("expires with no automatic send", () => {
    ask();
    advance(90_000);
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("rejects late acceptance even before a delayed timeout runs", () => {
    const clock = jest.spyOn(performance, "now").mockReturnValue(10);
    ask();
    clock.mockReturnValue(90_011);
    accept();
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("Escape cancels the question, not the active goal", () => {
    ask();
    fireEvent(prompt(), new Event("cancel", { cancelable: true }));
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
    home();
    expect(prompt()).toBeTruthy();
  });

  it("an action result while asking invalidates the replacement", () => {
    ask();
    emitNavStatus(4);
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("unmount drops a confirmed request before the read completes", () => {
    const view = ask();
    accept();
    view.unmount();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });
});

// #131: rosbridge sends goal_info.goal_id.uuid (uint8[16]) as base64 text in
// its default JSON encoding. Every test above gives the id as a list; these
// give it the way the live stack does.
describe("#131 goal ids arrive as base64 text", () => {
  const GOAL_A = "NGNPlmXnQka72ROx8Bcc/Q==";
  const GOAL_B = "BwcHBwcHBwcHBwcHBwcHBw==";
  const emitTextStatus = (status, uuid = GOAL_A) =>
    act(() =>
      mock.topicsNamed(AppConfig.NAV_STATUS_TOPIC).forEach((topic) =>
        topic.emit({ status_list: [{ status, goal_info: { goal_id: { uuid } } }] }),
      ),
    );
  const askWithTextId = () => {
    renderMap();
    emitTextStatus(2);
    home();
    expect(prompt()).toBeTruthy();
    expect(goalsSent()).toHaveLength(0);
  };

  it("the question stays open while the same goal keeps reporting", () => {
    askWithTextId();
    emitTextStatus(2);
    expect(prompt()).toBeTruthy();
    expect(goalsSent()).toHaveLength(0);
  });

  it("the question closes when the goal ends, and nothing is sent", () => {
    askWithTextId();
    emitTextStatus(4);
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("the question closes when another goal becomes the active one", () => {
    askWithTextId();
    emitTextStatus(2, GOAL_B);
    noPrompt();
    liveLock(false);
    expect(goalsSent()).toHaveLength(0);
  });

  it("clears the goal marker and the path once when the goal ends", () => {
    renderMap();
    emitTextStatus(2);
    window.NAV2D.clearGoalPose = jest.fn();
    window.NAV2D.clearPath = jest.fn();
    emitTextStatus(4);
    emitTextStatus(4);
    expect(window.NAV2D.clearGoalPose).toHaveBeenCalledTimes(1);
    expect(window.NAV2D.clearPath).toHaveBeenCalledTimes(1);
  });

  it("the waypoint queue goes on to the second waypoint, then ends", () => {
    const SECOND = pose(2, 1);
    renderMap();
    fireEvent.click(screen.getByRole("button", { name: /add waypoint/i }));
    act(() => window.NAV2D._poseCallback(INSIDE));
    act(() => window.NAV2D._poseCallback(SECOND));
    fireEvent.click(screen.getByRole("button", { name: /execute queue/i }));
    expect(goalsSent()).toHaveLength(1);
    expect(goalsSent()[0].pose.position).toMatchObject({ x: INSIDE.position.x, y: INSIDE.position.y });

    emitTextStatus(2, GOAL_A);
    expect(goalsSent()).toHaveLength(1);
    emitTextStatus(4, GOAL_A);
    noPrompt();
    expect(goalsSent()).toHaveLength(2);
    expect(goalsSent()[1].pose.position).toMatchObject({ x: SECOND.position.x, y: SECOND.position.y });
    expect(screen.getByRole("button", { name: /stop queue/i })).toBeTruthy();

    // A repeat of the first result must not skip the second waypoint.
    emitTextStatus(4, GOAL_A);
    expect(goalsSent()).toHaveLength(2);
    expect(screen.getByRole("button", { name: /stop queue/i })).toBeTruthy();

    emitTextStatus(2, GOAL_B);
    emitTextStatus(4, GOAL_B);
    expect(goalsSent()).toHaveLength(2);
    expect(screen.queryByRole("button", { name: /stop queue/i })).toBeNull();
  });

  it("the waypoint queue stops when a waypoint goal is aborted", () => {
    renderMap();
    fireEvent.click(screen.getByRole("button", { name: /add waypoint/i }));
    act(() => window.NAV2D._poseCallback(INSIDE));
    act(() => window.NAV2D._poseCallback(pose(2, 1)));
    fireEvent.click(screen.getByRole("button", { name: /execute queue/i }));
    emitTextStatus(2, GOAL_A);
    emitTextStatus(6, GOAL_A);
    expect(goalsSent()).toHaveLength(1);
    expect(screen.queryByRole("button", { name: /stop queue/i })).toBeNull();
  });
});
