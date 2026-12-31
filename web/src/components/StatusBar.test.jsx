import React from "react";
import { act, fireEvent, render, screen } from "@testing-library/react";

import StatusBar from "./StatusBar";
import { useRos, useRosStatus } from "../app/App";
import { addEvent } from "../shared/events/eventLog";
import { ACTION_CANCEL_SERVICES, AppConfig } from "../shared/constants";
import { clearLocalStop, setLockState } from "../shared/motion/motionGate";
import { setLang } from "../shared/i18n/i18n";

jest.mock("../app/App", () => ({
  useRos: jest.fn(),
  useRosStatus: jest.fn(),
  useRuntimeConfig: () => ({ config: { demoMode: false } }),
}));

jest.mock("../shared/events/eventLog", () => ({
  addEvent: jest.fn(),
}));

let topics;
let services;

beforeEach(() => {
  topics = [];
  services = [];

  useRos.mockReturnValue({});
  useRosStatus.mockReturnValue("connected");

  window.ROSLIB = {
    Topic: class {
      constructor(opts) {
        this.opts = opts;
        this.publish = jest.fn();
        this.subscribe = jest.fn();
        this.unsubscribe = jest.fn();
        topics.push(this);
      }
    },
    Service: class {
      constructor(opts) {
        this.opts = opts;
        this.callService = jest.fn();
        services.push(this);
      }
    },
    Message: class {
      constructor(values) {
        Object.assign(this, values);
      }
    },
    ServiceRequest: class {
      constructor(values) {
        Object.assign(this, values);
      }
    },
  };
});

afterEach(() => {
  clearLocalStop();
  setLockState("unknown");
  delete window.ROSLIB;
  jest.clearAllMocks();
});

describe("StatusBar software stop button", () => {
  it("is labelled Stop (software) and never E-STOP", () => {
    render(<StatusBar />);

    expect(screen.getByRole("button", { name: /stop \(software\)/i })).toBeTruthy();
    expect(screen.queryByText(/e-stop/i)).toBeNull();
  });

  it("says in its tooltip that it is not the hardwired E-stop", () => {
    render(<StatusBar />);

    const button = screen.getByRole("button", { name: /stop \(software\)/i });
    expect(button.getAttribute("title")).toMatch(/not the hardwired E-stop/i);
  });

  it("engages the stop lock, cancels every Nav2 and docking goal once and logs the event", () => {
    render(<StatusBar />);

    fireEvent.click(screen.getByRole("button", { name: /stop \(software\)/i }));

    const callsTo = (name) =>
      services.filter((s) => s.opts.name === name).flatMap((s) => s.callService.mock.calls);
    expect(callsTo(AppConfig.STOP_LOCK_ENGAGE_SERVICE)).toHaveLength(1);
    ACTION_CANCEL_SERVICES.forEach((name) => expect(callsTo(name)).toHaveLength(1));
    expect(callsTo(AppConfig.STOP_LOCK_RELEASE_SERVICE)).toHaveLength(0);

    expect(addEvent).toHaveBeenCalledWith(
      expect.objectContaining({
        type: "safety",
        message: expect.stringContaining("Stop (software)"),
      }),
    );
  });

  it("publishes no velocity: Stop (software) never touches cmd_vel", () => {
    render(<StatusBar />);
    fireEvent.click(screen.getByRole("button", { name: /stop \(software\)/i }));
    const velocity = topics.filter((topic) => /Twist/.test(topic.opts.messageType));
    expect(velocity).toEqual([]);
  });
});

it("distinguishes fresh robot telemetry from a connected socket with stale telemetry", () => {
  setLockState("released");
  render(<StatusBar />);
  expect(screen.getByText("Connected")).toBeTruthy();

  act(() => setLockState("unknown"));
  expect(screen.getByText("Robot link unconfirmed")).toBeTruthy();
  expect(screen.queryByText("Connected")).toBeNull();
});

describe("battery readout without a reading (#110)", () => {
  const batteryTopic = () => topics.find((topic) => topic.opts.name === AppConfig.BATTERY_TOPIC);
  const publishBattery = (data) =>
    act(() => batteryTopic().subscribe.mock.calls[0][0]({ data }));

  afterEach(() => act(() => setLang("en")));

  it("says No battery telemetry while the link is up and nothing has published", () => {
    setLockState("released");
    render(<StatusBar />);
    expect(screen.getByText("No battery telemetry")).toBeTruthy();
    expect(screen.queryByText("—")).toBeNull();
    expect(screen.queryByText("Unknown")).toBeNull();
  });

  it("shows the rounded level once /battery_status publishes", () => {
    setLockState("released");
    render(<StatusBar />);
    publishBattery(77.6);
    expect(screen.getByText("78%")).toBeTruthy();
    expect(screen.queryByText("No battery telemetry")).toBeNull();
  });

  it("says Unknown, not No battery telemetry, while offline", () => {
    useRosStatus.mockReturnValue("disconnected");
    setLockState("released");
    render(<StatusBar />);
    expect(screen.getByText("Offline")).toBeTruthy();
    expect(screen.getByText("Unknown")).toBeTruthy();
    expect(screen.queryByText("No battery telemetry")).toBeNull();
    expect(screen.queryByText("—")).toBeNull();
  });

  it("says Unknown, and drops an earlier level, while the robot link is unconfirmed", () => {
    setLockState("released");
    render(<StatusBar />);
    publishBattery(64);
    expect(screen.getByText("64%")).toBeTruthy();
    act(() => setLockState("unknown"));
    expect(screen.getByText("Robot link unconfirmed")).toBeTruthy();
    expect(screen.getByText("Unknown")).toBeTruthy();
    expect(screen.queryByText("64%")).toBeNull();
    expect(screen.queryByText("No battery telemetry")).toBeNull();
  });

  it("translates both readouts with the rest of the status bar", () => {
    act(() => setLang("de"));
    setLockState("released");
    const { unmount } = render(<StatusBar />);
    expect(screen.getByText("Keine Akkudaten")).toBeTruthy();
    unmount();
    useRosStatus.mockReturnValue("disconnected");
    render(<StatusBar />);
    expect(screen.getByText("Unbekannt")).toBeTruthy();
  });
});
