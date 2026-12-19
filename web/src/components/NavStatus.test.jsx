import React from "react";
import { act, render, screen } from "@testing-library/react";
import NavStatus from "./NavStatus";
import { useRos, useRosStatus } from "../app/App";
import { AppConfig } from "../shared/constants";
import { abortUiMotion } from "../shared/motion/abortBus";
import { installMockRoslib, uninstallMockRoslib } from "../shared/motion/testing/mockRoslib";

jest.mock("../app/App", () => ({
  useRos: jest.fn(),
  useRosStatus: jest.fn(),
  useRuntimeConfig: () => ({ config: { demoMode: false } }),
}));
jest.mock("../shared/motion/motionGate", () => ({
  useMotionGate: () => ({ lock: "released" }),
  getCommandStamp: () => null,
}));

let mock;
const goal = { uuid: [1, 2, 3] };

beforeEach(() => {
  mock = installMockRoslib();
  useRos.mockReturnValue(new window.ROSLIB.Ros());
  useRosStatus.mockReturnValue("connected");
});

afterEach(uninstallMockRoslib);

const report = (status) => {
  const topics = mock.topicsNamed(AppConfig.NAV_STATUS_TOPIC);
  act(() => topics[topics.length - 1].emit({ status_list: [{ status, goal_info: { goal_id: goal } }] }));
};

it("clears unconfirmed navigation on disconnect and ignores an old active status on reconnect", () => {
  const view = render(<NavStatus />);
  report(2);
  expect(screen.getByText("Navigating")).toBeTruthy();

  useRosStatus.mockReturnValue("disconnected");
  view.rerender(<NavStatus />);
  expect(screen.getByText("Unknown")).toBeTruthy();

  useRosStatus.mockReturnValue("connected");
  view.rerender(<NavStatus />);
  report(2);
  expect(screen.queryByText("Navigating")).toBeNull();

  report(4);
  expect(screen.getByText("Succeeded", { exact: true })).toBeTruthy();
  report(2);
  expect(screen.queryByText("Navigating")).toBeNull();
});

it("distinguishes an abort following an operator stop from an ordinary failed goal", () => {
  render(<NavStatus />);
  report(2);
  act(() => abortUiMotion("Stop (software)"));
  report(6);
  expect(screen.getAllByText(/Aborted after Stop \(software\)/)).toHaveLength(2);
  expect(screen.queryByText(/Failed/)).toBeNull();
});
