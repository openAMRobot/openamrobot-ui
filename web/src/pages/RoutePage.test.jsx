import React from "react";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import RoutePage from "./RoutePage";
import { useRos } from "../app/App";
import { AppConfig } from "../shared/constants";
import { installMockRoslib, uninstallMockRoslib } from "../shared/motion/testing/mockRoslib";

jest.mock("../app/App", () => ({ useRos: jest.fn() }));
jest.mock("../components/Map", () => () => null);

let mock;

beforeEach(() => {
  mock = installMockRoslib();
  useRos.mockReturnValue(new window.ROSLIB.Ros());
  window.NAV2D = {
    ClearMap: jest.fn(),
    clearGoalPose: jest.fn(),
    clearQueuedWaypoints: jest.fn(),
    setQueuedWaypoints: jest.fn((poses) => poses.slice()),
    sendPointToRobot: jest.fn(),
  };
});

afterEach(() => {
  uninstallMockRoslib();
  delete window.NAV2D;
});

it("keeps two accepted waypoints in order and saves the underscore route name", () => {
  render(<RoutePage />);
  act(() => mock.topicsNamed(AppConfig.NAV_DATA_RESP_TOPIC)[0].emit({
    data: JSON.stringify({
      structure: [{ main_floor: [{ room_1: [] }] }],
      active_files: { group: "main_floor", map: "room_1", route: "Null" },
    }),
  }));
  fireEvent.click(screen.getByRole("button", { name: "Create" }));
  const first = { position: { x: 1, y: 2 } };
  const second = { position: { x: 3, y: 4 } };
  for (const pose of [first, second]) {
    act(() => {
      window.NAV2D.finishedPointItem = pose;
      window.NAV2D._poseCallback(pose);
    });
    fireEvent.click(within(screen.getByRole("dialog")).getByRole("button", { name: "Ok" }));
  }

  expect(window.NAV2D.setQueuedWaypoints.mock.results.slice(-1)[0].value).toEqual([first, second]);
  fireEvent.click(screen.getByRole("button", { name: "Save" }));
  const dialog = within(screen.getByRole("dialog"));
  fireEvent.change(dialog.getByRole("textbox"), { target: { value: "inspection_1" } });
  fireEvent.click(dialog.getByRole("button", { name: "Ok" }));

  const operation = mock.topicsNamed(AppConfig.UI_OPERATION_TOPIC)[0].published.slice(-1)[0];
  expect(operation.data).toBe('save_route/{"group":"main_floor","map":"room_1","route":"inspection_1"}');
});
