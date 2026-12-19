import React from "react";
import "@testing-library/jest-dom";
import { act, render, screen } from "@testing-library/react";
import RobotState from "./RobotState";
import { useRos } from "../app/App";
import { AppConfig } from "../shared/constants";
import { installMockRoslib, uninstallMockRoslib } from "../shared/motion/testing/mockRoslib";

jest.mock("../app/App", () => ({
  useRos: jest.fn(),
}));

let mock;

beforeEach(() => {
  mock = installMockRoslib();
  useRos.mockReturnValue(new window.ROSLIB.Ros());
});

afterEach(uninstallMockRoslib);

const emit = (topicName, message) => {
  const topics = mock.topicsNamed(topicName);
  act(() => topics[topics.length - 1].emit(message));
};

// Wheel odometry a hair from where the robot was switched on: x and y round
// to "-0.00", the value the 15 Dec bench session saw (#109).
const odomNearStart = {
  pose: { pose: { position: { x: -0.0004, y: -0.0003, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
  twist: { twist: { linear: { x: 0.12, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0.05 } } },
};

const amclPose = {
  pose: { pose: { position: { x: 1.234, y: 4.561, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } },
};

const positionCard = () => screen.getByText("Map position").closest(".metric-card");
const badgeIn = (card) => card.querySelector(".status-badge");
const valueIn = (card) => card.querySelector(".metric-card__value");

// Missing data is not a claim about the robot: /ui/amcl_pose is not latched,
// so a page opened next to a localized, stationary robot has no pose yet.
const expectNoPose = (card) => {
  expect(valueIn(card)).toHaveTextContent(/^—$/);
  expect(badgeIn(card)).toHaveTextContent(/^No pose$/);
  expect(badgeIn(card)).toHaveClass("status-badge--neutral");
  expect(card.textContent).not.toMatch(/\d\.\d{2}/);
  expect(card.textContent).not.toMatch(/Estimated|Not localized|Map-corrected/);
};

describe("RobotState map position", () => {
  it("reads No pose in a neutral badge before any message, with no number", () => {
    render(<RobotState />);

    expectNoPose(positionCard());
  });

  it("does not show wheel odometry as a map position when there is no AMCL pose (#109)", () => {
    render(<RobotState />);
    emit(AppConfig.ROBOT_POSE_TOPIC, odomNearStart);

    expectNoPose(positionCard());
    // Velocity is a real odometry reading and is still shown.
    expect(screen.getByText("Linear velocity").closest(".metric-card")).toHaveTextContent("0.12");
  });

  it("shows the AMCL position, heading and a Map-corrected success badge once an AMCL pose arrives", () => {
    render(<RobotState />);
    emit(AppConfig.ROBOT_POSE_TOPIC, odomNearStart);
    emit(AppConfig.AMCL_POSE_TOPIC, amclPose);

    const card = positionCard();
    expect(valueIn(card)).toHaveTextContent("1.23, 4.56");
    expect(card).toHaveTextContent("0.0°");
    expect(badgeIn(card)).toHaveTextContent(/^Map-corrected$/);
    expect(badgeIn(card)).toHaveClass("status-badge--success");
    expect(card.textContent).not.toMatch(/No pose/);
  });
});
