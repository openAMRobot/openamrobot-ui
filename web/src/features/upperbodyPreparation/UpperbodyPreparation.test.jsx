import React from "react";
import { render, screen, fireEvent } from "@testing-library/react";
import "@testing-library/jest-dom";
import UpperbodyPreparation from "./UpperbodyPreparation";
const click = (name) => fireEvent.click(screen.getByRole("button", { name, exact: true }));
const ready = () => fireEvent.change(screen.getByLabelText("Fixture scenario"), { target: { value: "ready" } });

it("labels fixtures and blocks commands with missing data", () => {
  render(<UpperbodyPreparation />);
  expect(screen.getByRole("note")).toHaveTextContent("FIXTURE PREVIEW");
  expect(screen.getByRole("button", { name: "Plan fixture" })).toBeDisabled();
  expect(screen.getByRole("button", { name: "Execute fixture locally" })).toBeDisabled();
  expect(screen.getByRole("table")).not.toHaveTextContent("0 rad");
  expect(screen.getByRole("table")).toHaveTextContent("UNKNOWN");
});
it("keeps Plan, Preview and Execute separate", () => {
  render(<UpperbodyPreparation />); ready(); click("Plan fixture");
  click("Supply successful fixture plan");
  expect(screen.getByRole("button", { name: "Execute fixture locally" })).toBeDisabled();
  click("Preview fixture"); click("Supply fixture preview"); click("Execute fixture locally");
  click("Supply 50% fixture progress");
  expect(screen.getByTestId("operation-state")).toHaveTextContent("progress: 50%");
  click("Supply TIMED_OUT fixture result");
  expect(screen.getByTestId("operation-state")).toHaveTextContent("outcome: TIMED_OUT");
});
it("failed planning never enables execution", () => {
  render(<UpperbodyPreparation />); ready(); click("Plan fixture"); click("Supply failed fixture plan");
  expect(screen.getByRole("button", { name: "Execute fixture locally" })).toBeDisabled();
});
it("invalidates stale telemetry and mismatched configuration", () => {
  render(<UpperbodyPreparation />); ready();
  fireEvent.change(screen.getByLabelText("Fixture scenario"), { target: { value: "stale" } });
  expect(screen.getByRole("table")).toHaveTextContent("STALE");
  expect(screen.getByRole("table")).not.toHaveTextContent("0.1 rad");
  fireEvent.change(screen.getByLabelText("Fixture scenario"), { target: { value: "mismatch" } });
  expect(screen.getByRole("button", { name: "Plan fixture" })).toBeDisabled();
});
it("reconnect clears plans and does not retry execution", () => {
  render(<UpperbodyPreparation />); ready(); click("Plan fixture"); click("Supply successful fixture plan");
  click("Preview fixture"); click("Supply fixture preview"); click("Execute fixture locally");
  click("Simulate disconnect");
  expect(screen.getByTestId("operation-state")).toHaveTextContent("outcome: UNKNOWN");
  click("Simulate reconnect");
  expect(screen.getByRole("button", { name: "Execute fixture locally" })).toBeDisabled();
});
it("creates no ROS caller during fixture actions", () => {
  const previous = window.ROSLIB;
  const Topic = jest.fn(), Service = jest.fn(), ActionClient = jest.fn();
  window.ROSLIB = { Topic, Service, ActionClient };
  try {
    render(<UpperbodyPreparation />); ready(); click("Plan fixture");
    click("Supply successful fixture plan"); click("Preview fixture"); click("Supply fixture preview");
    click("Execute fixture locally"); click("Supply SUCCEEDED fixture result");
    for (const f of [Topic, Service, ActionClient]) expect(f).not.toHaveBeenCalled();
  } finally { window.ROSLIB = previous; }
});
