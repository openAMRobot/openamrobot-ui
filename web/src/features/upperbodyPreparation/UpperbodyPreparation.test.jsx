import React from "react";
import { render, screen, fireEvent } from "@testing-library/react";
import "@testing-library/jest-dom";
import UpperbodyPreparation from "./UpperbodyPreparation";
const scenario = (value) => fireEvent.change(screen.getByLabelText("Fixture scenario"), { target: { value } });

it("starts unknown and has no manipulation controls", () => {
  render(<UpperbodyPreparation />);
  expect(screen.getByRole("note")).toHaveTextContent("FIXTURE PREVIEW");
  expect(screen.getByRole("table")).toHaveTextContent("UNKNOWN");
  expect(screen.getByRole("table")).not.toHaveTextContent("0 rad");
  expect(screen.queryByRole("button", { name: /Plan|Execute/ })).toBeNull();
});
it("invalidates stale and disconnected fixture positions", () => {
  render(<UpperbodyPreparation />); scenario("ready");
  expect(screen.getByRole("table")).toHaveTextContent("0.1 rad");
  scenario("stale"); expect(screen.getByRole("table")).toHaveTextContent("STALE");
  expect(screen.getByRole("table")).not.toHaveTextContent("0.1 rad");
  scenario("disconnected"); expect(screen.getByRole("table")).toHaveTextContent("DISCONNECTED");
});
it("labels profile and configuration data as fixtures", () => {
  render(<UpperbodyPreparation />); scenario("mismatch");
  expect(screen.getByText(/Configuration\/calibration match:/)).toHaveTextContent("Mismatch");
  fireEvent.change(screen.getByLabelText("Fixture profile"), { target: { value: "physical" } });
  expect(screen.getByText(/Profile label:/)).toHaveTextContent("physical fixture");
  expect(screen.getByText(/Controller status/)).toHaveTextContent("Unknown");
});
it("constructs no ROS caller when fixture inputs change", () => {
  const previous = window.ROSLIB;
  const Topic = jest.fn(), Service = jest.fn(), ActionClient = jest.fn();
  window.ROSLIB = { Topic, Service, ActionClient };
  try {
    render(<UpperbodyPreparation />); scenario("ready"); scenario("ownership");
    [Topic, Service, ActionClient].forEach((caller) => expect(caller).not.toHaveBeenCalled());
  } finally { window.ROSLIB = previous; }
});
