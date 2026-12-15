import React from "react";
import { render, screen } from "@testing-library/react";
import "@testing-library/jest-dom";

import ComponentInspector from "./ComponentInspector";

// ui#93: the inspector must not state a joint position the robot never reported.
// A joint with no value reads "Unknown", never "0.000 rad".

const joint = {
  urdfName: "joint_a",
  jointType: "revolute",
  limit: { lower: -1, upper: 1 },
  angle: 0, // the URDF loader's default; must NOT be shown as a reading
  axis: { x: 0, y: 0, z: 1 },
  position: { x: 0, y: 0, z: 0 },
  quaternion: { x: 0, y: 0, z: 0, w: 1, _onChange: () => {} },
  children: [],
};
const ROBOT = { joints: { joint_a: joint }, links: {} };
const SELECTED = { kind: "joint", name: "joint_a" };

const renderInspector = (mode, jointValues) =>
  render(<ComponentInspector robot={ROBOT} selected={SELECTED} mode={mode} jointValues={jointValues} />);

describe("ComponentInspector joint position", () => {
  it("shows Unknown in live mode when the joint has not reported", () => {
    renderInspector("live", {});
    expect(screen.getByText("Reported position")).toBeInTheDocument();
    expect(screen.getByText("Unknown")).toBeInTheDocument();
    expect(screen.queryByText(/0\.000 rad/)).toBeNull();
  });

  it("shows the reported value in live mode", () => {
    renderInspector("live", { joint_a: 0.25 });
    expect(screen.getByText(/0\.250 rad/)).toBeInTheDocument();
  });

  it("labels it Model position in description mode and does not invent a zero", () => {
    renderInspector("description", {});
    expect(screen.getByText("Model position")).toBeInTheDocument();
    expect(screen.queryByText(/0\.000 rad/)).toBeNull();
  });
});
