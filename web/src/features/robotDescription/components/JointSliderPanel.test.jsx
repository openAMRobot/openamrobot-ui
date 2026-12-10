import React from "react";
import { render, screen } from "@testing-library/react";
import "@testing-library/jest-dom";

import JointSliderPanel from "./JointSliderPanel";

// ui#88: in Live mode a joint the robot has not reported must read UNKNOWN, not
// 0.000 rad. Description mode keeps the zero fallback because there the value is
// a slider position the operator owns.

const ROBOT = {
  joints: {
    joint_a: { urdfName: "joint_a", jointType: "revolute", limit: { lower: -1, upper: 1 } },
    joint_b: { urdfName: "joint_b", jointType: "revolute", limit: { lower: -1, upper: 1 } },
  },
};

const renderPanel = (mode, jointValues) =>
  render(
    <JointSliderPanel
      robot={ROBOT}
      jointValues={jointValues}
      mode={mode}
      onSetJointValue={() => {}}
      onReset={() => {}}
      selected={null}
      onSelect={() => {}}
    />,
  );

describe("JointSliderPanel", () => {
  it("shows UNKNOWN in live mode for joints that were not reported", () => {
    renderPanel("live", { joint_a: 0.25 });

    // The reported joint shows its value...
    expect(screen.getByText(/0\.250 rad/)).toBeInTheDocument();
    // ...and the unreported one does not show a number at all.
    expect(screen.getByText("UNKNOWN")).toBeInTheDocument();
    expect(screen.queryByText(/0\.000 rad/)).toBeNull();
  });

  it("shows UNKNOWN for every joint in live mode when no sample has arrived", () => {
    renderPanel("live", {});
    expect(screen.getAllByText("UNKNOWN")).toHaveLength(2);
    expect(screen.queryByText(/rad /)).toBeNull();
  });

  it("keeps the zero fallback in description mode, where it is a slider position", () => {
    renderPanel("description", {});
    // Two joints, both at the slider's starting position - a real, owned value.
    expect(screen.getAllByText(/0\.000 rad/)).toHaveLength(2);
    expect(screen.queryByText("UNKNOWN")).toBeNull();
  });
});
