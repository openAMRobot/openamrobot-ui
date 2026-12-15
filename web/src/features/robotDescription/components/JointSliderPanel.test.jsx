import React from "react";
import { fireEvent, render, screen } from "@testing-library/react";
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
    expect(screen.getByTestId("joint-value-joint_a")).toHaveTextContent(/0\.250 rad/);
    // ...and the unreported one does not show a number at all.
    expect(screen.getByTestId("joint-value-joint_b")).toHaveTextContent(/^UNKNOWN$/);
    expect(screen.queryByText(/0\.000 rad/)).toBeNull();
  });

  it("shows UNKNOWN for every joint in live mode when no sample has arrived", () => {
    renderPanel("live", {});
    expect(screen.getAllByText("UNKNOWN")).toHaveLength(2);
    // Scoped to the measured-value element: the URDF limit labels ("-1.000 rad (...)")
    // are model limits, not readings, and must not be read as a value.
    ["joint_a", "joint_b"].forEach((name) => {
      const reading = screen.getByTestId(`joint-value-${name}`);
      expect(reading).toHaveAttribute("data-value-source", "measured");
      expect(reading).toHaveTextContent(/^UNKNOWN$/);
      expect(reading.textContent).not.toMatch(/rad/);
    });
  });

  it("keeps the zero fallback in description mode, where it is a slider position", () => {
    renderPanel("description", {});
    // Two joints, both at the slider's starting position - a real, owned value.
    expect(screen.getAllByText(/0\.000 rad/)).toHaveLength(2);
    expect(screen.queryByText("UNKNOWN")).toBeNull();
  });
});

const robot={joints:{lift:{name:"lift",jointType:"prismatic",limit:{lower:0.02,upper:0.42}},arm:{name:"arm",jointType:"revolute",limit:{lower:-1,upper:1}}}};
it("uses prismatic model bounds and disables all live edits",()=>{
 const change=jest.fn(); const {rerender}=render(<JointSliderPanel robot={robot} jointValues={{lift:0.2}} onSetJointValue={change} mode="description"/>);
 const slider=screen.getByRole("slider",{name:"lift local visualization"});
 expect(slider).toHaveAttribute("min","0.02");expect(slider).toHaveAttribute("max","0.42");expect(screen.getByText("0.200 m (200.0 mm)")).toBeInTheDocument();
 fireEvent.change(slider,{target:{value:"0.3"}});expect(change).toHaveBeenCalledWith("lift",0.3);
 rerender(<JointSliderPanel robot={robot} jointValues={{}} onSetJointValue={change} mode="live"/>);
 expect(slider).toBeDisabled();expect(screen.getAllByText("UNKNOWN")).toHaveLength(2);
});

it.each([4 * Math.PI, -4 * Math.PI])("does not warn about continuous wheel position %s outside the display window", (value) => {
 const continuous = {joints:{wheel:{name:"left_wheel_joint",jointType:"continuous"}}};
 render(<JointSliderPanel robot={continuous} jointValues={{left_wheel_joint:value}} mode="live"/>);
 expect(screen.getByText("continuous (display window)")).toBeInTheDocument();
 expect(screen.queryByText(/Reported value outside model limits/)).not.toBeInTheDocument();
 expect(screen.getByRole("slider",{name:"left_wheel_joint local visualization"})).toBeDisabled();
});

it("still warns when a bounded joint reports a position outside its URDF limits", () => {
 render(<JointSliderPanel robot={robot} jointValues={{lift:0.5,arm:2}} mode="live"/>);
 expect(screen.getAllByText(/Reported value outside model limits/)).toHaveLength(2);
});
