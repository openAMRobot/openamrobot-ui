import React from "react";
import { fireEvent, render, screen, within } from "@testing-library/react";
import "@testing-library/jest-dom";

import UpperBodyPage from "./UpperBodyPage";

// The page's job is layout and honesty about unavailable data, not the scene or
// the camera stream — both are heavy, ROS-dependent, and tested on their own.
jest.mock("../features/robotDescription/components/RobotScenePanel", () => () => (
  <div data-testid="robot-scene-panel" />
));
jest.mock("../components/Camera", () => () => <div data-testid="camera" />);

describe("UpperBodyPage (RC2-U05a)", () => {
  it("opens on Monitor with the twin, the camera and both cards", () => {
    render(<UpperBodyPage />);

    expect(screen.getByRole("tab", { name: "Monitor" })).toHaveAttribute("aria-selected", "true");
    expect(screen.getByRole("tab", { name: "Operate" })).toHaveAttribute("aria-selected", "false");

    const monitor = screen.getByRole("tabpanel", { name: "Monitor" });
    expect(within(monitor).getByTestId("robot-scene-panel")).toBeInTheDocument();
    expect(within(monitor).getByTestId("camera")).toBeInTheDocument();
    expect(within(monitor).getByText("Arms")).toBeInTheDocument();
    expect(within(monitor).getByText("Lift")).toBeInTheDocument();
  });

  it("shows UNKNOWN for data it does not have, never a zero or a stale value", () => {
    render(<UpperBodyPage />);
    const monitor = screen.getByRole("tabpanel", { name: "Monitor" });

    // Two cards, both unknown, and no numeric reading anywhere in them.
    expect(within(monitor).getAllByText("UNKNOWN")).toHaveLength(2);
    expect(within(monitor).queryByText(/^0(\.0+)?\s*(rad|deg|mm|m)?$/)).toBeNull();
    expect(within(monitor).getByText(/ArmStatus contract not accepted/)).toBeInTheDocument();
    expect(within(monitor).getByText(/Lift state contract not accepted/)).toBeInTheDocument();
  });

  it("keeps Operate off and says why, until the contracts are accepted", () => {
    render(<UpperBodyPage />);

    fireEvent.click(screen.getByRole("tab", { name: "Operate" }));

    const operate = screen.getByRole("tabpanel", { name: "Operate" });
    expect(within(operate).getByText("Operate is off")).toBeInTheDocument();
    expect(within(operate).getByText(/Manipulation API not accepted yet/)).toBeInTheDocument();
    // No operation control is offered while the contract is missing.
    expect(within(operate).queryByRole("button", { name: /run|start|execute/i })).toBeNull();
  });

  it("hides the inactive panel rather than unmounting the twin", () => {
    render(<UpperBodyPage />);

    fireEvent.click(screen.getByRole("tab", { name: "Operate" }));

    // The monitor panel stays mounted but hidden: re-entering the tab must not
    // rebuild the three.js scene or restart the camera stream. Queried by id
    // because a hidden element is intentionally out of the accessibility tree.
    const monitor = document.getElementById("upper-body-panel-monitor");
    expect(monitor).toHaveAttribute("hidden");
    expect(screen.getByTestId("robot-scene-panel")).toBeInTheDocument();
  });
});
