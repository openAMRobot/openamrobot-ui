import React from "react";
import { render, screen, within } from "@testing-library/react";
import "@testing-library/jest-dom";

import LiftPanel from "./LiftPanel";
import { JOINT_GROUPS, LIFT_JOINT } from "../upperBodyModel";
import { createFreshnessTracker, readJointState } from "../jointGroupFreshness";

// The lift card is a position readout only. Missing data reads "not reported"
// or "unknown", never a number; freshness comes from the real tracker, driven
// with fake timestamps (the stale window is derived from the measured period,
// so no fixed timeout is assumed here).

const LIMITS = { lower: 0, upper: 0.35 };

// Lift freshness exactly as the page gets it: upperBodyFreshness.lift.
const liftFreshness = (samples, nowMs) => {
  const t = createFreshnessTracker(JOINT_GROUPS);
  samples.forEach(([ms, position]) => t.record(readJointState({ name: [LIFT_JOINT], position: [position] }), ms));
  return t.status("lift", nowMs);
};
const EVERY_100_MS = [0, 100, 200, 300].map((ms) => [ms, 0.2]);

// Renders the card and returns it, so assertions can stay inside it.
const showLift = (props) => {
  render(<LiftPanel {...props} />);
  return screen.getByTestId("lift-panel");
};

describe("LiftPanel", () => {
  it("reads not reported and unknown before any data, with no number and no alert", () => {
    const panel = showLift({ freshness: liftFreshness([], 0) });

    expect(within(panel).getByText("Not reported")).toBeInTheDocument();
    expect(panel).toHaveTextContent(/lift_joint:\s*not reported/);
    expect(screen.getByTestId("shoulder-height")).toHaveTextContent(/^unknown$/);
    expect(screen.queryByTestId("nearest-stop")).toBeNull();
    expect(screen.getByTestId("lift-limits")).toHaveTextContent("Lift model limits unavailable");
    expect(screen.queryByRole("alert")).toBeNull();
    expect(panel.textContent).not.toMatch(/\d\s*(m|mm)\b/);
  });

  it("never shows a non-finite lift position as a number", () => {
    const panel = showLift({ liftPositionM: NaN, shoulderM: Infinity, limits: LIMITS });
    expect(panel).toHaveTextContent(/lift_joint:\s*not reported/);
    expect(screen.getByTestId("shoulder-height")).toHaveTextContent(/^unknown$/);
    expect(panel.textContent).not.toMatch(/NaN|Infinity/);
  });

  it("shows the reported position, shoulder height and model travel when updating", () => {
    const panel = showLift({
      liftPositionM: 0.2,
      shoulderM: 1.18,
      limits: LIMITS,
      freshness: liftFreshness(EVERY_100_MS, 350),
    });

    expect(within(panel).getByText("Updating, measured period 100 ms")).toBeInTheDocument();
    expect(panel).toHaveTextContent(/lift_joint:\s*0\.200 m/);
    expect(screen.getByTestId("shoulder-height")).toHaveTextContent("1180 mm");
    expect(screen.getByTestId("nearest-stop")).toHaveTextContent("5 mm above L1175");
    expect(screen.getByTestId("lift-limits")).toHaveTextContent("Model travel: 0 to 350 mm");
    expect(screen.queryByRole("alert")).toBeNull();
  });

  it.each([
    [1.175, "at L1175"],
    [1.16, "15 mm below L1175"],
  ])("names the nearest reference stop for shoulder height %s m", (shoulderM, text) => {
    showLift({ liftPositionM: 0.2, shoulderM, limits: LIMITS });
    expect(screen.getByTestId("nearest-stop")).toHaveTextContent(text);
  });

  it.each([0.5, -0.01])("alerts when the reported position %s m is outside the model limits", (liftPositionM) => {
    showLift({ liftPositionM, limits: LIMITS });
    expect(screen.getByRole("alert")).toHaveTextContent("Reported lift position is outside model limits.");
  });

  it("is measuring before a publish rate exists", () => {
    const panel = showLift({ liftPositionM: 0.2, freshness: liftFreshness([[0, 0.2], [100, 0.2]], 150) });
    expect(within(panel).getByText("Measuring publish rate")).toBeInTheDocument();
  });

  it("says stale, with the age, when the lift stops reporting", () => {
    // Measured period 100 ms, so the stale window is derived from it; 700 ms of
    // silence is past it whatever the floor is.
    const panel = showLift({ liftPositionM: 0.2, freshness: liftFreshness(EVERY_100_MS, 1000) });
    expect(within(panel).getByText("Stale: no update for 700 ms (stale: lift_joint)")).toBeInTheDocument();
  });

  it("says stale and invalid when the lift reports only non-finite positions", () => {
    const panel = showLift({ freshness: liftFreshness([[0, NaN], [100, NaN], [200, NaN]], 250) });
    expect(within(panel).getByText("Stale (invalid: lift_joint)")).toBeInTheDocument();
    expect(panel).toHaveTextContent(/lift_joint:\s*not reported/);
  });

  // RobotDescriptionPage passes readLiftBounds(), which already returns null for
  // these; the panel checks them itself with the same rule.
  it.each([
    ["not finite", { lower: NaN, upper: NaN }],
    ["infinite", { lower: 0, upper: Infinity }],
    ["upper not above lower", { lower: 0.35, upper: 0 }],
  ])("reads Lift model limits unavailable when the limits are %s", (_, limits) => {
    const panel = showLift({ liftPositionM: 0.2, limits, freshness: liftFreshness(EVERY_100_MS, 350) });

    expect(screen.getByTestId("lift-limits")).toHaveTextContent(/^Lift model limits unavailable$/);
    expect(panel.textContent).not.toMatch(/NaN|Infinity/);
    expect(screen.queryByRole("alert")).toBeNull();
  });

  it("never reports the stop sensors, which have no producer yet", () => {
    showLift({ liftPositionM: 0.2, limits: LIMITS, freshness: liftFreshness(EVERY_100_MS, 350) });
    expect(screen.getByTestId("stop-sensors")).toHaveTextContent("Stop sensors: not reported");
  });
});
