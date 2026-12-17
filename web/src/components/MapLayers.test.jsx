import React from "react";
import { fireEvent, render, screen, within } from "@testing-library/react";
import MapLayers from "./MapLayers";

it("groups the Laser toggle and opacity and reports a missing scan", () => {
  render(<MapLayers />);
  const laser = screen.getByRole("checkbox", { name: "Laser", exact: true });
  const controls = within(laser.closest("label").parentElement);
  expect(controls.getByRole("slider", { name: "Laser opacity" }).value).toBe("32");
  expect(controls.queryByRole("status")).toBeNull();

  fireEvent.click(laser);
  expect(controls.getByRole("status").textContent).toContain("No scan data");
  fireEvent.click(screen.getByRole("button", { name: "Reset layers" }));
  expect(laser.checked).toBe(false);
  expect(controls.queryByRole("status")).toBeNull();
});
