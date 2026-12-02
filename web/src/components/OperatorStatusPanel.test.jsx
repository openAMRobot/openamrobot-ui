import React from "react";
import { render, screen } from "@testing-library/react";
import OperatorStatusPanel from "./OperatorStatusPanel";
import { useReporting } from "../shared/reporting/reportingSource";

jest.mock("../shared/reporting/reportingSource", () => ({ useReporting: jest.fn() }));

it("shows the shared display verbatim and preserves row freshness", () => {
  useReporting.mockReturnValue({
    display: "STOPPED (SOFTWARE)",
    reason: "The software stop lock is engaged",
    rows: [
      { label: "Navigation", value: "Ready", freshness: "Stale" },
      { label: "Physical E-stop", value: "Not reported", freshness: "" },
    ],
    task: null,
  });
  const { rerender } = render(<OperatorStatusPanel />);
  expect(screen.getByText("STOPPED (SOFTWARE)")).toBeInTheDocument();
  expect(screen.getByText("Ready (Stale)")).toBeInTheDocument();
  expect(screen.queryByText("Physical E-stop")).not.toBeInTheDocument();

  useReporting.mockReturnValue({ display: "DISCONNECTED", reason: "No connection", rows: [], task: null });
  rerender(<OperatorStatusPanel />);
  expect(screen.getByText("DISCONNECTED")).toBeInTheDocument();
  expect(screen.queryByText("Ready (Stale)")).not.toBeInTheDocument();
});
