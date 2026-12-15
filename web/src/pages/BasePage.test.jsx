import React from "react";
import { render, screen, within } from "@testing-library/react";

import BasePage, { BaseView } from "./BasePage";
import { PAGE_REGISTRY } from "./registry";
import { deriveBaseView, initialBaseState, reduceBase } from "../shared/base/baseStatusAdapter";
import { baseStatus } from "../shared/base/testing/baseFixtures";
import { installMockRoslib, uninstallMockRoslib } from "../shared/motion/testing/mockRoslib";

jest.mock("three/examples/jsm/controls/OrbitControls.js", () => ({ OrbitControls: function OrbitControls() {} }));
jest.mock("urdf-loader", () => function URDFLoader() {});
jest.mock("../shared/events/eventLog", () => ({ addEvent: jest.fn() }));

// FIXTURE DATA: two messages so the stream counts as live.
const liveView = (overrides = {}, now = 1150) => {
  let s = reduceBase(initialBaseState(), baseStatus(), 1000);
  s = reduceBase(s, baseStatus({ sequence: 101, ...overrides }), 1100);
  return deriveBaseView(s, now);
};

describe("Base page", () => {
  it("is registered at /base", () => {
    expect(PAGE_REGISTRY.find((p) => p.path === "/base")?.component).toBe(BasePage);
  });

  it("the routed page is not connected: no data, everything unknown, Proposed banner", () => {
    render(<BasePage />);
    expect(screen.getByTestId("base-proposed-banner").textContent).toMatch(/Proposed contract/);
    expect(screen.getByTestId("base-proposed-banner").textContent).toMatch(/not connected/);
    expect(screen.getByTestId("base-live").textContent).toMatch(/No data/);
    expect(screen.getByTestId("base-unknown")).toBeTruthy();
    expect(screen.queryByTestId("base-operating")).toBeNull();
  });

  it("shows fresh fixture values", () => {
    render(<BaseView view={liveView()} connected />);
    expect(screen.getByTestId("base-live").textContent).toMatch(/Fresh/);
    expect(screen.getByTestId("base-state").textContent).toBe("Run");
    expect(screen.getByTestId("base-proposed-banner").textContent).not.toMatch(/not connected/);
    expect(within(screen.getByTestId("base-observations")).getByText(/Not safety evidence/)).toBeTruthy();
    expect(screen.getByTestId("base-subsystems").textContent).toMatch(/Motor driver/);
  });

  it("a stale view shows no values, not the last good ones", () => {
    render(<BaseView view={liveView({}, 5000)} connected />);
    expect(screen.getByTestId("base-live").textContent).toMatch(/Stale/);
    expect(screen.getByTestId("base-live-detail").textContent).toMatch(/values are unknown/);
    expect(screen.queryByTestId("base-state")).toBeNull();
    expect(screen.getByTestId("base-unknown")).toBeTruthy();
  });

  it("a malformed message is shown as a failure with the reason", () => {
    const s = reduceBase(initialBaseState(), baseStatus({ operating_state: 9 }), 1000);
    render(<BaseView view={deriveBaseView(s, 1010)} connected />);
    expect(screen.getByTestId("base-live").textContent).toMatch(/Malformed message/);
    expect(screen.getByTestId("base-live-detail").textContent).toMatch(/operating_state out of range/);
    expect(screen.queryByTestId("base-state")).toBeNull();
  });

  it("an inhibited base reads as a software stop, never as safety stopped", () => {
    const view = liveView({ operating_state: 3, ui_stop_active: 2, command_acceptance: 1 });
    const { container } = render(<BaseView view={view} connected />);
    expect(screen.getByTestId("base-state").textContent).toBe("Inhibited (software stop)");
    expect(container.textContent).not.toMatch(/safety.?stopped/i);
  });

  it("lists faults and flags a full fault list", () => {
    const view = liveView({
      operating_state: 1,
      command_acceptance: 1,
      state: 4,
      fault_list_overflow: true,
      faults: [{ code: 18004, severity: 2, lifecycle: 2, condition_active: 2, inhibits_motion: true }],
    });
    render(<BaseView view={view} connected />);
    const faults = screen.getByTestId("base-faults").textContent;
    expect(faults).toMatch(/Driver fault \(18004\)/);
    expect(faults).toMatch(/inhibits motion/);
    expect(faults).toMatch(/Fault list is full/);
  });

  it("shows a sequence gap warning", () => {
    let s = reduceBase(initialBaseState(), baseStatus(), 1000);
    s = reduceBase(s, baseStatus({ sequence: 105 }), 1100);
    render(<BaseView view={deriveBaseView(s, 1150)} connected />);
    expect(screen.getByTestId("base-gaps").textContent).toMatch(/1/);
  });

  describe("read-only", () => {
    let mock;
    beforeEach(() => {
      mock = installMockRoslib();
    });
    afterEach(() => uninstallMockRoslib());

    it("creates no topic, service or action and renders no control", () => {
      const { container } = render(<BaseView view={liveView()} connected />);
      expect(mock.registry.topics).toHaveLength(0);
      expect(container.querySelectorAll("button, input, select, textarea, a")).toHaveLength(0);
    });
  });
});
