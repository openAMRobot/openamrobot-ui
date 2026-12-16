import React from "react";
import { render, screen } from "@testing-library/react";
import "@testing-library/jest-dom";

import ComponentInspector from "./ComponentInspector";
import * as THREE from "three";

// ui#93: the inspector must not state a joint position the robot never reported.
// A joint with no value reads "Unknown", never "0.000 rad".

const joint = {
  urdfName: "joint_a",
  jointType: "revolute",
  limit: { lower: -1, upper: 1 },
  angle: 0, // the URDF loader's default; must NOT be shown as a reading
  axis: { x: 0, y: 0, z: 1 },
  position: { x: 0, y: 0, z: 0 },
  quaternion: new THREE.Quaternion(),
  children: [],
};
const ROBOT = { joints: { joint_a: joint }, links: {} };
const SELECTED = { kind: "joint", name: "joint_a" };

// A gripper: finger_b has no motor of its own, it mimics finger_a.
const fingerA = { ...joint, urdfName: "finger_a" };
const fingerB = {
  ...joint,
  urdfName: "finger_b",
  mimicJoint: "finger_a",
  multiplier: 1,
  offset: 0,
};
const GRIPPER = { joints: { finger_a: fingerA, finger_b: fingerB }, links: {} };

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
    expect(screen.getByText("Unknown")).toBeInTheDocument();
    expect(screen.queryByText(/0\.000 rad/)).toBeNull();
  });
  it("shows Unknown for a mimic joint that was not reported, even when its source was", () => {
    // Decision from the #97 review: show only what /joint_states reported.
    // Do not compute a mimic joint's value from its source joint.
    render(
      <ComponentInspector
        robot={GRIPPER}
        selected={{ kind: "joint", name: "finger_b" }}
        mode="live"
        jointValues={{ finger_a: 0.5 }}
      />
    );
    expect(screen.getByText("Unknown")).toBeInTheDocument();
    expect(screen.getByText(/mimics "finger_a"/)).toBeInTheDocument();
    expect(screen.queryByText(/0\.500 rad/)).toBeNull();
  });
});

