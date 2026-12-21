// Development-only fixture preview. Deliberately not imported by production routes.
import React, { useEffect, useRef, useState } from "react";
import { jointSnapshot, gateReason, initialState, canExecute, transition } from "./preparationState";

const JOINTS = ["left_arm_fixture_joint", "right_arm_fixture_joint", "left_gripper_fixture_joint", "right_gripper_fixture_joint", "lift_fixture_joint"];
const NOW = 10000; // Explicit fixture clock; no inferred runtime freshness policy.
const cases = {
  missing: { title: "Missing data", connected: true, fresh: false },
  ready: { title: "Ready fixture", connected: true, fresh: true },
  stale: { title: "Stale fixture", connected: true, fresh: false },
  disconnected: { title: "Disconnected fixture", connected: false, fresh: false },
  mismatch: { title: "Configuration mismatch fixture", connected: true, fresh: true, mismatch: true },
  ownership: { title: "Ownership denied fixture", connected: true, fresh: true, denied: true },
};

export default function UpperbodyPreparation() {
  const [scenario, setScenario] = useState("missing");
  const [profile, setProfile] = useState("mock");
  const [group, setGroup] = useState("fixture_left");
  const [state, setState] = useState(initialState);
  const counter = useRef(0);
  const c = cases[scenario];
  const gates = { connected: c.connected, fresh: c.fresh, profileKnown: true,
    configurationMatch: !c.mismatch && scenario !== "missing", backendReady: scenario !== "missing",
    baseArmExclusive: scenario !== "missing", ownership: c.denied || scenario === "missing" ? null
      : { granted: true, leaseId: "fixture-lease-not-a-real-grant", expiresAt: NOW + 1000 },
    capabilities: scenario === "missing" || !c.connected || !c.fresh ? null : { groups: ["fixture_left", "fixture_right"],
      namedPoses: ["fixture_pose_A"], plan: true, preview: true, execute: true, gripper: false, cartesian: false, lift: false } };
  const joints = jointSnapshot({ connected: c.connected, names: scenario === "missing" ? [] : JOINTS,
    positions: scenario === "missing" ? [] : [.1, -.2, .01, .02, .15], receivedAt: c.fresh ? NOW : NOW - 2000,
    now: NOW, maxAgeMs: 500 }, JOINTS);
  const reason = gateReason(gates, NOW);
  useEffect(() => {
    setState((s) => transition(s, { type: "INVALIDATE" }, {}, NOW));
  }, [scenario, profile, group]);
  const event = (type, fields = {}) => setState((s) => transition(s,
    { type, session: s.session, operationId: s.operationId, ...fields }, gates, NOW));
  const plan = () => {
    const id = `fixture-operation-${++counter.current}`;
    setState((s) => transition(s, { type: "PLAN", session: s.session, operationId: id, group }, gates, NOW));
  };
  return <main style={{ maxWidth: 1000, margin: "auto", padding: 24, fontFamily: "system-ui", color: "#172033" }}>
    <h1>Upperbody telemetry and manipulation preparation</h1>
    <p role="note"><strong>FIXTURE PREVIEW — no robot connected; no ROS or command transport.</strong></p>
    <p>Internal UI test states only. These names and policies are not approved runtime endpoints or physical values.</p>
    <label>Fixture scenario <select value={scenario} onChange={(e) => setScenario(e.target.value)}>
      {Object.entries(cases).map(([key, v]) => <option key={key} value={key}>{v.title}</option>)}
    </select></label>{" "}
    <label>Fixture profile <select value={profile} onChange={(e) => setProfile(e.target.value)}>
      {["mock", "simulation", "physical"].map((p) => <option key={p}>{p}</option>)}
    </select></label>
    <p>Profile label: {profile} fixture; selecting physical does not connect hardware.</p>
    <section aria-label="Read-only telemetry"><h2>Read-only telemetry</h2>
      <table><thead><tr><th>Fixture joint</th><th>Reported value</th><th>State</th></tr></thead>
        <tbody>{Object.entries(joints).map(([name, j]) => <tr key={name}><td>{name}</td>
          <td>{j.value === null ? "Unknown" : `${j.value} ${name.includes("gripper") || name.includes("lift") ? "m" : "rad"}`}</td><td>{j.state}</td></tr>)}</tbody></table>
      <p>Controller status / diagnostics / base readiness: Unknown — no approved producer attached.</p>
      <p>Backend readiness fixture: {gates.backendReady && gates.fresh && gates.connected ? "Reported by fixture" : "Unknown"}</p>
      <p>Ownership fixture: {gates.fresh && gates.connected && gates.ownership ? "Fixture lease present" : "Unknown or denied"}</p>
      <p>Configuration/calibration match: {scenario === "missing" || !c.connected || !c.fresh ? "Unknown" : c.mismatch ? "Mismatch" : "Fixture match only"}</p>
    </section>
    <section aria-label="Manipulation fixture"><h2>Capability-driven controls (fixture only)</h2>
      <label>Fixture group <select value={group} onChange={(e) => setGroup(e.target.value)}>
        {(gates.capabilities?.groups || []).map((g) => <option key={g}>{g}</option>)}
      </select></label>
      <p>Named poses: {gates.capabilities?.namedPoses.join(", ") || "Unknown"}</p>
      <p>Gripper / Cartesian / lift execution: {gates.capabilities ? "Unsupported in fixture" : "Unknown"}</p>
      <p role="status">{reason || "Fixture gates satisfied; not a real readiness decision"}</p>
      <p data-testid="operation-state">Phase: {state.phase}; outcome: {state.outcome || "None"}; progress: {state.progress === null ? "Unknown" : `${state.progress}%`}</p>
      <button disabled={!!reason || !gates.capabilities?.plan || ["PLANNING", "PREVIEWING", "EXECUTING"].includes(state.phase)} onClick={plan}>Plan fixture</button>{" "}
      <button disabled={state.phase !== "PLANNING"} onClick={() => event("PLAN_RESULT", { success: true, planId: "fixture-plan", expiresAt: NOW + 500 })}>Supply successful fixture plan</button>{" "}
      <button disabled={state.phase !== "PLANNING"} onClick={() => event("PLAN_RESULT", { success: false })}>Supply failed fixture plan</button>{" "}
      <button disabled={!!reason || state.phase !== "PLANNED"} onClick={() => event("PREVIEW")}>Preview fixture</button>{" "}
      <button disabled={state.phase !== "PREVIEWING"} onClick={() => event("PREVIEW_RESULT", { success: true, planId: state.planId })}>Supply fixture preview</button>{" "}
      <button disabled={!canExecute(state, gates, NOW)} onClick={() => event("EXECUTE")}>Execute fixture locally</button>
      <button disabled={state.phase !== "EXECUTING"} onClick={() => event("PROGRESS", { percent: 50 })}>Supply 50% fixture progress</button>
      {state.phase === "PREVIEWED" && <p>Preview: synthetic fixture plan {state.planId}; no real trajectory loaded.</p>}
      <div>{["SUCCEEDED", "REJECTED", "TIMED_OUT", "CANCELLED", "FAILED"].map((outcome) =>
        <button key={outcome} disabled={state.phase !== "EXECUTING"} onClick={() => event("RESULT", { outcome })}>Supply {outcome} fixture result</button>)}</div>
      <button onClick={() => event("DISCONNECT")}>Simulate disconnect</button>{" "}
      <button onClick={() => event("RECONNECT")}>Simulate reconnect</button>
      <p>Reconnect discards the plan; no earlier action is replayed. Connection loss does not prove cancellation.</p>
    </section>
  </main>;
}
