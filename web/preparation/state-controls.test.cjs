const { test } = require("node:test");
const assert = require("node:assert/strict");
const { jointSnapshot, gateReason, initialState, canExecute, transition } = require("../src/features/upperbodyPreparation/preparationState");
const NOW = 100;
const gates = () => ({ connected: true, fresh: true, profileKnown: true, configurationMatch: true,
  backendReady: true, baseArmExclusive: true, ownership: { granted: true, leaseId: "fixture", expiresAt: 200 },
  capabilities: { plan: true, preview: true, execute: true, groups: ["fixture_left"] } });
function event(s, type, fields = {}, g = gates(), now = NOW) {
  return transition(s, { type, session: s.session, operationId: s.operationId, ...fields }, g, now);
}
function planned() {
  let s = event(initialState(), "PLAN", { operationId: "fixture-op", group: "fixture_left" });
  return event(s, "PLAN_RESULT", { success: true, planId: "fixture-plan", expiresAt: 180 });
}
function previewed() {
  let s = event(planned(), "PREVIEW");
  return event(s, "PREVIEW_RESULT", { success: true, planId: "fixture-plan" });
}
const sample = () => ({ connected: true, names: ["left", "right"], positions: [0, 0.2], receivedAt: 90, now: NOW, maxAgeMs: 20 });

test("missing data is null, never fabricated zero or readiness", () => {
  const s = jointSnapshot({ ...sample(), names: [], positions: [] }, ["left"]);
  assert.deepEqual(s.left, { value: null, state: "UNKNOWN" });
  assert.equal(jointSnapshot(sample(), ["left"]).left.value, 0); // Measured zero stays valid.
});
test("stale and disconnected values invalidate display", () => {
  assert.deepEqual(jointSnapshot({ ...sample(), now: 200 }, ["left"]).left, { value: null, state: "STALE" });
  assert.deepEqual(jointSnapshot({ ...sample(), connected: false }, ["left"]).left, { value: null, state: "DISCONNECTED" });
});
test("non-finite, missing and malformed samples remain unknown", () => {
  for (const positions of [[NaN, 1], [Infinity, 1], ["0", 1], [0]]) {
    assert.equal(jointSnapshot({ ...sample(), positions }, ["left"]).left.value, null);
  }
  for (const patch of [{ names: ["left", "left"] }, { receivedAt: 101 }, { maxAgeMs: null }]) {
    assert.equal(jointSnapshot({ ...sample(), ...patch }, ["left"]).left.value, null);
  }
});
test("partial message cannot refresh an absent joint", () => {
  const s = jointSnapshot({ ...sample(), names: ["left"], positions: [.1] }, ["left", "right"]);
  assert.equal(s.left.state, "REPORTED"); assert.equal(s.right.state, "UNKNOWN");
});
test("every readiness input must be explicitly true", () => {
  for (const key of ["connected", "fresh", "profileKnown", "configurationMatch", "backendReady", "baseArmExclusive"]) {
    const g = gates(); delete g[key]; assert.ok(gateReason(g, NOW));
    assert.equal(canExecute(previewed(), g, NOW), false);
  }
});
test("lease denial, expiry and missing ownership block", () => {
  for (const ownership of [null, { granted: false }, { granted: true, leaseId: "x", expiresAt: 100 }]) {
    assert.equal(canExecute(previewed(), { ...gates(), ownership }, NOW), false);
  }
});
test("failed plan cannot produce an executable state", () => {
  let s = event(initialState(), "PLAN", { operationId: "op", group: "fixture_left" });
  s = event(s, "PLAN_RESULT", { success: false });
  assert.equal(s.phase, "PLAN_FAILED"); assert.equal(canExecute(s, gates(), NOW), false);
});
test("successful plan still requires preview and capability", () => {
  assert.equal(canExecute(planned(), gates(), NOW), false);
  assert.equal(event(planned(), "EXECUTE").phase, "PLANNED");
  assert.equal(canExecute(previewed(), gates(), NOW), true);
  assert.equal(canExecute(previewed(), { ...gates(), capabilities: {} }, NOW), false);
});
test("preview plan mismatch and expired plan reject execution", () => {
  const s = event(event(planned(), "PREVIEW"), "PREVIEW_RESULT", { success: true, planId: "wrong" });
  assert.equal(canExecute(s, gates(), NOW), false);
  assert.equal(canExecute(previewed(), gates(), 181), false);
});
test("unsupported coordinated group is not a discovered capability", () => {
  assert.equal(event(initialState(), "PLAN", { group: "both", operationId: "op" }).phase, "IDLE");
});
for (const outcome of ["SUCCEEDED", "REJECTED", "TIMED_OUT", "CANCELLED", "FAILED"]) {
  test(`terminal result preserves ${outcome}`, () => {
    const s = event(event(previewed(), "EXECUTE"), "RESULT", { outcome });
    assert.equal(s.phase, "TERMINAL"); assert.equal(s.outcome, outcome);
  });
}
test("progress is bounded and not terminal success", () => {
  let s = event(previewed(), "EXECUTE");
  for (const percent of [NaN, -1, 101]) assert.equal(event(s, "PROGRESS", { percent }).progress, 0);
  s = event(s, "PROGRESS", { percent: 100 }); assert.equal(s.outcome, null);
});
test("disconnect then reconnect never repeats an earlier action", () => {
  const active = event(previewed(), "EXECUTE");
  const disconnected = event(active, "DISCONNECT");
  assert.equal(disconnected.outcome, "UNKNOWN"); // Not assumed cancelled or failed.
  const reconnected = event(disconnected, "RECONNECT");
  assert.equal(reconnected.phase, "IDLE"); assert.equal(reconnected.planId, null);
  assert.equal(canExecute(reconnected, gates(), NOW), false);
  const late = transition(reconnected, { type: "RESULT", session: active.session, operationId: active.operationId, outcome: "SUCCEEDED" }, gates(), NOW);
  assert.deepEqual(late, reconnected);
});
test("old operation/session results are ignored", () => {
  const s = planned();
  for (const patch of [{ session: 99 }, { operationId: "other" }]) {
    assert.deepEqual(transition(s, { type: "PREVIEW", session: s.session, operationId: s.operationId, ...patch }, gates(), NOW), s);
  }
});
test("target change and ownership/readiness invalidation discard the plan", () => {
  for (const type of ["TARGET_CHANGE", "INVALIDATE"]) {
    const s = event(previewed(), type); assert.equal(s.planId, null); assert.equal(canExecute(s, gates(), NOW), false);
  }
});
test("malformed capabilities, identifiers and unknown clock fail closed", () => {
  assert.equal(canExecute(previewed(), gates(), NaN), false);
  const s = initialState();
  assert.deepEqual(event(s, "PLAN", { group: "fixture_left", operationId: {} }), s);
  assert.deepEqual(event(s, "PLAN", { group: "fixture_left", operationId: "op" }, { ...gates(), capabilities: { plan: true, groups: {} } }), s);
  let planning = event(s, "PLAN", { group: "fixture_left", operationId: "op" });
  assert.equal(event(planning, "PLAN_RESULT", { success: true, planId: {}, expiresAt: 180 }).phase, "PLAN_FAILED");
});
