const { test } = require("node:test");
const assert = require("node:assert/strict");
const { jointSnapshot } = require("../src/features/upperbodyPreparation/preparationState");
const NOW = 100;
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
