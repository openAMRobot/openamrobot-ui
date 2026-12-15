// Proposed, fixture-only internal UI state. NOT a ROS wire/API contract.
// No transport, timers, commands or vendor SDKs. Production integration is gated.
function jointSnapshot({ connected, names, positions, receivedAt, now, maxAgeMs }, required) {
  const valid = connected === true && Array.isArray(names) && Array.isArray(positions)
    && names.length === positions.length && new Set(names).size === names.length
    && Number.isFinite(receivedAt) && Number.isFinite(now) && now >= receivedAt
    && Number.isFinite(maxAgeMs) && maxAgeMs > 0;
  const fresh = valid && now - receivedAt <= maxAgeMs;
  return Object.fromEntries(required.map((name) => {
    const index = valid ? names.indexOf(name) : -1;
    const value = index >= 0 ? positions[index] : null;
    const finite = typeof value === "number" && Number.isFinite(value);
    return [name, { value: fresh && finite ? value : null,
      state: connected !== true ? "DISCONNECTED" : !valid || !finite ? "UNKNOWN" : !fresh ? "STALE" : "REPORTED" }];
  }));
}

module.exports = { jointSnapshot };
