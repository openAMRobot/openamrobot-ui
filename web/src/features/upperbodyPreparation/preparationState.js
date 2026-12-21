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

function gateReason(g, now) {
  if (!Number.isFinite(now)) return "Clock unknown";
  if (g.connected !== true) return "Disconnected";
  if (g.fresh !== true) return "Readiness/ownership data is stale or unknown";
  if (g.profileKnown !== true) return "Execution profile unknown";
  if (g.configurationMatch !== true) return "Configuration/calibration match unknown or mismatched";
  if (g.backendReady !== true) return "Backend readiness is not confirmed";
  if (g.baseArmExclusive !== true) return "Backend base/arm exclusion is not confirmed";
  if (g.ownership?.granted !== true || !g.ownership.leaseId
      || !Number.isFinite(g.ownership.expiresAt) || g.ownership.expiresAt <= now) return "Ownership lease unavailable or expired";
  return null;
}

function initialState(session = 0) {
  return { session, phase: "IDLE", operationId: null, planId: null,
    planExpiresAt: null, group: null, progress: null, outcome: null, reason: null };
}

function canExecute(s, g, now) {
  return gateReason(g, now) === null && g.capabilities?.execute === true
    && s.phase === "PREVIEWED" && typeof s.planId === "string" && s.planId.length > 0
    && Number.isFinite(s.planExpiresAt) && s.planExpiresAt > now;
}

function transition(s, event, g, now) {
  if (event.type === "DISCONNECT" || event.type === "RECONNECT" || event.type === "TARGET_CHANGE") {
    return { ...initialState(s.session + 1), phase: event.type === "DISCONNECT" ? "UNKNOWN" : "IDLE",
      outcome: event.type === "DISCONNECT" && s.operationId ? "UNKNOWN" : null };
  }
  if (event.type === "INVALIDATE") {
    return { ...initialState(s.session + 1), phase: "UNKNOWN", outcome: s.operationId ? "UNKNOWN" : null,
      reason: "State invalidated; operation outcome is not known" };
  }
  if (event.type === "PLAN") {
    const reason = gateReason(g, now);
    if (reason || g.capabilities?.plan !== true || !Array.isArray(g.capabilities?.groups) || !g.capabilities.groups.includes(event.group)
        || typeof event.operationId !== "string" || !event.operationId.trim() || event.session !== s.session || ["PLANNING", "PREVIEWING", "EXECUTING"].includes(s.phase)) return s;
    return { ...initialState(s.session), phase: "PLANNING", operationId: event.operationId, group: event.group };
  }
  if (event.session !== s.session || event.operationId !== s.operationId || !s.operationId) return s;
  if (event.type === "PLAN_RESULT" && s.phase === "PLANNING") {
    if (event.success !== true || typeof event.planId !== "string" || !event.planId.trim() || !Number.isFinite(event.expiresAt) || event.expiresAt <= now) {
      return { ...s, phase: "PLAN_FAILED", planId: null, planExpiresAt: null, reason: "Plan failed or expired" };
    }
    return { ...s, phase: "PLANNED", planId: event.planId, planExpiresAt: event.expiresAt };
  }
  if (event.type === "PREVIEW" && s.phase === "PLANNED" && !gateReason(g, now)
      && g.capabilities?.preview === true && s.planExpiresAt > now) return { ...s, phase: "PREVIEWING" };
  if (event.type === "PREVIEW_RESULT" && s.phase === "PREVIEWING") {
    if (event.success !== true || event.planId !== s.planId || s.planExpiresAt <= now) {
      return { ...s, phase: "PLAN_FAILED", planId: null, reason: "Preview failed or plan mismatch" };
    }
    return { ...s, phase: "PREVIEWED" };
  }
  if (event.type === "EXECUTE" && canExecute(s, g, now)) return { ...s, phase: "EXECUTING", progress: 0 };
  if (event.type === "PROGRESS" && s.phase === "EXECUTING" && Number.isFinite(event.percent)
      && event.percent >= 0 && event.percent <= 100) return { ...s, progress: event.percent };
  if (event.type === "RESULT" && s.phase === "EXECUTING"
      && ["SUCCEEDED", "REJECTED", "TIMED_OUT", "CANCELLED", "FAILED"].includes(event.outcome)) {
    return { ...s, phase: "TERMINAL", outcome: event.outcome };
  }
  return s;
}

module.exports = { jointSnapshot, gateReason, initialState, canExecute, transition };
