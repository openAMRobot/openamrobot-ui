// Pure adapter for the PROPOSED I8 /base/status message (openamr_base_msgs/
// BaseStatus, openamrobot-interfaces draft PR #38). The contract is not
// accepted, so every name and number here follows the proposal and may change.
// No ROS, no browser APIs: it runs in plain Jest and is the one place the Base
// page reads the message through.
//
// Rules taken from the proposal's CONTRACT.md:
// - Freshness uses the local receipt time, never header.stamp.
// - A retained message delivered on subscribe does not show the publisher is
//   alive: the stream is live only after a further message arrives in time.
// - 0 is UNKNOWN for every enum. Missing, stale or unsupported data is never
//   shown as healthy, safe or as an observed E-stop.
// - A malformed message is a failure, never UNKNOWN and never nominal.
// - INHIBITED is a software stop. It is never SAFETY_STOPPED. safety_ok and the
//   other safety observations are diagnostics, not safety evidence.

export const BASE_CONTRACT_VERSION = 1;

// /base/status is published at 10 Hz and is stale after 0.5 s (proposal).
export const BASE_STATUS_STALE_AFTER_MS = 500;

export const LIVE = {
  NO_DATA: "No data",
  AWAITING: "Waiting for a live message",
  FRESH: "Fresh",
  STALE: "Stale",
  UNSUPPORTED: "Unsupported contract version",
  MALFORMED: "Malformed message",
};

export const UNKNOWN_TEXT = "Unknown";

const OPERATING_STATE = {
  1: "Locked",
  2: "Run",
  3: "Inhibited (software stop)",
  4: "Charging",
  5: "Charger fault",
};
const HEALTH = { 1: "Initializing", 2: "Ready", 3: "Degraded", 4: "Faulted" };
const READINESS = { 1: "Not ready", 2: "Ready" };
const ACCEPTANCE = { 1: "Rejecting", 2: "Accepting" };
const RECOVERY = { 1: "Not required", 2: "Required" };
const HOST_LINK = { 1: "OK", 2: "Lost" };
const APPLIED = { 1: "OK", 2: "Timed out", 3: "Inhibited" };
const POWERED_DEBUG = { 1: "Disabled", 2: "Enabled" };
const RESET_CAUSE = { 1: "Power on", 2: "Brownout", 3: "Watchdog", 4: "Software", 5: "Pin" };
const OBS = { 1: "No", 2: "Yes" };
const SUBSYSTEM_STATE = { 1: "Absent", 2: "Stale", 3: "Degraded", 4: "OK" };
const SEVERITY = { 1: "Warning", 2: "Fault" };
const LIFECYCLE = { 1: "Active", 2: "Latched", 3: "Acknowledged", 4: "Cleared" };

const SUBSYSTEM_NAME = {
  1: "Motor driver",
  2: "Encoders",
  3: "IMU",
  4: "BMS",
  5: "Range front left",
  6: "Range front right",
  7: "Range rear left",
  8: "Range rear right",
  9: "Cliff front",
  10: "Cliff rear",
  11: "Lift node link",
};

// Provisional names for BaseFault codes. The registry owns the real text.
const FAULT_NAME = {
  18001: "Command timeout",
  18002: "Host link lost",
  18003: "Driver comms lost",
  18004: "Driver fault",
  18005: "Driver feedback invalid",
  18006: "Encoder or odometry fault",
  18007: "IMU fault",
  18008: "BMS comms lost",
  18009: "BMS fault",
  18010: "Safety input unknown",
  18011: "Safety input contradictory",
  18012: "PNOZ diagnostic not enabled",
  18013: "Contract mismatch",
  18014: "Transport failure",
  18015: "Fault list overflow",
  18018: "E-stop diagnostic active",
  18019: "RESET input high",
  18021: "Charger fault",
  18022: "Charge interlock fault",
  18023: "Drive config mismatch",
  18028: "E-stop diagnostic unknown",
};
export const faultName = (code) => FAULT_NAME[code] || `Code ${code}`;

const REASON_BITS = [
  [1, "PNOZ diagnostic not enabled"],
  [2, "E-stop diagnostic active"],
  [4, "Host session lost"],
  [8, "BMS fault"],
  [16, "Input invalid"],
  [32, "Charger fault"],
  [64, "Charge interlock"],
  [128, "Drive fault"],
  [256, "Drive comms"],
  [512, "Drive config"],
  [1024, "RESET input high"],
  [2048, "E-stop diagnostic unknown"],
];

const pick = (table, value) => table[value] || UNKNOWN_TEXT;

// ---------------------------------------------------------------- validation

const ENUM_MAX = {
  powered_debug: 2,
  state: 4,
  operating_state: 5,
  readiness: 2,
  ui_stop_active: 2,
  host_stop_active: 2,
  command_acceptance: 2,
  recovery: 2,
  host_link: 2,
  applied_command_state: 3,
  safety_ok: 2,
  base_estop_pressed: 2,
  reset_pressed: 2,
  reset_required: 2,
  charge_inhibit_active: 2,
  charger_fault: 2,
  reset_cause: 5,
};

const isUint = (v) => Number.isInteger(v) && v >= 0;

/** Returns a list of problems. Empty means the message is well formed. */
export const validateBaseStatus = (msg) => {
  const problems = [];
  if (!msg || typeof msg !== "object" || Array.isArray(msg)) return ["not an object"];
  Object.entries(ENUM_MAX).forEach(([field, max]) => {
    const v = msg[field];
    if (!isUint(v) || v > max) problems.push(`${field} out of range`);
  });
  ["boot_id", "sequence"].forEach((field) => {
    if (!isUint(msg[field])) problems.push(`${field} missing or invalid`);
  });
  if (!Array.isArray(msg.faults) || msg.faults.length > 16) problems.push("faults list invalid");
  if (!Array.isArray(msg.subsystems) || msg.subsystems.length > 16) problems.push("subsystems list invalid");
  if (!problems.length) {
    msg.faults.forEach((f, i) => {
      if (!f || !isUint(f.code)) problems.push(`faults[${i}].code invalid`);
    });
    msg.subsystems.forEach((s, i) => {
      if (!s || !isUint(s.subsystem) || !isUint(s.state) || s.state > 4) problems.push(`subsystems[${i}] invalid`);
    });
  }
  if (!problems.length) {
    // Contradictions inside one message (proposal: RUN needs both stops clear;
    // motion commands are accepted only in RUN).
    if (msg.operating_state === 2 && (msg.ui_stop_active === 2 || msg.host_stop_active === 2)) {
      problems.push("RUN with a stop active");
    }
    if (msg.command_acceptance === 2 && msg.operating_state !== 2) {
      problems.push("accepting commands outside RUN");
    }
  }
  return problems;
};

// ------------------------------------------------------------------- reducer

export const initialBaseState = () => ({
  msg: null, // last accepted message
  receivedAt: null, // local monotonic ms of that message
  confirmedLive: false, // a further message arrived after the first
  rejected: null, // { kind, problems, receivedAt } for the latest bad message
  ignored: 0, // duplicates and out-of-order messages dropped
  gaps: 0, // sequence discontinuities seen on the current boot
});

// uint32 wrap-aware ordering: positive when b is after a.
const seqDelta = (a, b) => ((b - a + 0x80000000) >>> 0) - 0x80000000;

/** A connect or reconnect starts with no data and nothing replayed. */
export const resetBase = () => initialBaseState();

export const reduceBase = (state, msg, nowMs) => {
  if (msg && typeof msg === "object" && Number.isFinite(msg.contract_version) && msg.contract_version !== BASE_CONTRACT_VERSION) {
    return { ...state, rejected: { kind: LIVE.UNSUPPORTED, problems: [`contract_version ${msg.contract_version}`], receivedAt: nowMs } };
  }
  const problems = validateBaseStatus(msg);
  if (msg?.contract_version !== BASE_CONTRACT_VERSION) problems.unshift("contract_version missing");
  if (problems.length) {
    return { ...state, rejected: { kind: LIVE.MALFORMED, problems, receivedAt: nowMs } };
  }
  const prev = state.msg;
  const sameBoot = prev && prev.boot_id === msg.boot_id;
  if (sameBoot) {
    const delta = seqDelta(prev.sequence, msg.sequence);
    if (delta <= 0) return { ...state, ignored: state.ignored + 1 };
    return {
      ...state,
      msg,
      receivedAt: nowMs,
      confirmedLive: true,
      rejected: null,
      gaps: state.gaps + (delta > 1 ? 1 : 0),
    };
  }
  // First message, or a new boot: it counts as retained until another follows.
  return { ...state, msg, receivedAt: nowMs, confirmedLive: false, rejected: null, gaps: 0 };
};

// --------------------------------------------------------------------- view

const unknownView = (live, extra = {}) => ({
  live,
  ageSeconds: null,
  problems: [],
  gaps: 0,
  ...extra,
  known: false,
});

const obsRow = (label, value) => ({ label, value: pick(OBS, value) });

/** What the Base page shows. Anything not fresh and valid is UNKNOWN. */
export const deriveBaseView = (state, nowMs) => {
  if (state.rejected && (!state.msg || state.rejected.receivedAt >= state.receivedAt)) {
    return unknownView(state.rejected.kind, { problems: state.rejected.problems });
  }
  if (!state.msg) return unknownView(LIVE.NO_DATA);
  const age = nowMs - state.receivedAt;
  const ageSeconds = Number.isFinite(age) ? Math.max(0, age) / 1000 : null;
  if (!Number.isFinite(age) || age > BASE_STATUS_STALE_AFTER_MS) return unknownView(LIVE.STALE, { ageSeconds });
  if (!state.confirmedLive) return unknownView(LIVE.AWAITING, { ageSeconds });

  const m = state.msg;
  const faults = m.faults.map((f) => ({
    code: f.code,
    name: faultName(f.code),
    severity: pick(SEVERITY, f.severity),
    lifecycle: pick(LIFECYCLE, f.lifecycle),
    condition: pick(OBS, f.condition_active),
    inhibitsMotion: f.inhibits_motion === true,
  }));
  return {
    live: LIVE.FRESH,
    known: true,
    ageSeconds,
    problems: [],
    gaps: state.gaps,
    controller: { id: m.controller_id || UNKNOWN_TEXT, firmware: m.firmware_version || UNKNOWN_TEXT, poweredDebug: pick(POWERED_DEBUG, m.powered_debug) },
    operating: {
      state: pick(OPERATING_STATE, m.operating_state),
      health: pick(HEALTH, m.state),
      readiness: pick(READINESS, m.readiness),
      uiStop: pick(OBS, m.ui_stop_active),
      hostStop: pick(OBS, m.host_stop_active),
      commandAcceptance: pick(ACCEPTANCE, m.command_acceptance),
      recovery: pick(RECOVERY, m.recovery),
      hostLink: pick(HOST_LINK, m.host_link),
    },
    appliedCommand: {
      state: pick(APPLIED, m.applied_command_state),
      linear: Number.isFinite(m.applied_linear_x_mps) ? m.applied_linear_x_mps : null,
      angular: Number.isFinite(m.applied_angular_z_radps) ? m.applied_angular_z_radps : null,
    },
    // Diagnostics only. None of these is safety evidence.
    observations: [
      obsRow("Safety OK input", m.safety_ok),
      obsRow("Base E-stop input", m.base_estop_pressed),
      obsRow("RESET input", m.reset_pressed),
      obsRow("Reset required", m.reset_required),
      obsRow("Charge inhibit output", m.charge_inhibit_active),
      obsRow("Charger fault line", m.charger_fault),
    ],
    resetCause: pick(RESET_CAUSE, m.reset_cause),
    firstReason: m.first_reason ? faultName(m.first_reason) : "None",
    reasons: REASON_BITS.filter(([bit]) => (m.reason_mask & bit) !== 0).map(([, name]) => name),
    faults,
    faultListOverflow: m.fault_list_overflow === true,
    subsystems: m.subsystems.map((s) => ({
      name: SUBSYSTEM_NAME[s.subsystem] || UNKNOWN_TEXT,
      state: pick(SUBSYSTEM_STATE, s.state),
      faultCode: s.fault_code || 0,
    })),
  };
};
