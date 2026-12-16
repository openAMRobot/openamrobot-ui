// Pure rules for the capture strip (RC2-U05f). No React, no network.
//
// The strip lets an operator start and stop a recording through the existing
// Flask recordings API. It never records "all topics" and it never decides
// that data is good by itself: stream health is an input, supplied by whoever
// mounts the strip. With no health input every stream is Unknown and Record
// stays disabled. A recording in progress is always stoppable.

// Same rule as the backend (flask_app.py RECORDING_NAME_RE and TOPIC_NAME_RE).
export const LABEL_RE = /^[A-Za-z0-9][A-Za-z0-9 _.-]{0,63}$/;
export const TOPIC_RE = /^\/[A-Za-z0-9_/]{1,255}$/;

export const HEALTH = {
  NO_DATA: "No data",
  FRESH: "Fresh",
  STALE: "Stale",
};

export const BACKEND = {
  UNKNOWN: "unknown", // not asked yet, or the last ask failed
  IDLE: "idle",
  RECORDING: "recording",
};

export const REASON = {
  NO_STREAMS: "No streams configured",
  NO_TOPICS: "No topics configured",
  BAD_TOPIC: "A configured topic name is invalid",
  STREAM_NOT_FRESH: "A required stream is not fresh",
  BAD_LABEL: "Enter an episode label (letters, numbers, spaces, dot, underscore, hyphen; up to 64)",
  BACKEND_UNKNOWN: "Recorder state is unknown",
  ALREADY_RECORDING: "A recording is already in progress",
};

/** Health of one stream from the local receipt time of its latest message. */
export const streamHealth = (stream, nowMs) => {
  const at = stream?.receivedAtMs;
  if (at === null || at === undefined || !Number.isFinite(at) || !Number.isFinite(nowMs)) return HEALTH.NO_DATA;
  const limit = Number.isFinite(stream.staleAfterMs) && stream.staleAfterMs > 0 ? stream.staleAfterMs : 0;
  // A stream with no valid limit is never judged fresh.
  if (!limit) return HEALTH.STALE;
  return nowMs - at <= limit ? HEALTH.FRESH : HEALTH.STALE;
};

export const backendState = (apiStatus) => {
  if (!apiStatus || typeof apiStatus !== "object" || !("recording" in apiStatus)) return BACKEND.UNKNOWN;
  return apiStatus.recording ? BACKEND.RECORDING : BACKEND.IDLE;
};

/**
 * What the strip shows and which buttons are on.
 * streams: [{ id, label, receivedAtMs, staleAfterMs }] supplied by the caller
 * topics:  explicit topic names to record
 * apiStatus: the body of GET /api/recordings/status, or null when unknown
 */
export const deriveCapture = ({ streams = [], topics = [], label = "", apiStatus = null, nowMs }) => {
  const backend = backendState(apiStatus);
  const streamRows = streams.map((s) => ({ id: s.id, label: s.label, health: streamHealth(s, nowMs) }));
  const trimmed = String(label || "").trim();

  const blockers = [];
  if (backend === BACKEND.UNKNOWN) blockers.push(REASON.BACKEND_UNKNOWN);
  if (backend === BACKEND.RECORDING) blockers.push(REASON.ALREADY_RECORDING);
  if (streams.length === 0) blockers.push(REASON.NO_STREAMS);
  else if (streamRows.some((s) => s.health !== HEALTH.FRESH)) blockers.push(REASON.STREAM_NOT_FRESH);
  if (!Array.isArray(topics) || topics.length === 0) blockers.push(REASON.NO_TOPICS);
  else if (!topics.every((t) => typeof t === "string" && TOPIC_RE.test(t))) blockers.push(REASON.BAD_TOPIC);
  if (!LABEL_RE.test(trimmed)) blockers.push(REASON.BAD_LABEL);

  return {
    backend,
    streams: streamRows,
    activeRecording: backend === BACKEND.RECORDING ? apiStatus.recording : null,
    canRecord: blockers.length === 0,
    blockers,
    // Stop is never gated by stream health or the label, only by a known recording.
    canStop: backend === BACKEND.RECORDING,
    label: trimmed,
  };
};
