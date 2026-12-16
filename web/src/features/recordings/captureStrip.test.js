import { BACKEND, HEALTH, REASON, deriveCapture, streamHealth } from "./captureStrip";

const fresh = (id, at = 1000) => ({ id, label: id, receivedAtMs: at, staleAfterMs: 500 });
const idle = { recording: null, replay: null };
const base = {
  streams: [fresh("head"), fresh("wrist")],
  topics: ["/head/image", "/wrist/image"],
  label: "Episode 1",
  apiStatus: idle,
  nowMs: 1200,
};

describe("stream health", () => {
  it("no data, fresh and stale", () => {
    expect(streamHealth({ receivedAtMs: null, staleAfterMs: 500 }, 1000)).toBe(HEALTH.NO_DATA);
    expect(streamHealth({ staleAfterMs: 500 }, 1000)).toBe(HEALTH.NO_DATA);
    expect(streamHealth(fresh("a", 1000), 1500)).toBe(HEALTH.FRESH);
    expect(streamHealth(fresh("a", 1000), 1501)).toBe(HEALTH.STALE);
  });
  it("a stream with no valid limit is never fresh", () => {
    expect(streamHealth({ receivedAtMs: 1000, staleAfterMs: 0 }, 1000)).toBe(HEALTH.STALE);
    expect(streamHealth({ receivedAtMs: 1000 }, 1000)).toBe(HEALTH.STALE);
  });
});

describe("Record rules", () => {
  it("is on only when every condition holds", () => {
    const v = deriveCapture(base);
    expect(v.canRecord).toBe(true);
    expect(v.blockers).toEqual([]);
  });

  it("is off with no streams configured", () => {
    const v = deriveCapture({ ...base, streams: [] });
    expect(v.canRecord).toBe(false);
    expect(v.blockers).toContain(REASON.NO_STREAMS);
  });

  it("is off when any stream is stale or has no data", () => {
    expect(deriveCapture({ ...base, nowMs: 2000 }).canRecord).toBe(false);
    const v = deriveCapture({ ...base, streams: [fresh("head"), { id: "wrist", label: "wrist", receivedAtMs: null, staleAfterMs: 500 }] });
    expect(v.canRecord).toBe(false);
    expect(v.blockers).toContain(REASON.STREAM_NOT_FRESH);
  });

  it("never records all topics: no topics, or a bad topic, blocks Record", () => {
    expect(deriveCapture({ ...base, topics: [] }).blockers).toContain(REASON.NO_TOPICS);
    expect(deriveCapture({ ...base, topics: undefined }).blockers).toContain(REASON.NO_TOPICS);
    expect(deriveCapture({ ...base, topics: null }).blockers).toContain(REASON.NO_TOPICS);
  });

  it("rejects a bad topic name and a bad label", () => {
    expect(deriveCapture({ ...base, topics: ["head/image"] }).blockers).toContain(REASON.BAD_TOPIC);
    expect(deriveCapture({ ...base, topics: ["/a b"] }).canRecord).toBe(false);
    expect(deriveCapture({ ...base, label: "" }).blockers).toContain(REASON.BAD_LABEL);
    expect(deriveCapture({ ...base, label: " bad/label " }).canRecord).toBe(false);
    expect(deriveCapture({ ...base, label: "x".repeat(65) }).canRecord).toBe(false);
    expect(deriveCapture({ ...base, label: "  Trial 2  " }).label).toBe("Trial 2");
  });

  it("an unknown recorder state blocks Record and is never read as idle", () => {
    const v = deriveCapture({ ...base, apiStatus: null });
    expect(v.backend).toBe(BACKEND.UNKNOWN);
    expect(v.canRecord).toBe(false);
    expect(deriveCapture({ ...base, apiStatus: {} }).backend).toBe(BACKEND.UNKNOWN);
  });

  it("a recording in progress blocks a second Record", () => {
    const v = deriveCapture({ ...base, apiStatus: { recording: { id: "r1", name: "Episode 1" } } });
    expect(v.canRecord).toBe(false);
    expect(v.blockers).toContain(REASON.ALREADY_RECORDING);
  });
});

describe("Stop rules", () => {
  it("is on for a running recording even when streams are stale and the label is empty", () => {
    const v = deriveCapture({
      ...base,
      streams: [],
      label: "",
      nowMs: 99999,
      apiStatus: { recording: { id: "r1", name: "Episode 1" } },
    });
    expect(v.canStop).toBe(true);
    expect(v.activeRecording.name).toBe("Episode 1");
  });

  it("is off when idle or unknown", () => {
    expect(deriveCapture(base).canStop).toBe(false);
    expect(deriveCapture({ ...base, apiStatus: null }).canStop).toBe(false);
  });
});
