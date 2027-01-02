import { evaluateRead, stampKey, READ_WINDOW_MS } from "./navStatusRead";

const stamp = (sec, nanosec = 0) => ({ sec, nanosec });
const TRACKED = "100.5";

const message = (
  state,
  { goalStamp = stamp(100, 5), headerSec = 1000, distance = 1.5 } = {},
) => ({
  header: { stamp: stamp(headerSec) },
  task: { state, goal_stamp: goalStamp, distance_remaining: distance },
});

const base = {
  trackedStamp: TRACKED,
  receivedAtMs: 10_000,
  nowMs: 10_400,
  robotNowS: 1000.2,
};

describe("evaluateRead (#107)", () => {
  it("reads the missed outcome of the tracked goal: succeeded, aborted, canceled", () => {
    expect(evaluateRead({ ...base, message: message(4) })).toEqual({ status: 4, distance: null });
    expect(evaluateRead({ ...base, message: message(5) })).toEqual({ status: 6, distance: null });
    expect(evaluateRead({ ...base, message: message(6) })).toEqual({ status: 5, distance: null });
  });

  it("reads an active or recovering goal as Navigating with its distance", () => {
    expect(evaluateRead({ ...base, message: message(2, { distance: 4.35 }) })).toEqual({
      status: 2,
      distance: "4.35",
    });
    expect(evaluateRead({ ...base, message: message(3, { distance: 2 }) })).toEqual({
      status: 2,
      distance: "2.00",
    });
  });

  it("unknown and idle states read Unknown", () => {
    expect(evaluateRead({ ...base, message: message(0) })).toEqual({ status: 0, distance: null });
    expect(evaluateRead({ ...base, message: message(1) })).toEqual({ status: 0, distance: null });
    expect(evaluateRead({ ...base, message: message(7) })).toEqual({ status: 0, distance: null });
  });

  it("another goal stamp reads Unknown — another goal has run since", () => {
    expect(
      evaluateRead({ ...base, message: message(4, { goalStamp: stamp(200, 1) }) }),
    ).toEqual({ status: 0, distance: null });
  });

  it("a zero or missing goal stamp never matches", () => {
    expect(evaluateRead({ ...base, message: message(4, { goalStamp: stamp(0, 0) }) })).toEqual({
      status: 0,
      distance: null,
    });
    expect(stampKey(undefined)).toBeNull();
    expect(stampKey(stamp(0, 0))).toBeNull();
  });

  it("no tracked goal reads Unknown even when the message names a goal", () => {
    expect(evaluateRead({ ...base, trackedStamp: null, message: message(4) })).toEqual({
      status: 0,
      distance: null,
    });
  });

  it("a message older than the heartbeat window reads Unknown", () => {
    expect(evaluateRead({ ...base, nowMs: 10_000 + READ_WINDOW_MS + 1, message: message(4) })).toEqual({
      status: 0,
      distance: null,
    });
    expect(evaluateRead({ ...base, nowMs: 10_000 + READ_WINDOW_MS, message: message(4) }).status).toBe(4);
  });

  it("an old header stamp reads Unknown against robot time; a fresh one is accepted", () => {
    const old = message(4, { headerSec: 990 });
    expect(evaluateRead({ ...base, message: old })).toEqual({ status: 0, distance: null });
    // Without a synced robot clock the header cannot be judged: receive time only.
    expect(evaluateRead({ ...base, robotNowS: null, message: old }).status).toBe(4);
    // Just inside the window on robot time.
    expect(evaluateRead({ ...base, robotNowS: 1000 + READ_WINDOW_MS / 1000, message: message(4, { headerSec: 1000 }) }).status).toBe(4);
  });

  it("a message without a header stamp reads Unknown", () => {
    const noHeader = { task: { state: 4, goal_stamp: stamp(100, 5), distance_remaining: 0 } };
    expect(evaluateRead({ ...base, message: noHeader })).toEqual({ status: 0, distance: null });
  });

  it("a zero or missing header stamp reads Unknown even without a synced robot clock", () => {
    const unsynced = { ...base, robotNowS: null };
    expect(evaluateRead({ ...unsynced, message: message(4, { headerSec: 0 }) })).toEqual({
      status: 0,
      distance: null,
    });
    const noHeader = { task: { state: 4, goal_stamp: stamp(100, 5), distance_remaining: 0 } };
    expect(evaluateRead({ ...unsynced, message: noHeader })).toEqual({ status: 0, distance: null });
  });

  it("a negative distance is not shown; the state still is", () => {
    expect(evaluateRead({ ...base, message: message(2, { distance: -0.5 }) })).toEqual({
      status: 2,
      distance: null,
    });
    expect(evaluateRead({ ...base, message: message(2, { distance: 0 }) })).toEqual({
      status: 2,
      distance: "0.00",
    });
  });
});
