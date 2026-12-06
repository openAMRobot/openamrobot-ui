import {
  SOURCE_FRESHNESS,
  STALE_AFTER_MS,
  sourceFreshness,
} from "./reportingAdapter";

// The shared freshness rule that later pages import instead of writing their own
// (RC2-U04). Three states, one vocabulary: live, stale, unknown.

const NOW = 1_700_000_000_000;

describe("sourceFreshness", () => {
  it("is unknown when nothing has arrived", () => {
    expect(sourceFreshness({ receivedAt: null, limitMs: 1000, nowMs: NOW })).toBe(
      SOURCE_FRESHNESS.UNKNOWN,
    );
    expect(sourceFreshness({ receivedAt: undefined, limitMs: 1000, nowMs: NOW })).toBe(
      SOURCE_FRESHNESS.UNKNOWN,
    );
  });

  it("is live up to and including the threshold, stale after it", () => {
    expect(sourceFreshness({ receivedAt: NOW - 1000, limitMs: 1000, nowMs: NOW })).toBe(
      SOURCE_FRESHNESS.LIVE,
    );
    expect(sourceFreshness({ receivedAt: NOW - 1001, limitMs: 1000, nowMs: NOW })).toBe(
      SOURCE_FRESHNESS.STALE,
    );
  });

  it("treats invalid data as unknown, not stale", () => {
    // Stale would let a panel show the last good value with a weaker warning.
    expect(
      sourceFreshness({ receivedAt: NOW, limitMs: 1000, nowMs: NOW, invalid: true }),
    ).toBe(SOURCE_FRESHNESS.UNKNOWN);
  });

  it("is unknown when the clock or the threshold is not a number", () => {
    expect(sourceFreshness({ receivedAt: NOW, limitMs: 1000, nowMs: NaN })).toBe(
      SOURCE_FRESHNESS.UNKNOWN,
    );
    expect(sourceFreshness({ receivedAt: NOW, limitMs: undefined, nowMs: NOW })).toBe(
      SOURCE_FRESHNESS.UNKNOWN,
    );
  });

  it("has no other vocabulary - a caller cannot get a fourth answer", () => {
    const states = new Set(Object.values(SOURCE_FRESHNESS));
    expect([...states].sort()).toEqual(["live", "stale", "unknown"]);
  });
});

describe("STALE_AFTER_MS", () => {
  it("carries a positive threshold for every source, including joint state", () => {
    for (const [source, ms] of Object.entries(STALE_AFTER_MS)) {
      expect(typeof ms).toBe("number");
      expect(ms).toBeGreaterThan(0);
    }
    // The one the Upper Body page needs; matched to ui#86's interim rule.
    expect(STALE_AFTER_MS.jointState).toBe(1000);
  });
});
