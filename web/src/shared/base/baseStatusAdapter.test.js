import {
  BASE_STATUS_STALE_AFTER_MS,
  LIVE,
  UNKNOWN_TEXT,
  deriveBaseView,
  initialBaseState,
  reduceBase,
  resetBase,
  validateBaseStatus,
} from "./baseStatusAdapter";
import { baseStatus } from "./testing/baseFixtures";

// Two messages in time: the first one is only a retained snapshot.
const live = (second = {}, t0 = 1000, t1 = 1100) => {
  let s = reduceBase(initialBaseState(), baseStatus(), t0);
  s = reduceBase(s, baseStatus({ sequence: 101, ...second }), t1);
  return s;
};

describe("liveness", () => {
  it("no data: every value is unknown", () => {
    const v = deriveBaseView(initialBaseState(), 0);
    expect(v.live).toBe(LIVE.NO_DATA);
    expect(v.known).toBe(false);
    expect(v.operating).toBeUndefined();
  });

  it("the first message is a retained snapshot: not live until a further one arrives", () => {
    const s = reduceBase(initialBaseState(), baseStatus(), 1000);
    const v = deriveBaseView(s, 1010);
    expect(v.live).toBe(LIVE.AWAITING);
    expect(v.known).toBe(false);
    expect(deriveBaseView(live(), 1150).live).toBe(LIVE.FRESH);
  });

  it("goes stale after 0.5 s and shows unknown, never the last good value", () => {
    const s = live();
    expect(deriveBaseView(s, 1100 + BASE_STATUS_STALE_AFTER_MS).live).toBe(LIVE.FRESH);
    const v = deriveBaseView(s, 1100 + BASE_STATUS_STALE_AFTER_MS + 1);
    expect(v.live).toBe(LIVE.STALE);
    expect(v.known).toBe(false);
    expect(v.operating).toBeUndefined();
    expect(v.ageSeconds).toBeGreaterThan(0.5);
  });

  it("a reconnect starts with no data and replays nothing", () => {
    expect(deriveBaseView(resetBase(), 1200).live).toBe(LIVE.NO_DATA);
  });

  it("a new boot is a retained snapshot again", () => {
    let s = live();
    s = reduceBase(s, baseStatus({ boot_id: 8, sequence: 1 }), 1200);
    expect(deriveBaseView(s, 1210).live).toBe(LIVE.AWAITING);
  });
});

describe("ordering", () => {
  it("ignores duplicates and out-of-order messages", () => {
    let s = live();
    s = reduceBase(s, baseStatus({ sequence: 101 }), 1200);
    s = reduceBase(s, baseStatus({ sequence: 90 }), 1210);
    expect(s.ignored).toBe(2);
    expect(s.receivedAt).toBe(1100);
  });

  it("counts a sequence gap and handles uint32 wrap", () => {
    let s = reduceBase(initialBaseState(), baseStatus({ sequence: 0xfffffffe }), 1000);
    s = reduceBase(s, baseStatus({ sequence: 0xffffffff }), 1100);
    s = reduceBase(s, baseStatus({ sequence: 0 }), 1200);
    expect(s.gaps).toBe(0);
    s = reduceBase(s, baseStatus({ sequence: 5 }), 1300);
    expect(s.gaps).toBe(1);
    expect(deriveBaseView(s, 1310).gaps).toBe(1);
  });
});

describe("unknown, unsupported and malformed", () => {
  it("every enum 0 reads as Unknown, never healthy or an observed E-stop", () => {
    const zero = {
      state: 0, operating_state: 0, readiness: 0, ui_stop_active: 0, host_stop_active: 0,
      command_acceptance: 0, recovery: 0, host_link: 0, applied_command_state: 0,
      safety_ok: 0, base_estop_pressed: 0, reset_pressed: 0, reset_required: 0,
      charge_inhibit_active: 0, charger_fault: 0, reset_cause: 0, powered_debug: 0,
      subsystems: [{ subsystem: 1, state: 0, fault_code: 0 }],
    };
    const v = deriveBaseView(live(zero), 1150);
    expect(v.live).toBe(LIVE.FRESH);
    expect(Object.values(v.operating)).toEqual(Array(8).fill(UNKNOWN_TEXT));
    expect(v.observations.map((o) => o.value)).toEqual(Array(6).fill(UNKNOWN_TEXT));
    expect(v.resetCause).toBe(UNKNOWN_TEXT);
    expect(v.subsystems[0].state).toBe(UNKNOWN_TEXT);
    expect(v.appliedCommand.state).toBe(UNKNOWN_TEXT);
  });

  it("an unsupported contract version is not read at all", () => {
    const s = reduceBase(initialBaseState(), baseStatus({ contract_version: 2 }), 1000);
    expect(deriveBaseView(s, 1010).live).toBe(LIVE.UNSUPPORTED);
  });

  it("a malformed message is a failure, not Unknown and not nominal", () => {
    const s = reduceBase(initialBaseState(), baseStatus({ operating_state: 9 }), 1000);
    const v = deriveBaseView(s, 1010);
    expect(v.live).toBe(LIVE.MALFORMED);
    expect(v.problems).toContain("operating_state out of range");
    expect(v.known).toBe(false);
  });

  it("a malformed message after good data replaces it on screen", () => {
    let s = live();
    s = reduceBase(s, baseStatus({ sequence: 102, readiness: 7 }), 1200);
    expect(deriveBaseView(s, 1210).live).toBe(LIVE.MALFORMED);
    s = reduceBase(s, baseStatus({ sequence: 103 }), 1220);
    expect(deriveBaseView(s, 1230).live).toBe(LIVE.FRESH);
  });

  it("flags contradictions inside one message", () => {
    expect(validateBaseStatus(baseStatus({ ui_stop_active: 2 }))).toContain("RUN with a stop active");
    expect(validateBaseStatus(baseStatus({ operating_state: 1 }))).toContain("accepting commands outside RUN");
    expect(validateBaseStatus(baseStatus())).toEqual([]);
  });

  it("rejects non-objects and bad lists", () => {
    expect(validateBaseStatus(null)).toEqual(["not an object"]);
    expect(validateBaseStatus(baseStatus({ faults: new Array(17).fill({ code: 1 }) }))).toContain("faults list invalid");
    expect(validateBaseStatus(baseStatus({ faults: [{ code: -1 }] }))).toContain("faults[0].code invalid");
  });
});

describe("wording rules", () => {
  it("INHIBITED is a software stop, never SAFETY_STOPPED", () => {
    const v = deriveBaseView(
      live({ operating_state: 3, ui_stop_active: 2, command_acceptance: 1 }),
      1150,
    );
    expect(v.operating.state).toBe("Inhibited (software stop)");
    expect(JSON.stringify(v)).not.toMatch(/safety.?stopped/i);
  });

  it("shows faults, reasons and unknown fault codes as given", () => {
    const v = deriveBaseView(
      live({
        operating_state: 1, command_acceptance: 1, state: 4, first_reason: 18004, reason_mask: 4 + 128,
        faults: [
          { code: 18004, severity: 2, lifecycle: 2, condition_active: 2, inhibits_motion: true },
          { code: 19999, severity: 0, lifecycle: 0, condition_active: 0, inhibits_motion: false },
        ],
      }),
      1150,
    );
    expect(v.firstReason).toBe("Driver fault");
    expect(v.reasons).toEqual(["Host session lost", "Drive fault"]);
    expect(v.faults[0]).toMatchObject({ name: "Driver fault", severity: "Fault", lifecycle: "Latched", inhibitsMotion: true });
    expect(v.faults[1]).toMatchObject({ name: "Code 19999", severity: UNKNOWN_TEXT, lifecycle: UNKNOWN_TEXT });
  });
});
