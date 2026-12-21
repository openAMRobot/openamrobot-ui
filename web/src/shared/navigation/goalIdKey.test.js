import { goalIdKey } from "./goalIdKey";

describe("#131 goalIdKey", () => {
  it("keeps the base64 text rosbridge sends for a uint8[] field", () => {
    expect(goalIdKey("NGNPlmXnQka72ROx8Bcc/Q==")).toBe("NGNPlmXnQka72ROx8Bcc/Q==");
  });

  it("joins a list as before", () => {
    expect(goalIdKey([7, 7, 7])).toBe("7-7-7");
    expect(goalIdKey([])).toBe("");
  });

  it("joins a typed array", () => {
    expect(goalIdKey(new Uint8Array([1, 2, 3]))).toBe("1-2-3");
  });

  it("gives undefined for a missing or unknown id and does not throw", () => {
    expect(goalIdKey(undefined)).toBeUndefined();
    expect(goalIdKey(null)).toBeUndefined();
    expect(goalIdKey({})).toBeUndefined();
    expect(goalIdKey(5)).toBeUndefined();
  });

  it("gives different goals different keys and the same goal the same key", () => {
    expect(goalIdKey("NGNPlmXnQka72ROx8Bcc/Q==")).not.toBe(goalIdKey("BwcHBwcHBwcHBwcHBwcHBw=="));
    expect(goalIdKey("BwcHBwcHBwcHBwcHBwcHBw==")).toBe(goalIdKey("BwcHBwcHBwcHBwcHBwcHBw=="));
  });
});
