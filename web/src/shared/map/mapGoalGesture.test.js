/**
 * #117 point 2: the goal/pose/waypoint gesture on the map ignores multi-touch,
 * cancelled touches and drags shorter than the threshold. The gesture state
 * machine lives in public/ros/nav2d.js (loaded as a plain script in the app),
 * so it is evaluated here as the browser does and driven with mouse and
 * touch-shaped events.
 */
import fs from "fs";
import path from "path";

beforeAll(() => {
  jest.useFakeTimers();
  window.NAV2D = {};
  const source = fs.readFileSync(
    path.resolve(__dirname, "../../../public/ros/nav2d.js"),
    "utf8",
  );
  // eslint-disable-next-line no-new-func
  new Function(source)();
});

afterAll(() => {
  delete window.NAV2D;
  jest.useRealTimers();
});

const makeGesture = (options = {}) => {
  const calls = { down: 0, drag: 0, complete: [], cancel: [] };
  const gesture = window.NAV2D.createGoalGesture({
    onDown: () => {
      calls.down += 1;
    },
    onDrag: () => {
      calls.drag += 1;
    },
    onComplete: (event) => calls.complete.push(event),
    onCancel: (_event, reason) => calls.cancel.push(reason),
    ...options,
  });
  return { gesture, calls };
};

const mouse = (stageX, stageY) => ({ stageX, stageY, nativeEvent: {} });
const touch = (stageX, stageY, fingersOnSurface) => ({
  stageX,
  stageY,
  nativeEvent: { touches: new Array(fingersOnSurface).fill({}) },
});

describe("map goal gesture (#117)", () => {
  it("a mouse drag past the threshold is one click", () => {
    const { gesture, calls } = makeGesture();
    expect(gesture.down(mouse(10, 10))).toBe(true);
    expect(gesture.move(mouse(40, 10))).toBe(true);
    expect(gesture.up(mouse(40, 10))).toBe(true);
    expect(calls.complete).toHaveLength(1);
    expect(calls.cancel).toEqual([]);
  });

  it("a drag below the threshold is ignored", () => {
    const { gesture, calls } = makeGesture();
    gesture.down(mouse(10, 10));
    expect(gesture.move(mouse(12, 10))).toBe(false);
    expect(gesture.move(mouse(13, 11))).toBe(false);
    expect(gesture.up(mouse(13, 11))).toBe(false);
    expect(calls.complete).toHaveLength(0);
    expect(calls.drag).toBe(0);
    expect(calls.cancel).toEqual(["short"]);
  });

  it("a tap with no drag is ignored", () => {
    const { gesture, calls } = makeGesture();
    gesture.down(mouse(10, 10));
    expect(gesture.up(mouse(10, 10))).toBe(false);
    expect(calls.complete).toHaveLength(0);
    expect(calls.cancel).toEqual(["short"]);
  });

  it("two fingers touching together send nothing", () => {
    const { gesture, calls } = makeGesture();
    expect(gesture.down(touch(10, 10, 2))).toBe(false);
    expect(gesture.move(touch(30, 10, 2))).toBe(false);
    expect(gesture.up(touch(30, 10, 0))).toBe(false);
    expect(calls.complete).toHaveLength(0);
    expect(calls.cancel).toEqual(["multi-touch"]);
  });

  it("a second finger landing mid-drag cancels the gesture, even if the drag passes the threshold", () => {
    const { gesture, calls } = makeGesture();
    gesture.down(touch(10, 10, 1));
    expect(gesture.move(touch(40, 10, 1))).toBe(true);
    expect(gesture.move(touch(50, 10, 2))).toBe(false);
    expect(gesture.up(touch(50, 10, 0))).toBe(false);
    expect(calls.complete).toHaveLength(0);
    expect(calls.cancel).toEqual(["multi-touch"]);
  });

  it("a finger lifting while another is still down does not complete", () => {
    const { gesture, calls } = makeGesture();
    gesture.down(touch(10, 10, 1));
    gesture.move(touch(40, 10, 1));
    expect(gesture.up(touch(40, 10, 1))).toBe(false);
    expect(calls.complete).toHaveLength(0);
    expect(calls.cancel).toEqual(["multi-touch"]);
  });

  it("a cancelled touch ends the gesture with no goal", () => {
    const { gesture, calls } = makeGesture();
    gesture.down(touch(10, 10, 1));
    gesture.move(touch(40, 10, 1));
    gesture.cancel(touch(40, 10, 0));
    expect(gesture.up(touch(40, 10, 0))).toBe(false);
    expect(calls.complete).toHaveLength(0);
    expect(calls.cancel).toEqual(["cancelled"]);
  });

  it("an ordinary touch drag past the threshold is still one click", () => {
    const { gesture, calls } = makeGesture();
    gesture.down(touch(10, 10, 1));
    expect(gesture.move(touch(40, 10, 1))).toBe(true);
    expect(gesture.up(touch(40, 10, 0))).toBe(true);
    expect(calls.complete).toHaveLength(1);
  });

  it("the threshold is the published constant", () => {
    expect(window.NAV2D.GOAL_DRAG_THRESHOLD_PX).toBe(8);
    const { gesture, calls } = makeGesture();
    gesture.down(mouse(0, 0));
    expect(gesture.move(mouse(7, 0))).toBe(false);
    expect(gesture.move(mouse(8, 0))).toBe(true);
    gesture.up(mouse(8, 0));
    expect(calls.complete).toHaveLength(1);
  });
});
