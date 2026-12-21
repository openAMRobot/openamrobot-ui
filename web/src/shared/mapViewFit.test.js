/**
 * The Map page refits the map to the canvas on every map message (nav2d.js, the map client's "change" handler).
 * Before #123 that refit used ROS2D's scaleToDimensions() + shift(), which restore the position saved by the last
 * shift(). The pan arrows call shift() too, so the next map message undid a pan and added the map-origin shift again,
 * whichever arrow was pressed, and it reset any zoom. These tests run the real page scripts (ROS2D's Viewer, shift()
 * and ZoomView, and nav2d.js) in jsdom.
 */
import fs from "fs";
import path from "path";

const { JSDOM, VirtualConsole } = require("jsdom");

const PUBLIC_DIR = path.join(__dirname, "..", "..", "public");
// The order of index.html: nav2d.js only reads ROS2D and ROSLIB when it runs.
const SCRIPTS = [
  "ros/easeljs.js",
  "ros/eventemitter2.min.js",
  "ros/nav2d.js",
  "ros/roslib.js",
  "ros/ros2d.js",
];

// A 5 x 5 m map with its origin at (-2.5, -2.5) m, as in Demo Mode.
const GRID = { width: 5, height: 5, pose: { position: { x: -2.5, y: -2.5 } } };
const WIDTH = 400;
const HEIGHT = 300;
// The view ROS2D fits that map to: 80 px/m across, 60 px/m down; the viewer
// starts the scene at y = canvas height.
const FITTED = { x: 2.5 * 80, y: HEIGHT - 2.5 * 60, scaleX: 80, scaleY: 60 };

let window;
let pageErrors;

// jsdom has no canvas. easeljs asks for a 2D context while it loads and would
// stop there, so ros2d.js would stop too. A context whose methods do nothing
// lets every script load in full; nothing here reads pixels.
const doNothingContext = () =>
  new Proxy(
    {},
    {
      get: (target, key) => {
        if (key in target) return target[key];
        if (key === "measureText") return () => ({ width: 0 });
        return () => {};
      },
      set: (target, key, value) => {
        target[key] = value;
        return true;
      },
    },
  );

beforeEach(() => {
  pageErrors = [];
  const virtualConsole = new VirtualConsole();
  virtualConsole.on("jsdomError", (error) => pageErrors.push(error.message));
  ({ window } = new JSDOM('<div id="nav_div"></div>', {
    url: "http://localhost/",
    runScripts: "dangerously",
    virtualConsole,
  }));
  window.HTMLCanvasElement.prototype.getContext = doNothingContext;
  for (const rel of SCRIPTS) {
    const script = window.document.createElement("script");
    script.textContent = fs.readFileSync(path.join(PUBLIC_DIR, rel), "utf8");
    window.document.head.appendChild(script);
  }
});

afterEach(() => {
  window.close();
  // Every script loaded and ran without an error (a script that stops partway
  // would leave half of ROS2D or nav2d.js undefined).
  expect(pageErrors).toEqual([]);
});

const newViewer = () =>
  new window.ROS2D.Viewer({ divID: "nav_div", width: WIDTH, height: HEIGHT });

const view = (viewer) => {
  const { x, y, scaleX, scaleY } = viewer.scene;
  return { x, y, scaleX, scaleY };
};

const expectView = (viewer, expected) => {
  const actual = view(viewer);
  Object.keys(expected).forEach((key) => {
    expect([key, actual[key]]).toEqual([key, expect.closeTo(expected[key], 6)]);
  });
};

// The Map page's zoom buttons, wheel and pinch: ZoomView about (300, 200).
const zoom = (viewer, factor) => {
  const zoomView = new window.ROS2D.ZoomView({ rootObject: viewer.scene });
  zoomView.startZoom(300, 200);
  zoomView.zoom(factor);
};

describe("map view across map messages (#123)", () => {
  it("with no pan or zoom, every map message gives the same view as ROS2D's scaleToDimensions() and shift()", () => {
    const fixed = newViewer();
    const old = newViewer();
    for (let i = 0; i < 3; i += 1) {
      window.NAV2D.fitMapKeepingView(fixed, GRID);
      old.scaleToDimensions(GRID.width, GRID.height);
      old.shift(GRID.pose.position.x, GRID.pose.position.y);
      expectView(fixed, view(old));
      expectView(fixed, FITTED);
    }
  });

  it("a pan moves the way of its arrow and stays when an unchanged map is republished", () => {
    const viewer = newViewer();
    window.NAV2D.fitMapKeepingView(viewer, GRID);

    // "Pan map left" is shift(-0.5, 0): the map moves right on screen.
    viewer.shift(-0.5, 0);
    const left = { ...FITTED, x: FITTED.x + 0.5 * 80 };
    expectView(viewer, left);
    for (let i = 0; i < 3; i += 1) {
      window.NAV2D.fitMapKeepingView(viewer, GRID);
      expectView(viewer, left);
    }

    // "Pan map top" is shift(0, 0.5): the map moves down on screen.
    viewer.shift(0, 0.5);
    const leftAndTop = { ...left, y: FITTED.y + 0.5 * 60 };
    window.NAV2D.fitMapKeepingView(viewer, GRID);
    expectView(viewer, leftAndTop);
  });

  it("opposite pans cancel, across map messages in between", () => {
    const viewer = newViewer();
    window.NAV2D.fitMapKeepingView(viewer, GRID);

    viewer.shift(0.5, 0); // right
    window.NAV2D.fitMapKeepingView(viewer, GRID);
    expectView(viewer, { ...FITTED, x: FITTED.x - 0.5 * 80 });
    viewer.shift(-0.5, 0); // left
    window.NAV2D.fitMapKeepingView(viewer, GRID);
    expectView(viewer, FITTED);

    viewer.shift(0, -0.5); // bottom
    window.NAV2D.fitMapKeepingView(viewer, GRID);
    expectView(viewer, { ...FITTED, y: FITTED.y - 0.5 * 60 });
    viewer.shift(0, 0.5); // top
    window.NAV2D.fitMapKeepingView(viewer, GRID);
    expectView(viewer, FITTED);
  });

  it("a zoom stays across map messages, with a pan, and zooming back out and panning back gives the fitted view", () => {
    const viewer = newViewer();
    window.NAV2D.fitMapKeepingView(viewer, GRID);

    zoom(viewer, 1.15);
    viewer.shift(-0.5, 0);
    const zoomedAndPanned = view(viewer);
    expect(zoomedAndPanned.scaleX).toBeCloseTo(80 * 1.15, 6);
    for (let i = 0; i < 3; i += 1) {
      window.NAV2D.fitMapKeepingView(viewer, GRID);
      expectView(viewer, zoomedAndPanned);
    }

    viewer.shift(0.5, 0);
    zoom(viewer, 1 / 1.15);
    window.NAV2D.fitMapKeepingView(viewer, GRID);
    expectView(viewer, FITTED);
  });

  it("refits a changed grid and keeps the pan in screen pixels", () => {
    const viewer = newViewer();
    window.NAV2D.fitMapKeepingView(viewer, GRID);
    viewer.shift(-0.5, 0); // 40 px right at the first map's 80 px per metre

    // A new map, 10 x 6 m with its origin at (-1, -2): fitted at 40 x 50 px
    // per metre, x = 1 * 40 = 40 and y = 300 - 2 * 50 = 200, plus the 40 px pan.
    const next = { width: 10, height: 6, pose: { position: { x: -1, y: -2 } } };
    window.NAV2D.fitMapKeepingView(viewer, next);
    expectView(viewer, { x: 80, y: 200, scaleX: 40, scaleY: 50 });
  });

  it("a new viewer starts from its own fitted view, not from the last viewer's pan", () => {
    const first = newViewer();
    window.NAV2D.fitMapKeepingView(first, GRID);
    first.shift(-0.5, 0);
    window.NAV2D.fitMapKeepingView(first, GRID);

    const second = newViewer();
    window.NAV2D.fitMapKeepingView(second, GRID);
    expectView(second, FITTED);
  });

  it("the map client's change handler keeps the pan (the handler the Map page runs on every map message)", () => {
    const viewer = newViewer();
    const client = new window.EventEmitter2();
    client.currentGrid = GRID;
    window.NAV2D.canvas = viewer;
    window.NAV2D.mapClient = client;
    window.NAV2D.mapClientScene = viewer.scene;
    window.NAV2D.mapInited = true; // the navigator setup needs a live ROS connection
    window.NAV2D.InitMap(new window.ROSLIB.Ros());

    client.emit("change");
    expectView(viewer, FITTED);

    viewer.shift(-0.5, 0);
    client.emit("change");
    client.emit("change");
    expectView(viewer, { ...FITTED, x: FITTED.x + 0.5 * 80 });
  });
});
